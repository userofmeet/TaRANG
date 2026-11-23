#include <ti/devices/msp432p4xx/inc/msp.h>
#include <stdint.h>
#include <math.h>

/*
 * MSP432P401R - Dual HW322B Hall plate field meter (0.1 mT .. 10 mT)
 *
 * Signal chain (per schematic):
 *   Hall plate 1 -> AD8226 INA-1 (RG = AD8403 ch1) --+
 *                                                     +--> THS4531 FDA-1 (G = 1/2/4/6) -> ADC14 (diff)
 *   Hall plate 2 -> AD8226 INA-2 (RG = AD8403 ch2) --+
 *   No HPF: DC path, so offsets are removed by a zero-field calibration (z / za).
 *
 *   V_FDA1(diff) = 2*G_FDA1*( G_INA1*2*Vdiff1 + G_INA2*2*Vdiff2 ) + V_offset
 *   Vdiff_n      = S_n * I_n * B                    (Hall plate n differential output)
 *   G_INA        = 1 + 49.4k / RG                   (AD8226, G_INA1 = G_INA2)
 *   => Vnet      = 4 * G_FDA * G_INA * (S1*I1 + S2*I2) * B
 *   Mode d (both plates biased):  B = Vnet / (4*G_FDA*G_INA*(S1*I1 + S2*I2))
 *   Mode 1 (only plate 1 biased): B = Vnet / (4*G_FDA*G_INA*S1*I1)
 *   Mode 2 (only plate 2 biased): B = Vnet / (4*G_FDA*G_INA*S2*I2)
 *
 * Pins
 *   SPI  (eUSCI_B0): P1.5 = CLK, P1.6 = SDI, P1.7 = CS (GPIO)   -> AD8403
 *   UART (eUSCI_A0): P1.2 = RXD, P1.3 = TXD, 115200 8N1, SMCLK = 3 MHz
 *   SW1 IN1..IN4   : P2.3, P2.4, P2.6, P2.7   (TS12A44513)
 *   SW2 IN1..IN4   : P5.0, P5.1, P5.2, P5.5   (TS12A44513)
 *   ADC14 diff     : P4.5 = A8 (+) <- FDA-1 VOUT+,  P4.4 = A9 (-) <- FDA-1 VOUT-
 *
 * FDA switch position -> gain (from characterization sheet): s1 = 4, s2 = 2, s3 = 1, s4 = 6
 *
 * Pin monitor output styles
 *   v          : one labelled block
 *   vc [ms]    : aligned table, header repeated every MON_HDR_EVERY rows (terminal >= 110 columns)
 *   vcsv [ms]  : raw CSV for logging / plotting
 */

/* ---------------- User-tunable configuration ---------------- */
#define VREF_V          3.30f      /* ADC14 reference = AVCC; enter measured AVCC for accuracy */
#define MEAS_WINDOW_MS  100u       /* averaging window: integer cycles of 50 Hz and 60 Hz      */
#define SETTLE_MS       20u        /* wait after any gain change                               */
#define POT_CH_INA1     1u         /* AD8403 channel used as RG of INA-1                       */
#define POT_CH_INA2     2u         /* AD8403 channel used as RG of INA-2                       */
#define INA_RG_K        49400.0f   /* AD8226: G = 1 + 49.4k/RG                                 */
#define RG_MIN_OHMS     3000.0f    /* allowed RG range 3k .. 49k                               */
#define RG_MAX_OHMS     49000.0f
#define FDA_TARGET_FRAC 0.70f      /* auto-range: keep predicted FDA peak below 70 % of VREF   */
#define FDA_SAT_FRAC    0.90f      /* above 90 % of VREF = treated as saturated                */
#define INA_OUT_LIM_V   1.00f      /* max allowed |signal swing| at each INA output            */
#define B_SPEC_MIN_MT   0.1f
#define B_SPEC_MAX_MT   10.0f
#define DIR_SIGN        1.0f       /* set to -1.0f if ADC +/- wiring is swapped                */
#define K_FDA           2.0f       /* factor 2 in front of G_FDA1                              */
#define K_INA           2.0f       /* factor 2 in front of each G_INA*Vdiff                    */
#define CHAIN_GAIN(gf, gi) (K_FDA * K_INA * (gf) * (gi))   /* Vout per volt of Vdiff */

/* ---------------- AD8403 ---------------- */
#define RWIPER_OHMS  50.0f
#define CSPIN        BIT7          /* P1.7 */
static float rab_ohms = 50000.0f;  /* nominal; set measured value with 'kab' */

/* ---------------- Switch pins ---------------- */
static const uint8_t SW1_PINS[4] = { BIT3, BIT4, BIT6, BIT7 };   /* P2 */
static const uint8_t SW2_PINS[4] = { BIT0, BIT1, BIT2, BIT5 };   /* P5 */
#define SW1_MASK  (BIT3 | BIT4 | BIT6 | BIT7)
#define SW2_MASK  (BIT0 | BIT1 | BIT2 | BIT5)
static const uint8_t IS_NC[4] = { 0, 1, 0, 1 };

/* ---------------- Gain tables ---------------- */
static const float   FDA_NOM[5]   = { 0.0f, 4.0f, 2.0f, 1.0f, 6.0f };  /* index = switch row */
static float         fda_gain[5]  = { 0.0f, 4.0f, 2.0f, 1.0f, 6.0f };  /* calibratable (gfc) */
static const uint8_t FDA_ORDER[4] = { 3, 2, 1, 4 };                    /* rows by rising gain */

#define N_INA 4
static const float INA_PRESET[N_INA] = { 2.0f, 5.0f, 10.0f, 15.0f };  /* auto-range INA gains */
static uint8_t     ina_code[N_INA];
static float       ina_gain_act[N_INA];

/* ---------------- State ---------------- */
static float   S1 = 0.0f, S2 = 0.0f;   /* sensitivity, V/(A*T) */
static float   I1 = 0.0f, I2 = 0.0f;   /* bias current, A      */
static char    mode = 'd';             /* 'd', '1', '2'        */

static uint8_t cur_code;               /* present digipot code (both INAs) */
static float   cur_ina_gain;
static uint8_t cur_row;                /* present FDA switch row 1..4      */

static float   off_tab[N_INA][5];      /* zero-field offsets for auto-range combos (V) */
static uint8_t off_ok[N_INA][5];
static float   off_man;                /* offset for a manual (non-preset) setting     */
static uint8_t off_man_ok, off_man_code, off_man_row;

typedef struct { float mean, vmin, vmax, ac_rms; uint32_t n; } meas_t;

/* ================================================================ */
/* Clock, timebase                                                   */
/* ================================================================ */
static void clock_init(void)
{
    CS->KEY  = CS_KEY_VAL;
    CS->CTL0 = CS_CTL0_DCORSEL_1;                                   /* DCO 3 MHz */
    CS->CTL1 = CS_CTL1_SELM__DCOCLK | CS_CTL1_SELS__DCOCLK | CS_CTL1_SELA__REFOCLK;
    CS->KEY  = 0;
}

static void systick_init(void)
{
    SysTick->LOAD = 0x00FFFFFFu;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;   /* MCLK 3 MHz */
}

static uint32_t ticks_since(uint32_t start)        /* SysTick counts down, 24 bit */
{
    return (start - SysTick->VAL) & 0x00FFFFFFu;
}

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = SysTick->VAL;
    while (ticks_since(t0) < ms * 3000u);
}

/* ================================================================ */
/* UART                                                              */
/* ================================================================ */
static void uart_init(void)
{
    P1->SEL0 |= BIT2 | BIT3;
    P1->SEL1 &= ~(BIT2 | BIT3);

    EUSCI_A0->CTLW0  = EUSCI_A_CTLW0_SWRST;
    EUSCI_A0->CTLW0 |= EUSCI_A_CTLW0_SSEL__SMCLK;
    EUSCI_A0->BRW    = 1;                                           /* 3 MHz / 115200 */
    EUSCI_A0->MCTLW  = (10 << EUSCI_A_MCTLW_BRF_OFS) | EUSCI_A_MCTLW_OS16;
    EUSCI_A0->CTLW0 &= ~EUSCI_A_CTLW0_SWRST;
}

static void uart_putc(char c)
{
    while (!(EUSCI_A0->IFG & EUSCI_A_IFG_TXIFG));
    EUSCI_A0->TXBUF = (uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_putu(uint32_t v)
{
    char tmp[11];
    int i = 0;
    if (v == 0) { uart_putc('0'); return; }
    while (v > 0) { tmp[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i > 0) uart_putc(tmp[--i]);
}

/* Float -> string with fixed decimals. Returns length. No "-0.00" output. */
static uint8_t fmt_f(char *b, float v, uint8_t dec)
{
    char     t[12];
    uint8_t  n = 0, i = 0, k, neg = 0;
    uint32_t scale = 1, x, ip, f;

    if (v < 0.0f) { neg = 1; v = -v; }
    if (v > 4.0e6f) { b[0] = 'o'; b[1] = 'v'; b[2] = 'f'; b[3] = '\0'; return 3; }
    for (k = 0; k < dec; k++) scale *= 10u;
    x  = (uint32_t)(v * (float)scale + 0.5f);
    if (neg && x != 0u) b[n++] = '-';
    ip = x / scale;
    f  = x % scale;
    do { t[i++] = (char)('0' + (ip % 10u)); ip /= 10u; } while (ip);
    while (i) b[n++] = t[--i];
    if (dec) {
        b[n++] = '.';
        for (k = dec; k > 0; k--) { b[n + k - 1] = (char)('0' + (f % 10u)); f /= 10u; }
        n += dec;
    }
    b[n] = '\0';
    return n;
}

static void uart_putf(float v, uint8_t dec)
{
    char b[24];
    fmt_f(b, v, dec);
    uart_puts(b);
}

static void put_rep(char c, uint8_t n)                       /* n copies of c */
{
    while (n--) uart_putc(c);
}

static void put_sw(const char *s, uint8_t w)                 /* string, right-aligned in w */
{
    uint8_t n = 0;
    while (s[n]) n++;
    if (n < w) put_rep(' ', (uint8_t)(w - n));
    uart_puts(s);
}

static void put_fw(float v, uint8_t dec, uint8_t w)          /* float, right-aligned in w */
{
    char b[24];
    fmt_f(b, v, dec);
    put_sw(b, w);
}

/* ================================================================ */
/* SPI + AD8403                                                      */
/* ================================================================ */
static void spi_init(void)
{
    P1->SEL0 &= ~CSPIN;
    P1->SEL1 &= ~CSPIN;
    P1->DIR  |= CSPIN;
    P1->OUT  |= CSPIN;

    P1->SEL0 |= BIT5 | BIT6;
    P1->SEL1 &= ~(BIT5 | BIT6);

    EUSCI_B0->CTLW0  = EUSCI_B_CTLW0_SWRST;
    EUSCI_B0->CTLW0 |= EUSCI_B_CTLW0_MST | EUSCI_B_CTLW0_SYNC | EUSCI_B_CTLW0_MSB
                     | EUSCI_B_CTLW0_CKPH | EUSCI_B_CTLW0_SSEL__SMCLK;     /* mode 0 */
    EUSCI_B0->BRW    = 30;                                                 /* 100 kHz */
    EUSCI_B0->CTLW0 &= ~EUSCI_B_CTLW0_SWRST;
}

static void spi_tx_byte(uint8_t b)
{
    while (!(EUSCI_B0->IFG & EUSCI_B_IFG_TXIFG));
    EUSCI_B0->TXBUF = b;
}

static void ad8403_write(uint8_t channel /* 1..4 */, uint8_t code)
{
    P1->OUT &= ~CSPIN;
    spi_tx_byte((uint8_t)((channel - 1u) & 0x03u));
    spi_tx_byte(code);
    while (EUSCI_B0->STATW & EUSCI_B_STATW_SPI_BUSY);
    P1->OUT |= CSPIN;                                               /* latch */
}

static uint8_t ohms_to_code(float ohms)
{
    float d;
    if (ohms <= RWIPER_OHMS) return 0;
    d = (ohms - RWIPER_OHMS) * 256.0f / rab_ohms + 0.5f;
    if (d > 255.0f) d = 255.0f;
    return (uint8_t)d;
}

static float code_to_ohms(uint8_t code)
{
    return (float)code * rab_ohms / 256.0f + RWIPER_OHMS;
}

static float code_to_ina_gain(uint8_t code)
{
    return 1.0f + INA_RG_K / code_to_ohms(code);
}

static uint8_t ina_gain_to_code(float g)
{
    float rg = INA_RG_K / (g - 1.0f);
    if (rg < RG_MIN_OHMS) rg = RG_MIN_OHMS;
    if (rg > RG_MAX_OHMS) rg = RG_MAX_OHMS;
    return ohms_to_code(rg);
}

static void ina_presets_update(void)
{
    uint8_t i, r;
    for (i = 0; i < N_INA; i++) {
        ina_code[i]     = ina_gain_to_code(INA_PRESET[i]);
        ina_gain_act[i] = code_to_ina_gain(ina_code[i]);
        for (r = 0; r < 5; r++) off_ok[i][r] = 0;
    }
    off_man_ok = 0;
}

/* ================================================================ */
/* Switches (FDA gain)                                               */
/* ================================================================ */
/* row = 1..4: switch 'row' ON in both ICs, others OFF. row = 0: all OFF */
static void SetOutputs(uint8_t row)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        uint8_t want_on = (row == (uint8_t)(i + 1));
        uint8_t level   = IS_NC[i] ? !want_on : want_on;
        if (level) { P2->OUT |=  SW1_PINS[i]; P5->OUT |=  SW2_PINS[i]; }
        else       { P2->OUT &= ~SW1_PINS[i]; P5->OUT &= ~SW2_PINS[i]; }
    }
}

static void switches_init(void)
{
    P2->SEL0 &= ~SW1_MASK;  P2->SEL1 &= ~SW1_MASK;
    P5->SEL0 &= ~SW2_MASK;  P5->SEL1 &= ~SW2_MASK;
    SetOutputs(0);
    P2->DIR |= SW1_MASK;
    P5->DIR |= SW2_MASK;
}

/* ================================================================ */
/* Gain configuration                                                */
/* ================================================================ */
static void apply_config(uint8_t code, uint8_t row)
{
    ad8403_write(POT_CH_INA1, code);
    ad8403_write(POT_CH_INA2, code);
    SetOutputs(row);
    cur_code     = code;
    cur_row      = row;
    cur_ina_gain = code_to_ina_gain(code);
    delay_ms(SETTLE_MS);
}

static int8_t preset_index(uint8_t code)
{
    uint8_t i;
    for (i = 0; i < N_INA; i++) if (ina_code[i] == code) return (int8_t)i;
    return -1;
}

static uint8_t get_offset(uint8_t code, uint8_t row, float *off)
{
    int8_t i = preset_index(code);
    if (i >= 0 && off_ok[i][row]) { *off = off_tab[i][row]; return 1; }
    if (off_man_ok && off_man_code == code && off_man_row == row) { *off = off_man; return 1; }
    *off = 0.0f;
    return 0;
}

/* ================================================================ */
/* ADC14 differential measurement                                    */
/* ================================================================ */
/* MCTL[0]     : A8(+)/A9(-) differential           -> used by field measurement
 * MCTL[1..2]  : A8 and A9 single-ended (sequence)  -> used by pin monitor (v / vc) */
static void adc_mode_diff(void)
{
    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0 &= ~(ADC14_CTL0_CONSEQ_3 | ADC14_CTL0_MSC);
    ADC14->CTL1  = ADC14_CTL1_RES__14BIT | (0u << ADC14_CTL1_CSTARTADD_OFS);
    ADC14->CTL0 |= ADC14_CTL0_ENC;
}

static void adc_mode_se(void)
{
    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0 &= ~ADC14_CTL0_CONSEQ_3;
    ADC14->CTL0 |= ADC14_CTL0_CONSEQ_1 | ADC14_CTL0_MSC;          /* one trigger -> A8 then A9 */
    ADC14->CTL1  = ADC14_CTL1_RES__14BIT | (1u << ADC14_CTL1_CSTARTADD_OFS);
    ADC14->CTL0 |= ADC14_CTL0_ENC;
}

static void adc_init(void)
{
    P4->SEL0 |= BIT4 | BIT5;                     /* P4.5 = A8, P4.4 = A9 (analog) */
    P4->SEL1 |= BIT4 | BIT5;

    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0  = ADC14_CTL0_SHT0__32 | ADC14_CTL0_SHP | ADC14_CTL0_SSEL__SMCLK | ADC14_CTL0_ON;
    ADC14->MCTL[0] = ADC14_MCTLN_INCH_8 | ADC14_MCTLN_DIF | ADC14_MCTLN_VRSEL_0 | ADC14_MCTLN_EOS;
    ADC14->MCTL[1] = ADC14_MCTLN_INCH_8 | ADC14_MCTLN_VRSEL_0;
    ADC14->MCTL[2] = ADC14_MCTLN_INCH_9 | ADC14_MCTLN_VRSEL_0 | ADC14_MCTLN_EOS;
    adc_mode_diff();
}

static void adc_read_se(int32_t *p, int32_t *n)  /* counts, 0 .. 16383 */
{
    ADC14->CTL0 |= ADC14_CTL0_SC;
    while (!(ADC14->IFGR0 & ADC14_IFGR0_IFG2));
    *p = (int32_t)(ADC14->MEM[1] & 0x3FFFu);
    *n = (int32_t)(ADC14->MEM[2] & 0x3FFFu);
}

static int32_t adc_read_diff(void)               /* counts, -8192 .. +8191 */
{
    ADC14->CTL0 |= ADC14_CTL0_SC;
    while (!(ADC14->IFGR0 & ADC14_IFGR0_IFG0));
    return (int32_t)(ADC14->MEM[0] & 0x3FFFu) - 8192;
}

static void measure(meas_t *m)
{
    int64_t  sum = 0, sumsq = 0, n = 0, var_num;
    int32_t  x, mn = 8191, mx = -8192;
    uint32_t t0 = SysTick->VAL;
    float    k  = VREF_V / 8192.0f;

    while (ticks_since(t0) < MEAS_WINDOW_MS * 3000u) {
        x = adc_read_diff();
        sum += x; sumsq += (int64_t)x * x; n++;
        if (x < mn) mn = x;
        if (x > mx) mx = x;
    }
    var_num   = n * sumsq - sum * sum;
    m->n      = (uint32_t)n;
    m->mean   = DIR_SIGN * (float)((double)sum / (double)n) * k;
    m->vmin   = DIR_SIGN * (float)(DIR_SIGN > 0 ? mn : mx) * k;
    m->vmax   = DIR_SIGN * (float)(DIR_SIGN > 0 ? mx : mn) * k;
    m->ac_rms = (var_num > 0) ? (float)(sqrt((double)var_num) / (double)n) * k : 0.0f;
}

static float peak_net(const meas_t *m, float off)
{
    float a = fabsf(m->vmax - off), b = fabsf(m->vmin - off);
    return (a > b) ? a : b;
}

/* ================================================================ */
/* Field computation and report                                      */
/* ================================================================ */
static float den_si(void)                        /* sum of S*I for the mode */
{
    if (mode == '1') return S1 * I1;
    if (mode == '2') return S2 * I2;
    return S1 * I1 + S2 * I2;
}

static float max_si(void)
{
    float a = S1 * I1, b = S2 * I2;
    if (mode == '1') return a;
    if (mode == '2') return b;
    return (a > b) ? a : b;
}

static uint8_t params_valid(void)
{
    if ((mode != '2') && (S1 <= 0.0f || I1 <= 0.0f)) return 0;
    if ((mode != '1') && (S2 <= 0.0f || I2 <= 0.0f)) return 0;
    return 1;
}

static uint8_t params_ok(void)
{
    uint8_t ok = params_valid();
    if (!ok) uart_puts("ERROR: set sensitivity (k/k1/k2) and bias current (i/i1/i2) first\r\n");
    return ok;
}

static void report(const char *title, const meas_t *m)
{
    float off, net, gtot, b_mt, bac_mt, lsb_mt, den = den_si();
    uint8_t has_off = get_offset(cur_code, cur_row, &off);

    net    = m->mean - off;
    gtot   = CHAIN_GAIN(fda_gain[cur_row], cur_ina_gain);
    b_mt   = net / (gtot * den) * 1000.0f;
    bac_mt = m->ac_rms / (gtot * fabsf(den)) * 1000.0f;
    lsb_mt = (VREF_V / 8192.0f) / (gtot * fabsf(den)) * 1000.0f;

    uart_puts("\r\n---- "); uart_puts(title); uart_puts(" ----\r\n");
    uart_puts("INA gain    : "); uart_putf(cur_ina_gain, 3);
    uart_puts(" V/V  (RG = "); uart_putf(code_to_ohms(cur_code) / 1000.0f, 2);
    uart_puts(" kOhm, pot code "); uart_putu(cur_code); uart_puts(", INA-1 and INA-2)\r\n");
    uart_puts("FDA gain    : "); uart_putf(fda_gain[cur_row], 3);
    uart_puts(" V/V  (switch s"); uart_putu(cur_row); uart_puts(", nominal ");
    uart_putu((uint32_t)FDA_NOM[cur_row]); uart_puts(")\r\n");
    uart_puts("Total gain  : "); uart_putf(gtot, 2); uart_puts(" V/V  (= 2*G_FDA*2*G_INA)\r\n");
    uart_puts("Bias current: I1 = "); uart_putf(I1 * 1000.0f, 3);
    uart_puts(" mA, I2 = "); uart_putf(I2 * 1000.0f, 3); uart_puts(" mA\r\n");
    uart_puts("Sensitivity : S1 = "); uart_putf(S1, 1);
    uart_puts(" V/(A*T), S2 = "); uart_putf(S2, 1); uart_puts(" V/(A*T)\r\n");
    uart_puts("Mode        : ");
    uart_puts(mode == 'd' ? "d (both plates, signals add)\r\n" :
              mode == '1' ? "1 (Hall plate 1 only)\r\n" : "2 (Hall plate 2 only)\r\n");
    uart_puts("V_FDA1 diff : "); uart_putf(m->mean * 1000.0f, 3);
    uart_puts(" mV, offset "); uart_putf(off * 1000.0f, 3);
    uart_puts(" mV, net "); uart_putf(net * 1000.0f, 3);
    uart_puts(" mV  ("); uart_putu(m->n); uart_puts(" samples)\r\n");
    if (!has_off) uart_puts("WARNING     : no zero-field offset for this setting (run z or za)\r\n");
    if (peak_net(m, 0.0f) >= FDA_SAT_FRAC * VREF_V)
        uart_puts("WARNING     : FDA/ADC near full scale - reading may be clipped\r\n");

    uart_puts("Field |B|   : "); uart_putf(fabsf(b_mt), 4); uart_puts(" mT");
    if (fabsf(b_mt) < B_SPEC_MIN_MT) uart_puts("  (below 0.1 mT spec)");
    if (fabsf(b_mt) > B_SPEC_MAX_MT) uart_puts("  (above 10 mT spec)");
    uart_puts("\r\nDirection   : ");
    if (fabsf(b_mt) < 2.0f * lsb_mt) {
        uart_puts("undefined (|B| below resolution)\r\n");
    } else if (b_mt > 0.0f) {
        uart_puts(mode == '2' ? "POSITIVE (+)  [V+ > V- at Hall plate 2]\r\n"
                              : "POSITIVE (+)  [V+ > V- at Hall plates]\r\n");
    } else {
        uart_puts(mode == '2' ? "NEGATIVE (-)  [V+ < V- at Hall plate 2]\r\n"
                              : "NEGATIVE (-)  [V+ < V- at Hall plates]\r\n");
    }
    uart_puts("AC part     : "); uart_putf(bac_mt, 4); uart_puts(" mT rms\r\n");
    uart_puts("Resolution  : "); uart_putf(lsb_mt, 5); uart_puts(" mT/LSB\r\n");
}

/* ================================================================ */
/* Measurement algorithms                                            */
/* ================================================================ */
static void measure_manual(void)
{
    meas_t m;
    if (!params_ok()) return;
    measure(&m);
    report("Measurement (manual gain)", &m);
}

/* Highest-gain preset combo whose predicted outputs stay inside limits.
 * Ties on total gain go to higher INA gain (better noise).            */
static uint8_t pick_best(float bpk, float den, int8_t *bi, uint8_t *br, float gmax)
{
    uint8_t i, j, r, found = 0;
    float best = -1.0f, g, off, pred_fda, pred_ina;

    for (i = 0; i < N_INA; i++) {
        for (j = 0; j < 4; j++) {
            r = FDA_ORDER[j];
            g = CHAIN_GAIN(fda_gain[r], ina_gain_act[i]);
            if (g >= gmax) continue;
            get_offset(ina_code[i], r, &off);
            pred_fda = bpk * g * den + fabsf(off);
            pred_ina = bpk * K_INA * ina_gain_act[i] * max_si();
            if (pred_fda > FDA_TARGET_FRAC * VREF_V || pred_ina > INA_OUT_LIM_V) continue;
            if (g > best || (g == best && ina_gain_act[i] > ina_gain_act[*bi])) {
                best = g; *bi = (int8_t)i; *br = r; found = 1;
            }
        }
    }
    return found;
}

static void measure_auto(void)
{
    meas_t  m;
    float   off, pk, bpk, den, gnow;
    int8_t  bi = 0;
    uint8_t br = FDA_ORDER[0], tries;

    if (!params_ok()) return;
    den = fabsf(den_si());

    /* 1. Coarse read at the lowest gain (INA ~2, FDA 1): cannot clip in 0.1..10 mT */
    apply_config(ina_code[0], FDA_ORDER[0]);
    measure(&m);
    get_offset(cur_code, cur_row, &off);
    pk = peak_net(&m, off);
    if (peak_net(&m, 0.0f) >= FDA_SAT_FRAC * VREF_V) {
        report("OVER-RANGE at minimum gain", &m);
        return;
    }

    /* 2. Estimate peak field and choose the gain that uses most of the ADC range */
    bpk = pk / (CHAIN_GAIN(fda_gain[cur_row], cur_ina_gain) * den);
    if (pick_best(bpk, den, &bi, &br, 1.0e9f)) apply_config(ina_code[bi], br);

    /* 3. Fine read; step down if it clips */
    for (tries = 0; tries < 16; tries++) {
        measure(&m);
        if (peak_net(&m, 0.0f) < FDA_SAT_FRAC * VREF_V) break;
        gnow = CHAIN_GAIN(fda_gain[cur_row], cur_ina_gain);
        bi = 0; br = FDA_ORDER[0];
        if (!pick_best(0.0f, den, &bi, &br, gnow)) break;     /* next lower total gain */
        apply_config(ina_code[bi], br);
    }
    report("Measurement (auto-range)", &m);
}

/* Zero-field offset calibration: plates in zero field, bias ON */
static void zero_current(void)
{
    meas_t m;
    int8_t i = preset_index(cur_code);
    measure(&m);
    if (i >= 0) { off_tab[i][cur_row] = m.mean; off_ok[i][cur_row] = 1; }
    off_man = m.mean; off_man_code = cur_code; off_man_row = cur_row; off_man_ok = 1;
    uart_puts("Offset stored: "); uart_putf(m.mean * 1000.0f, 3); uart_puts(" mV\r\n");
}

static void zero_all(void)
{
    meas_t  m;
    uint8_t i, j, r, keep_code = cur_code, keep_row = cur_row;

    uart_puts("Zero-field calibration of all auto-range settings (keep B = 0)...\r\n");
    for (i = 0; i < N_INA; i++) {
        for (j = 0; j < 4; j++) {
            r = FDA_ORDER[j];
            apply_config(ina_code[i], r);
            measure(&m);
            off_tab[i][r] = m.mean; off_ok[i][r] = 1;
            uart_puts("  G_INA "); uart_putf(ina_gain_act[i], 2);
            uart_puts(", G_FDA "); uart_putu((uint32_t)FDA_NOM[r]);
            uart_puts(": offset "); uart_putf(m.mean * 1000.0f, 3); uart_puts(" mV\r\n");
        }
    }
    apply_config(keep_code, keep_row);
    uart_puts("Done.\r\n");
}

/* ================================================================ */
/* Analog pin monitor: P4.5 (A8, VOUT+) and P4.4 (A9, VOUT-)         */
/* ================================================================ */
#define MON_SE_N       128u                      /* single-ended samples per line     */
#define MON_DIF_N      512u                      /* differential samples per line     */
#define MON_HDR_EVERY  20u                       /* table: repeat header every N rows */
#define MON_RAIL_CNT   164                       /* ~1 % of 16384 counts = near rail  */

#define MON_ONCE   0u                            /* 'v'    : labelled block */
#define MON_TABLE  1u                            /* 'vc'   : aligned table  */
#define MON_CSV    2u                            /* 'vcsv' : raw CSV        */

/* table column widths (characters) */
#define W_T    8
#define W_V    8
#define W_PP   7
#define W_VD   9
#define W_VDR  9
#define W_VDP  8
#define W_B   10
#define W_BR   9
#define W_DIR  4

typedef struct {
    float   vp, vn, vcm, vp_pp, vn_pp;           /* V   */
    float   vd_se, vd, vd_rms, vd_pp;            /* V   */
    float   b_dc, b_rms, lsb_mt;                 /* mT  */
    uint8_t b_ok, has_off, clip, sat;
} mon_t;

static void monitor_sample(mon_t *r)
{
    int64_t  sp = 0, sn = 0, sd = 0, sdd = 0, var_num;
    int32_t  p, n, x;
    int32_t  pmin = 16383, pmax = 0, nmin = 16383, nmax = 0, dmin = 8191, dmax = -8192;
    uint32_t k;
    float    kse = VREF_V / 16384.0f, kd = VREF_V / 8192.0f;
    float    gden, off, dpk;

    /* single-ended: mean and peak-to-peak of each pin */
    adc_mode_se();
    for (k = 0; k < MON_SE_N; k++) {
        adc_read_se(&p, &n);
        sp += p; sn += n;
        if (p < pmin) pmin = p;
        if (p > pmax) pmax = p;
        if (n < nmin) nmin = n;
        if (n > nmax) nmax = n;
    }

    /* differential: mean, AC rms, peak-to-peak */
    adc_mode_diff();
    for (k = 0; k < MON_DIF_N; k++) {
        x = adc_read_diff();
        sd += x; sdd += (int64_t)x * x;
        if (x < dmin) dmin = x;
        if (x > dmax) dmax = x;
    }
    var_num = (int64_t)MON_DIF_N * sdd - sd * sd;

    r->vp     = (float)sp / (float)MON_SE_N * kse;
    r->vn     = (float)sn / (float)MON_SE_N * kse;
    r->vcm    = 0.5f * (r->vp + r->vn);
    r->vp_pp  = (float)(pmax - pmin) * kse;
    r->vn_pp  = (float)(nmax - nmin) * kse;
    r->vd_se  = DIR_SIGN * (r->vp - r->vn);
    r->vd     = DIR_SIGN * (float)sd / (float)MON_DIF_N * kd;
    r->vd_rms = (var_num > 0) ? (float)(sqrt((double)var_num) / (double)MON_DIF_N) * kd : 0.0f;
    r->vd_pp  = (float)(dmax - dmin) * kd;

    dpk       = (float)((dmax > -dmin) ? dmax : -dmin) * kd;
    r->sat    = (dpk >= FDA_SAT_FRAC * VREF_V);
    r->clip   = (pmax >= 16383 - MON_RAIL_CNT || nmax >= 16383 - MON_RAIL_CNT ||
                 pmin <= MON_RAIL_CNT         || nmin <= MON_RAIL_CNT);
    r->has_off = get_offset(cur_code, cur_row, &off);

    r->b_ok = params_valid();
    if (r->b_ok) {
        gden      = CHAIN_GAIN(fda_gain[cur_row], cur_ina_gain) * den_si();
        r->b_dc   = (r->vd - off) / gden * 1000.0f;
        r->b_rms  = r->vd_rms / fabsf(gden) * 1000.0f;
        r->lsb_mt = kd / fabsf(gden) * 1000.0f;
    } else {
        r->b_dc = r->b_rms = r->lsb_mt = 0.0f;
    }
}

static const char *mon_dir(const mon_t *r)
{
    if (!r->b_ok) return "?";
    if (fabsf(r->b_dc) < 2.0f * r->lsb_mt) return "0";
    return (r->b_dc > 0.0f) ? "+" : "-";
}

static void mon_flags(const mon_t *r)
{
    uint8_t any = 0;
    if (r->clip)     { uart_puts("CLIP "); any = 1; }
    if (r->sat)      { uart_puts("SAT ");  any = 1; }
    if (!r->has_off) { uart_puts("NOZ ");  any = 1; }
    if (r->b_ok && fabsf(r->b_dc) > B_SPEC_MAX_MT) { uart_puts(">10mT "); any = 1; }
    if (!any) uart_puts("ok");
}

static void mon_info(uint8_t style, uint32_t period_ms)
{
    uart_puts("\r\nPin monitor  : INA "); uart_putf(cur_ina_gain, 3);
    uart_puts(", FDA "); uart_putf(fda_gain[cur_row], 3);
    uart_puts(" (s"); uart_putu(cur_row);
    uart_puts("), total "); uart_putf(CHAIN_GAIN(fda_gain[cur_row], cur_ina_gain), 2);
    uart_puts(" V/V, mode "); uart_putc(mode);
    if (style != MON_ONCE) {
        uart_puts(", period "); uart_putu(period_ms); uart_puts(" ms  -> press any key to stop");
    }
    uart_puts("\r\n");
    if (style == MON_TABLE) {
        uart_puts("Flags        : CLIP = VOUT+/- within 1% of a rail, SAT = |Vdiff| > 90% FS,\r\n");
        uart_puts("               NOZ = no zero-field offset (run z / za), Dir: + / - / 0 = below resolution\r\n");
    }
}

static void mon_table_rule(void)
{
    put_rep('-', W_T);                  uart_puts("-+");
    put_rep('-', 3 * W_V);              uart_puts("-+");
    put_rep('-', 2 * W_PP);             uart_puts("-+");
    put_rep('-', W_VD + W_VDR + W_VDP); uart_puts("-+");
    put_rep('-', W_B + W_BR);           uart_puts("-+");
    put_rep('-', W_DIR + 12);           uart_puts("\r\n");
}

static void mon_table_header(void)
{
    put_sw("time", W_T);    uart_puts(" |");
    put_sw("VOUT+", W_V);   put_sw("VOUT-", W_V);  put_sw("Vcm", W_V);   uart_puts(" |");
    put_sw("V+ pp", W_PP);  put_sw("V- pp", W_PP);                       uart_puts(" |");
    put_sw("Vd DC", W_VD);  put_sw("Vd rms", W_VDR); put_sw("Vd pp", W_VDP); uart_puts(" |");
    put_sw("B DC", W_B);    put_sw("B rms", W_BR);                       uart_puts(" |");
    put_sw("Dir", W_DIR);   uart_puts("  Flags\r\n");

    put_sw("[s]", W_T);     uart_puts(" |");
    put_sw("[mV]", W_V);    put_sw("[mV]", W_V);   put_sw("[mV]", W_V);  uart_puts(" |");
    put_sw("[mV]", W_PP);   put_sw("[mV]", W_PP);                        uart_puts(" |");
    put_sw("[mV]", W_VD);   put_sw("[mV]", W_VDR); put_sw("[mV]", W_VDP); uart_puts(" |");
    put_sw("[mT]", W_B);    put_sw("[mT]", W_BR);                        uart_puts(" |\r\n");

    mon_table_rule();
}

static void mon_table_row(uint32_t t_ms, const mon_t *r)
{
    put_fw((float)t_ms / 1000.0f, 2, W_T);     uart_puts(" |");
    put_fw(r->vp  * 1000.0f, 1, W_V);
    put_fw(r->vn  * 1000.0f, 1, W_V);
    put_fw(r->vcm * 1000.0f, 1, W_V);          uart_puts(" |");
    put_fw(r->vp_pp * 1000.0f, 1, W_PP);
    put_fw(r->vn_pp * 1000.0f, 1, W_PP);       uart_puts(" |");
    put_fw(r->vd     * 1000.0f, 2, W_VD);
    put_fw(r->vd_rms * 1000.0f, 3, W_VDR);
    put_fw(r->vd_pp  * 1000.0f, 1, W_VDP);     uart_puts(" |");
    if (r->b_ok) {
        put_fw(r->b_dc,  4, W_B);
        put_fw(r->b_rms, 4, W_BR);
    } else {
        put_sw("NaN", W_B);
        put_sw("NaN", W_BR);
    }
    uart_puts(" |");
    put_sw(mon_dir(r), W_DIR);
    uart_puts("  ");
    mon_flags(r);
    uart_puts("\r\n");
}

static void mon_block(const mon_t *r)
{
    uart_puts("---- Pin monitor (P4.5 = VOUT+, P4.4 = VOUT-) ----\r\n");
    uart_puts("VOUT+        : "); put_fw(r->vp * 1000.0f, 2, 9);
    uart_puts(" mV    pk-pk "); put_fw(r->vp_pp * 1000.0f, 2, 8); uart_puts(" mV\r\n");
    uart_puts("VOUT-        : "); put_fw(r->vn * 1000.0f, 2, 9);
    uart_puts(" mV    pk-pk "); put_fw(r->vn_pp * 1000.0f, 2, 8); uart_puts(" mV\r\n");
    uart_puts("Vcm          : "); put_fw(r->vcm * 1000.0f, 2, 9); uart_puts(" mV\r\n");
    uart_puts("Vdiff DC     : "); put_fw(r->vd * 1000.0f, 2, 9);
    uart_puts(" mV    (from SE pins "); uart_putf(r->vd_se * 1000.0f, 2); uart_puts(" mV)\r\n");
    uart_puts("Vdiff AC     : "); put_fw(r->vd_rms * 1000.0f, 3, 9);
    uart_puts(" mV rms, pk-pk "); uart_putf(r->vd_pp * 1000.0f, 2); uart_puts(" mV\r\n");
    if (r->b_ok) {
        uart_puts("Field B DC   : "); put_fw(r->b_dc, 4, 9);
        uart_puts(" mT    direction "); uart_puts(mon_dir(r)); uart_puts("\r\n");
        uart_puts("Field B AC   : "); put_fw(r->b_rms, 4, 9); uart_puts(" mT rms\r\n");
        uart_puts("Resolution   : "); put_fw(r->lsb_mt, 5, 9); uart_puts(" mT/LSB\r\n");
    } else {
        uart_puts("Field B      : NaN (set k and i first)\r\n");
    }
    uart_puts("Flags        : "); mon_flags(r); uart_puts("\r\n");
}

static void mon_csv_header(void)
{
    uart_puts("t_ms,Vp_mV,Vn_mV,Vcm_mV,Vp_pp_mV,Vn_pp_mV,Vdiff_SE_mV,Vdiff_DC_mV,"
              "Vdiff_rms_mV,Vdiff_pp_mV,B_DC_mT,B_rms_mT\r\n");
}

static void mon_csv_row(uint32_t t_ms, const mon_t *r)
{
    uart_putu(t_ms);                     uart_putc(',');
    uart_putf(r->vp     * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vn     * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vcm    * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vp_pp  * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vn_pp  * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vd_se  * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vd     * 1000.0f, 2);   uart_putc(',');
    uart_putf(r->vd_rms * 1000.0f, 3);   uart_putc(',');
    uart_putf(r->vd_pp  * 1000.0f, 2);   uart_putc(',');
    if (r->b_ok) {
        uart_putf(r->b_dc, 4);           uart_putc(',');
        uart_putf(r->b_rms, 4);
    } else {
        uart_puts("NaN,NaN");
    }
    uart_puts("\r\n");
}

static void monitor(uint8_t style, uint32_t period_ms)
{
    uint32_t t_ms = 0, rows = 0, t0;
    mon_t    r;

    mon_info(style, period_ms);

    if (style == MON_ONCE) {
        monitor_sample(&r);
        mon_block(&r);
        return;
    }
    if (style == MON_CSV) mon_csv_header();

    while (1) {
        t0 = SysTick->VAL;
        if (style == MON_TABLE && (rows % MON_HDR_EVERY) == 0u) {
            uart_puts("\r\n");
            mon_table_header();
        }
        monitor_sample(&r);
        if (style == MON_TABLE) mon_table_row(t_ms, &r);
        else                    mon_csv_row(t_ms, &r);
        rows++;

        while (ticks_since(t0) < period_ms * 3000u) {
            if (EUSCI_A0->IFG & EUSCI_A_IFG_RXIFG) {
                (void)EUSCI_A0->RXBUF;
                uart_puts("Stopped\r\n");
                return;
            }
        }
        t_ms += period_ms;
    }
}

/* ================================================================ */
/* Command interface                                                 */
/* ================================================================ */
static void print_help(void)
{
    uart_puts("\r\nCommands (end with Enter):\r\n");
    uart_puts("  k <S>          : sensitivity of both plates, V/(A*T)   (k1/k2 for one plate)\r\n");
    uart_puts("  i <mA>         : bias current of both plates, mA        (i1/i2 for one plate)\r\n");
    uart_puts("  mode <d|1|2>   : d = both plates, 1 = plate 1 only, 2 = plate 2 only\r\n");
    uart_puts("  gi <G>         : INA gain (both INAs), 2.0 .. 17.5\r\n");
    uart_puts("  gf <1|2|4|6>   : FDA gain\r\n");
    uart_puts("  gfc <n> <G>    : store measured gain of FDA setting n, e.g. gfc 6 5.2\r\n");
    uart_puts("  kab <ohms>     : measured AD8403 end-to-end resistance\r\n");
    uart_puts("  z              : zero-field offset at present gain\r\n");
    uart_puts("  za             : zero-field offset at all 16 auto-range gains\r\n");
    uart_puts("  m              : measure at present gain\r\n");
    uart_puts("  a              : auto-range measurement\r\n");
    uart_puts("  ac             : continuous auto-range (any key stops)\r\n");
    uart_puts("  v              : read P4.5 (VOUT+) and P4.4 (VOUT-) once\r\n");
    uart_puts("  vc [ms]        : continuous pin monitor, aligned table, 20..5000 ms (default 200)\r\n");
    uart_puts("  vcsv [ms]      : continuous pin monitor, raw CSV for logging\r\n");
    uart_puts("  p              : print settings\r\n");
    uart_puts("  h or ?         : this help\r\n");
}

static void print_settings(void)
{
    uart_puts("S1 = "); uart_putf(S1, 1); uart_puts(" V/(A*T), S2 = "); uart_putf(S2, 1);
    uart_puts(" V/(A*T)\r\nI1 = "); uart_putf(I1 * 1000.0f, 3);
    uart_puts(" mA, I2 = "); uart_putf(I2 * 1000.0f, 3);
    uart_puts(" mA\r\nMode = "); uart_putc(mode);
    uart_puts(", RAB = "); uart_putf(rab_ohms, 0);
    uart_puts(" ohm\r\nINA gain = "); uart_putf(cur_ina_gain, 3);
    uart_puts(" (RG "); uart_putf(code_to_ohms(cur_code), 0);
    uart_puts(" ohm), FDA gain = "); uart_putf(fda_gain[cur_row], 3);
    uart_puts(" (s"); uart_putu(cur_row); uart_puts(")\r\n");
}

static uint8_t parse_float(const char **p, float *out)
{
    const char *s = *p;
    float v = 0.0f, frac = 0.1f;
    uint8_t neg = 0, n = 0;

    while (*s == ' ') s++;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') { v = v * 10.0f + (float)(*s - '0'); s++; n++; }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') { v += frac * (float)(*s - '0'); frac *= 0.1f; s++; n++; }
    }
    if (n == 0) return 0;
    *p = s;
    *out = neg ? -v : v;
    return 1;
}

static uint8_t eq(const char *a, const char *b)
{
    while (*a && *a == *b) { a++; b++; }
    return (uint8_t)(*a == *b);
}

static int8_t fda_row_for(float g)
{
    uint8_t r;
    for (r = 1; r <= 4; r++) if (fabsf(FDA_NOM[r] - g) < 0.01f) return (int8_t)r;
    return -1;
}

static uint32_t parse_period(const char **p)
{
    float v;
    if (!parse_float(p, &v)) v = 200.0f;
    if (v < 20.0f)   v = 20.0f;
    if (v > 5000.0f) v = 5000.0f;
    return (uint32_t)v;
}

static void handle_line(const char *line)
{
    const char *p = line;
    char  w[8];
    uint8_t n = 0;
    float v, v2;
    int8_t r;

    while (*p == ' ') p++;
    while (*p && *p != ' ' && n < sizeof(w) - 1) {
        char c = *p++;
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
        w[n++] = c;
    }
    w[n] = '\0';
    if (n == 0) return;

    if (eq(w, "k") || eq(w, "k1") || eq(w, "k2")) {
        if (parse_float(&p, &v) && v > 0.0f) {
            if (w[1] != '2') S1 = v;
            if (w[1] != '1') S2 = v;
            uart_puts("Sensitivity set: S1 = "); uart_putf(S1, 1);
            uart_puts(", S2 = "); uart_putf(S2, 1); uart_puts(" V/(A*T)\r\n");
        } else uart_puts("Invalid: k <V/(A*T)>, e.g. k 2000\r\n");
    }
    else if (eq(w, "i") || eq(w, "i1") || eq(w, "i2")) {
        if (parse_float(&p, &v) && v > 0.0f && v <= 20.0f) {
            if (w[1] != '2') I1 = v / 1000.0f;
            if (w[1] != '1') I2 = v / 1000.0f;
            uart_puts("Bias current set: I1 = "); uart_putf(I1 * 1000.0f, 3);
            uart_puts(" mA, I2 = "); uart_putf(I2 * 1000.0f, 3); uart_puts(" mA\r\n");
        } else uart_puts("Invalid: i <mA>, e.g. i 1.0\r\n");
    }
    else if (eq(w, "mode")) {
        while (*p == ' ') p++;
        if (*p == 'd' || *p == 'D' || *p == '1' || *p == '2') {
            mode = (*p == 'D') ? 'd' : *p;
            uart_puts("Mode = "); uart_putc(mode); uart_puts("\r\n");
        } else uart_puts("Invalid: mode d | mode 1 | mode 2\r\n");
    }
    else if (eq(w, "gi")) {
        if (parse_float(&p, &v) && v >= 2.0f && v <= 17.5f) {
            apply_config(ina_gain_to_code(v), cur_row);
            uart_puts("INA gain = "); uart_putf(cur_ina_gain, 3);
            uart_puts(" (RG "); uart_putf(code_to_ohms(cur_code), 0); uart_puts(" ohm)\r\n");
        } else uart_puts("Invalid: gi <2.0 .. 17.5>\r\n");
    }
    else if (eq(w, "gf")) {
        if (parse_float(&p, &v) && (r = fda_row_for(v)) > 0) {
            apply_config(cur_code, (uint8_t)r);
            uart_puts("FDA gain = "); uart_putf(fda_gain[r], 3);
            uart_puts(" (s"); uart_putu((uint32_t)r); uart_puts(")\r\n");
        } else uart_puts("Invalid: gf 1 | 2 | 4 | 6\r\n");
    }
    else if (eq(w, "gfc")) {
        if (parse_float(&p, &v) && (r = fda_row_for(v)) > 0 && parse_float(&p, &v2) && v2 > 0.0f) {
            fda_gain[r] = v2;
            uart_puts("FDA setting "); uart_putu((uint32_t)FDA_NOM[r]);
            uart_puts(" calibrated to "); uart_putf(v2, 3); uart_puts(" V/V\r\n");
        } else uart_puts("Invalid: gfc <1|2|4|6> <measured gain>\r\n");
    }
    else if (eq(w, "kab")) {
        if (parse_float(&p, &v) && v > 10000.0f && v < 100000.0f) {
            rab_ohms = v;
            ina_presets_update();
            cur_ina_gain = code_to_ina_gain(cur_code);
            uart_puts("RAB updated; offsets cleared - run za again\r\n");
        } else uart_puts("Invalid: kab <ohms>, e.g. kab 47000\r\n");
    }
    else if (eq(w, "z"))  zero_current();
    else if (eq(w, "za")) zero_all();
    else if (eq(w, "m"))  measure_manual();
    else if (eq(w, "a"))  measure_auto();
    else if (eq(w, "ac")) {
        uart_puts("Continuous auto-range, press any key to stop\r\n");
        while (1) {
            measure_auto();
            if (EUSCI_A0->IFG & EUSCI_A_IFG_RXIFG) { (void)EUSCI_A0->RXBUF; break; }
            if (!params_ok()) break;
        }
        uart_puts("Stopped\r\n");
    }
    else if (eq(w, "v"))    monitor(MON_ONCE, 0);
    else if (eq(w, "vc"))   monitor(MON_TABLE, parse_period(&p));
    else if (eq(w, "vcsv")) monitor(MON_CSV,   parse_period(&p));
    else if (eq(w, "p"))  print_settings();
    else if (eq(w, "h") || eq(w, "?")) print_help();
    else uart_puts("Unknown command, type h for help\r\n");
}

/* ================================================================ */
/* Main                                                              */
/* ================================================================ */
int main(void)
{
    char    line[40];
    uint8_t len = 0;

    WDT_A->CTL = WDT_A_CTL_PW | WDT_A_CTL_HOLD;

    clock_init();
    systick_init();
    uart_init();
    spi_init();
    switches_init();
    adc_init();
    ina_presets_update();

    apply_config(ina_code[0], FDA_ORDER[0]);      /* safe start: lowest gain */

    uart_puts("\r\nMSP432 Dual Hall Plate Field Meter (0.1 .. 10 mT)\r\n");
    uart_puts("Setup: k <S>, i <mA>, place plates in zero field, za, then a / ac\r\n");
    print_help();

    while (1) {
        if (EUSCI_A0->IFG & EUSCI_A_IFG_RXIFG) {
            char c = (char)EUSCI_A0->RXBUF;

            if (c == '\r' || c == '\n') {
                uart_puts("\r\n");
                line[len] = '\0';
                handle_line(line);
                len = 0;
            } else if ((c == 0x08 || c == 0x7F) && len > 0) {
                len--;
                uart_puts("\b \b");
            } else if (c >= ' ' && len < sizeof(line) - 1) {
                line[len++] = c;
                uart_putc(c);
            }
        }
    }
}
