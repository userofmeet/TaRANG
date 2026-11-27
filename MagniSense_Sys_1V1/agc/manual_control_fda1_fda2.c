#include <ti/devices/msp432p4xx/inc/msp.h>
#include <stdint.h>
#include <math.h>

/*
 * MSP432P401R - Dual HW322B Hall plate field meter (0.1 mT .. 10 mT)
 * Chain: INA (AD8226 x2) -> FDA1 (THS4531) -> FDA2 (THS4531), both FDAs read by ADC14
 *
 * Signal chain:
 *   Hall plate 1 -> AD8226 INA-1 (RG = AD8403 ch1) --+
 *                                                     +--> FDA1 (G1 = 1/2/4/6) --> FDA2 (G2 = 1/2/4/6)
 *   Hall plate 2 -> AD8226 INA-2 (RG = AD8403 ch2) --+        |                        |
 *                                                          ADC A8/A9 (diff)        ADC A6/A7 (diff)
 *   No HPF: DC path, offsets removed by zero-field calibration (z / za).
 *
 *   V_FDA1 = K_FDA*G_FDA1*( K_INA*G_INA*Vdiff1 + K_INA*G_INA*Vdiff2 ) + off1
 *   V_FDA2 = FDA2_SIGN*K_FDA2*G_FDA2*V_FDA1                          + off2
 *   Vdiff_n = S_n * I_n * B
 *   => B from FDA1 = (V_FDA1 - off1) / (CHAIN1 * den)
 *      B from FDA2 = (V_FDA2 - off2) / (CHAIN1 * FDA2_SIGN*K_FDA2*G_FDA2 * den)
 *      CHAIN1 = K_FDA*K_INA*G_FDA1*G_INA,  den = S1*I1 + S2*I2 (mode d), S1*I1 (mode 1), S2*I2 (mode 2)
 *
 * Pins
 *   SPI  (eUSCI_B0): P1.5 = CLK, P1.6 = SDI, P1.7 = CS (GPIO)        -> AD8403
 *   UART (eUSCI_A0): P1.2 = RXD, P1.3 = TXD, 115200 8N1, SMCLK = 3 MHz
 *   FDA1 switches  : SW1 IN1..IN4 = P2.3, P2.4, P2.6, P2.7   (TS12A44513, + side)
 *                    SW2 IN1..IN4 = P5.0, P5.1, P5.2, P5.5   (TS12A44513, - side)
 *   FDA2 switches  : SW3 IN1..IN4 = P3.5, P3.6, P3.7, P3.0   (TS12A44513, + side)   <- check PCB
 *                    SW4 IN1..IN4 = P6.4, P6.5, P6.6, P6.7   (TS12A44513, - side)   <- check PCB
 *   ADC14 diff     : FDA1: P4.5 = A8 (+) <- FDA1 VOUT+,  P4.4 = A9 (-) <- FDA1 VOUT-
 *                    FDA2: P4.7 = A6 (+) <- FDA2 VOUT+,  P4.6 = A7 (-) <- FDA2 VOUT-
 *
 * FDA switch position -> gain (characterization sheet): s1 = 4, s2 = 2, s3 = 1, s4 = 6 (FDA1 and FDA2)
 *
 * Pin monitor: v (labelled block), vc [ms] (table, terminal >= 120 columns), vcsv [ms] (CSV)
 */

/* ---------------- User-tunable configuration ---------------- */
#define VREF_V          3.30f      /* ADC14 reference = AVCC; enter measured AVCC for accuracy   */
#define MEAS_WINDOW_MS  100u       /* averaging window: integer cycles of 50 Hz and 60 Hz        */
#define SETTLE_MS       20u        /* wait after any gain change                                 */
#define POT_CH_INA1     1u         /* AD8403 channel used as RG of INA-1                         */
#define POT_CH_INA2     2u         /* AD8403 channel used as RG of INA-2                         */
#define INA_RG_K        49400.0f   /* AD8226: G = 1 + 49.4k/RG                                   */
#define RG_MIN_OHMS     3000.0f    /* allowed RG range 3k .. 49k                                 */
#define RG_MAX_OHMS     49000.0f
#define FDA_TARGET_FRAC 0.70f      /* auto-range: predicted |Vdiff| of FDA1 AND FDA2 < 70 % VREF  */
#define FDA_SAT_FRAC    0.90f      /* above 90 % of VREF = treated as saturated                  */
#define INA_OUT_LIM_V   1.00f      /* max allowed |signal swing| at each INA output              */
#define B_SPEC_MIN_MT   0.1f
#define B_SPEC_MAX_MT   10.0f
#define DIR_SIGN1       1.0f       /* -1.0f if FDA1 ADC +/- wiring (A8/A9) is swapped            */
#define DIR_SIGN2       1.0f       /* -1.0f if FDA2 ADC +/- wiring (A6/A7) is swapped            */
#define K_FDA           2.0f       /* factor in front of G_FDA1 (keep your characterized value)  */
#define K_INA           2.0f       /* factor in front of each G_INA*Vdiff                        */
#define K_FDA2          1.0f       /* FDA2 is diff-in/diff-out: Vout2 = K_FDA2*G_FDA2*Vout1      */
#define FDA2_SIGN      (-1.0f)     /* -1: FDA1 VOUT+ wired to FDA2 VIN- (inverting), else +1     */
#define CHAIN1(gf1, gi)      (K_FDA * K_INA * (gf1) * (gi))               /* V_FDA1 per V of Vdiff */
#define CHAIN2(gf1, gi, gf2) (CHAIN1(gf1, gi) * FDA2_SIGN * K_FDA2 * (gf2))  /* V_FDA2 per V (signed) */

/* ---------------- AD8403 ---------------- */
#define RWIPER_OHMS  50.0f
#define CSPIN        BIT7          /* P1.7 */
static float rab_ohms = 50000.0f;  /* nominal; set measured value with 'kab' */

/* ---------------- Switch pins ---------------- */
/* FDA1 */
static const uint8_t SW1_PINS[4] = { BIT3, BIT4, BIT6, BIT7 };   /* P2 */
static const uint8_t SW2_PINS[4] = { BIT0, BIT1, BIT2, BIT5 };   /* P5 */
#define SW1_MASK  (BIT3 | BIT4 | BIT6 | BIT7)
#define SW2_MASK  (BIT0 | BIT1 | BIT2 | BIT5)
/* FDA2 (edit to your PCB) */
static const uint8_t SW3_PINS[4] = { BIT5, BIT6, BIT7, BIT0 };   /* P3 */
static const uint8_t SW4_PINS[4] = { BIT4, BIT5, BIT6, BIT7 };   /* P6 */
#define SW3_MASK  (BIT5 | BIT6 | BIT7 | BIT0)
#define SW4_MASK  (BIT4 | BIT5 | BIT6 | BIT7)
static const uint8_t IS_NC[4] = { 0, 1, 0, 1 };                  /* TS12A44513: IN2, IN4 are NC */

/* ---------------- Gain tables ---------------- */
static const float   FDA_NOM[5]   = { 0.0f, 4.0f, 2.0f, 1.0f, 6.0f };  /* index = switch row     */
static float         fda1_gain[5] = { 0.0f, 4.0f, 2.0f, 1.0f, 6.0f };  /* calibratable (gfc)     */
static float         fda2_gain[5] = { 0.0f, 4.0f, 2.0f, 1.0f, 6.0f };  /* calibratable (gfc2)    */
static const uint8_t FDA_ORDER[4] = { 3, 2, 1, 4 };                    /* rows by rising gain     */

#define N_INA 4
static const float INA_PRESET[N_INA] = { 2.0f, 5.0f, 10.0f, 15.0f };  /* auto-range INA gains */
static uint8_t     ina_code[N_INA];
static float       ina_gain_act[N_INA];

/* ---------------- State ---------------- */
static float   S1 = 0.0f, S2 = 0.0f;   /* sensitivity, V/(A*T) */
static float   I1 = 0.0f, I2 = 0.0f;   /* bias current, A      */
static char    mode = 'd';             /* 'd', '1', '2'        */

static uint8_t cur_code;               /* digipot code (both INAs) */
static float   cur_ina_gain;
static uint8_t cur_r1;                 /* FDA1 switch row 1..4 */
static uint8_t cur_r2;                 /* FDA2 switch row 1..4 */

/* zero-field offsets: FDA1 depends on (INA, FDA1); FDA2 on (INA, FDA1, FDA2) */
static float   off1_tab[N_INA][5];
static uint8_t off1_ok[N_INA][5];
static float   off2_tab[N_INA][5][5];
static uint8_t off2_ok[N_INA][5][5];
static float   man_o1, man_o2;          /* offsets for a manual (non-preset) setting */
static uint8_t man_ok, man_code, man_r1, man_r2;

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

static void put_rep(char c, uint8_t n)
{
    while (n--) uart_putc(c);
}

static void put_sw(const char *s, uint8_t w)
{
    uint8_t n = 0;
    while (s[n]) n++;
    if (n < w) put_rep(' ', (uint8_t)(w - n));
    uart_puts(s);
}

static void put_fw(float v, uint8_t dec, uint8_t w)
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

static void offsets_clear(void)
{
    uint8_t i, a, b;
    for (i = 0; i < N_INA; i++)
        for (a = 0; a < 5; a++) {
            off1_ok[i][a] = 0;
            for (b = 0; b < 5; b++) off2_ok[i][a][b] = 0;
        }
    man_ok = 0;
}

static void ina_presets_update(void)
{
    uint8_t i;
    for (i = 0; i < N_INA; i++) {
        ina_code[i]     = ina_gain_to_code(INA_PRESET[i]);
        ina_gain_act[i] = code_to_ina_gain(ina_code[i]);
    }
    offsets_clear();
}

/* ================================================================ */
/* Switches (FDA1 and FDA2 gain)                                     */
/* ================================================================ */
/* row = 1..4: switch 'row' ON in both ICs of that FDA, others OFF. row = 0: all OFF */
static void SetOutputs1(uint8_t row)                  /* FDA1: SW1 (P2) + SW2 (P5) */
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        uint8_t want_on = (row == (uint8_t)(i + 1));
        uint8_t level   = IS_NC[i] ? !want_on : want_on;
        if (level) { P2->OUT |=  SW1_PINS[i]; P5->OUT |=  SW2_PINS[i]; }
        else       { P2->OUT &= ~SW1_PINS[i]; P5->OUT &= ~SW2_PINS[i]; }
    }
}

static void SetOutputs2(uint8_t row)                  /* FDA2: SW3 (P3) + SW4 (P6) */
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        uint8_t want_on = (row == (uint8_t)(i + 1));
        uint8_t level   = IS_NC[i] ? !want_on : want_on;
        if (level) { P3->OUT |=  SW3_PINS[i]; P6->OUT |=  SW4_PINS[i]; }
        else       { P3->OUT &= ~SW3_PINS[i]; P6->OUT &= ~SW4_PINS[i]; }
    }
}

static void switches_init(void)
{
    P2->SEL0 &= ~SW1_MASK;  P2->SEL1 &= ~SW1_MASK;
    P5->SEL0 &= ~SW2_MASK;  P5->SEL1 &= ~SW2_MASK;
    P3->SEL0 &= ~SW3_MASK;  P3->SEL1 &= ~SW3_MASK;
    P6->SEL0 &= ~SW4_MASK;  P6->SEL1 &= ~SW4_MASK;
    SetOutputs1(0);
    SetOutputs2(0);
    P2->DIR |= SW1_MASK;
    P5->DIR |= SW2_MASK;
    P3->DIR |= SW3_MASK;
    P6->DIR |= SW4_MASK;
}

/* ================================================================ */
/* Gain configuration                                                */
/* ================================================================ */
static float chain1_now(void) { return CHAIN1(fda1_gain[cur_r1], cur_ina_gain); }
static float chain2_now(void) { return CHAIN2(fda1_gain[cur_r1], cur_ina_gain, fda2_gain[cur_r2]); }

static void apply_config(uint8_t code, uint8_t r1, uint8_t r2)
{
    ad8403_write(POT_CH_INA1, code);
    ad8403_write(POT_CH_INA2, code);
    SetOutputs1(r1);
    SetOutputs2(r2);
    cur_code     = code;
    cur_r1       = r1;
    cur_r2       = r2;
    cur_ina_gain = code_to_ina_gain(code);
    delay_ms(SETTLE_MS);
}

static int8_t preset_index(uint8_t code)
{
    uint8_t i;
    for (i = 0; i < N_INA; i++) if (ina_code[i] == code) return (int8_t)i;
    return -1;
}

/* returns bit0 = FDA1 offset valid, bit1 = FDA2 offset valid */
static uint8_t get_offsets(uint8_t code, uint8_t r1, uint8_t r2, float *o1, float *o2)
{
    int8_t  i = preset_index(code);
    uint8_t ok = 0;
    *o1 = 0.0f; *o2 = 0.0f;
    if (i >= 0) {
        if (off1_ok[i][r1])     { *o1 = off1_tab[i][r1];     ok |= 1u; }
        if (off2_ok[i][r1][r2]) { *o2 = off2_tab[i][r1][r2]; ok |= 2u; }
    }
    if (man_ok && man_code == code && man_r1 == r1) {
        if (!(ok & 1u)) { *o1 = man_o1; ok |= 1u; }
        if (!(ok & 2u) && man_r2 == r2) { *o2 = man_o2; ok |= 2u; }
    }
    return ok;
}

/* ================================================================ */
/* ADC14: FDA1 = A8(+)/A9(-), FDA2 = A6(+)/A7(-)                     */
/* ================================================================ */
/* MCTL[0..1] : A8/A9 diff, A6/A7 diff (sequence)        -> field measurement
 * MCTL[2..5] : A8, A9, A6, A7 single-ended (sequence)   -> pin monitor            */
static void adc_mode_diff(void)
{
    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0 &= ~ADC14_CTL0_CONSEQ_3;
    ADC14->CTL0 |= ADC14_CTL0_CONSEQ_1 | ADC14_CTL0_MSC;        /* one trigger -> both FDAs */
    ADC14->CTL1  = ADC14_CTL1_RES__14BIT | (0u << ADC14_CTL1_CSTARTADD_OFS);
    ADC14->CTL0 |= ADC14_CTL0_ENC;
}

static void adc_mode_se(void)
{
    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0 &= ~ADC14_CTL0_CONSEQ_3;
    ADC14->CTL0 |= ADC14_CTL0_CONSEQ_1 | ADC14_CTL0_MSC;        /* one trigger -> 4 pins */
    ADC14->CTL1  = ADC14_CTL1_RES__14BIT | (2u << ADC14_CTL1_CSTARTADD_OFS);
    ADC14->CTL0 |= ADC14_CTL0_ENC;
}

static void adc_init(void)
{
    P4->SEL0 |= BIT4 | BIT5 | BIT6 | BIT7;       /* P4.5 = A8, P4.4 = A9, P4.7 = A6, P4.6 = A7 */
    P4->SEL1 |= BIT4 | BIT5 | BIT6 | BIT7;

    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0  = ADC14_CTL0_SHT0__32 | ADC14_CTL0_SHP | ADC14_CTL0_SSEL__SMCLK | ADC14_CTL0_ON;
    ADC14->MCTL[0] = ADC14_MCTLN_INCH_8 | ADC14_MCTLN_DIF | ADC14_MCTLN_VRSEL_0;
    ADC14->MCTL[1] = ADC14_MCTLN_INCH_6 | ADC14_MCTLN_DIF | ADC14_MCTLN_VRSEL_0 | ADC14_MCTLN_EOS;
    ADC14->MCTL[2] = ADC14_MCTLN_INCH_8 | ADC14_MCTLN_VRSEL_0;
    ADC14->MCTL[3] = ADC14_MCTLN_INCH_9 | ADC14_MCTLN_VRSEL_0;
    ADC14->MCTL[4] = ADC14_MCTLN_INCH_6 | ADC14_MCTLN_VRSEL_0;
    ADC14->MCTL[5] = ADC14_MCTLN_INCH_7 | ADC14_MCTLN_VRSEL_0 | ADC14_MCTLN_EOS;
    adc_mode_diff();
}

static void adc_read_se(int32_t *p1, int32_t *n1, int32_t *p2, int32_t *n2)  /* 0 .. 16383 */
{
    ADC14->CTL0 |= ADC14_CTL0_SC;
    while (!(ADC14->IFGR0 & ADC14_IFGR0_IFG5));
    *p1 = (int32_t)(ADC14->MEM[2] & 0x3FFFu);
    *n1 = (int32_t)(ADC14->MEM[3] & 0x3FFFu);
    *p2 = (int32_t)(ADC14->MEM[4] & 0x3FFFu);
    *n2 = (int32_t)(ADC14->MEM[5] & 0x3FFFu);
}

static void adc_read_diff(int32_t *d1, int32_t *d2)                         /* -8192 .. +8191 */
{
    ADC14->CTL0 |= ADC14_CTL0_SC;
    while (!(ADC14->IFGR0 & ADC14_IFGR0_IFG1));
    *d1 = (int32_t)(ADC14->MEM[0] & 0x3FFFu) - 8192;
    *d2 = (int32_t)(ADC14->MEM[1] & 0x3FFFu) - 8192;
}

typedef struct { int64_t sum, sumsq; int32_t mn, mx; } acc_t;

static void acc_reset(acc_t *a) { a->sum = 0; a->sumsq = 0; a->mn = 8191; a->mx = -8192; }

static void acc_add(acc_t *a, int32_t x)
{
    a->sum += x; a->sumsq += (int64_t)x * x;
    if (x < a->mn) a->mn = x;
    if (x > a->mx) a->mx = x;
}

static void acc_done(const acc_t *a, int64_t n, float sign, meas_t *m)
{
    float   k = VREF_V / 8192.0f;
    int64_t var_num = n * a->sumsq - a->sum * a->sum;
    m->n      = (uint32_t)n;
    m->mean   = sign * (float)((double)a->sum / (double)n) * k;
    m->vmin   = sign * (float)(sign > 0 ? a->mn : a->mx) * k;
    m->vmax   = sign * (float)(sign > 0 ? a->mx : a->mn) * k;
    m->ac_rms = (var_num > 0) ? (float)(sqrt((double)var_num) / (double)n) * k : 0.0f;
}

/* measure FDA1 and FDA2 differential outputs over MEAS_WINDOW_MS */
static void measure(meas_t *m1, meas_t *m2)
{
    acc_t    a1, a2;
    int64_t  n = 0;
    int32_t  d1, d2;
    uint32_t t0 = SysTick->VAL;

    acc_reset(&a1); acc_reset(&a2);
    while (ticks_since(t0) < MEAS_WINDOW_MS * 3000u) {
        adc_read_diff(&d1, &d2);
        acc_add(&a1, d1); acc_add(&a2, d2); n++;
    }
    acc_done(&a1, n, DIR_SIGN1, m1);
    acc_done(&a2, n, DIR_SIGN2, m2);
}

static float peak_net(const meas_t *m, float off)
{
    float a = fabsf(m->vmax - off), b = fabsf(m->vmin - off);
    return (a > b) ? a : b;
}

static uint8_t is_sat(const meas_t *m) { return peak_net(m, 0.0f) >= FDA_SAT_FRAC * VREF_V; }

/* ================================================================ */
/* Field computation and report                                      */
/* ================================================================ */
static float den_si(void)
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

static void put_dir(float b_mt, float lsb_mt)
{
    if (fabsf(b_mt) < 2.0f * lsb_mt) uart_puts("undefined (|B| below resolution)");
    else if (b_mt > 0.0f)            uart_puts("POSITIVE (+)");
    else                             uart_puts("NEGATIVE (-)");
}

static void report(const char *title, const meas_t *m1, const meas_t *m2)
{
    float   o1, o2, den = den_si();
    float   g1 = chain1_now(), g2 = chain2_now();
    uint8_t ok = get_offsets(cur_code, cur_r1, cur_r2, &o1, &o2);
    uint8_t sat1 = is_sat(m1), sat2 = is_sat(m2);
    float   net1 = m1->mean - o1, net2 = m2->mean - o2;
    float   b1 = net1 / (g1 * den) * 1000.0f;
    float   b2 = net2 / (g2 * den) * 1000.0f;
    float   lsb1 = (VREF_V / 8192.0f) / fabsf(g1 * den) * 1000.0f;
    float   lsb2 = (VREF_V / 8192.0f) / fabsf(g2 * den) * 1000.0f;
    uint8_t use2 = (!sat2 && (ok & 2u)) || sat1;          /* FDA2 preferred (finer LSB) */
    float   bb   = use2 ? b2 : b1;

    uart_puts("\r\n---- "); uart_puts(title); uart_puts(" ----\r\n");
    uart_puts("INA gain    : "); uart_putf(cur_ina_gain, 3);
    uart_puts(" V/V  (RG = "); uart_putf(code_to_ohms(cur_code) / 1000.0f, 2);
    uart_puts(" kOhm, pot code "); uart_putu(cur_code); uart_puts(")\r\n");
    uart_puts("FDA1 gain   : "); uart_putf(fda1_gain[cur_r1], 3);
    uart_puts(" V/V  (switch s"); uart_putu(cur_r1); uart_puts(", nominal ");
    uart_putu((uint32_t)FDA_NOM[cur_r1]); uart_puts(")\r\n");
    uart_puts("FDA2 gain   : "); uart_putf(fda2_gain[cur_r2], 3);
    uart_puts(" V/V  (switch s"); uart_putu(cur_r2); uart_puts(", nominal ");
    uart_putu((uint32_t)FDA_NOM[cur_r2]); uart_puts(")\r\n");
    uart_puts("Chain gain  : to FDA1 "); uart_putf(g1, 2);
    uart_puts(" V/V, to FDA2 "); uart_putf(g2, 2); uart_puts(" V/V (signed)\r\n");
    uart_puts("Bias current: I1 = "); uart_putf(I1 * 1000.0f, 3);
    uart_puts(" mA, I2 = "); uart_putf(I2 * 1000.0f, 3); uart_puts(" mA\r\n");
    uart_puts("Sensitivity : S1 = "); uart_putf(S1, 1);
    uart_puts(" V/(A*T), S2 = "); uart_putf(S2, 1); uart_puts(" V/(A*T)\r\n");
    uart_puts("Mode        : ");
    uart_puts(mode == 'd' ? "d (both plates)\r\n" : mode == '1' ? "1 (plate 1 only)\r\n" : "2 (plate 2 only)\r\n");

    uart_puts("V_FDA1 diff : "); uart_putf(m1->mean * 1000.0f, 3);
    uart_puts(" mV, offset "); uart_putf(o1 * 1000.0f, 3);
    uart_puts(" mV, net "); uart_putf(net1 * 1000.0f, 3); uart_puts(" mV");
    if (sat1) uart_puts("  SATURATED");
    uart_puts("\r\nV_FDA2 diff : "); uart_putf(m2->mean * 1000.0f, 3);
    uart_puts(" mV, offset "); uart_putf(o2 * 1000.0f, 3);
    uart_puts(" mV, net "); uart_putf(net2 * 1000.0f, 3); uart_puts(" mV");
    if (sat2) uart_puts("  SATURATED");
    uart_puts("  ("); uart_putu(m1->n); uart_puts(" samples)\r\n");
    if (!(ok & 1u)) uart_puts("WARNING     : no FDA1 zero-field offset for this setting (run z or za)\r\n");
    if (!(ok & 2u)) uart_puts("WARNING     : no FDA2 zero-field offset for this setting (run z or za)\r\n");

    uart_puts("B from FDA1 : "); uart_putf(b1, 4); uart_puts(" mT  (res "); uart_putf(lsb1, 5);
    uart_puts(" mT/LSB, AC "); uart_putf(m1->ac_rms / fabsf(g1 * den) * 1000.0f, 4); uart_puts(" mT rms)\r\n");
    uart_puts("B from FDA2 : "); uart_putf(b2, 4); uart_puts(" mT  (res "); uart_putf(lsb2, 5);
    uart_puts(" mT/LSB, AC "); uart_putf(m2->ac_rms / fabsf(g2 * den) * 1000.0f, 4); uart_puts(" mT rms)\r\n");
    uart_puts("FDA1 vs FDA2: "); uart_putf(b2 - b1, 4); uart_puts(" mT difference\r\n");

    uart_puts("Field |B|   : "); uart_putf(fabsf(bb), 4);
    uart_puts(use2 ? " mT  (from FDA2)" : " mT  (from FDA1)");
    if (fabsf(bb) < B_SPEC_MIN_MT) uart_puts("  (below 0.1 mT spec)");
    if (fabsf(bb) > B_SPEC_MAX_MT) uart_puts("  (above 10 mT spec)");
    uart_puts("\r\nDirection   : "); put_dir(bb, use2 ? lsb2 : lsb1); uart_puts("\r\n");
}

/* ================================================================ */
/* Measurement algorithms                                            */
/* ================================================================ */
static void measure_manual(void)
{
    meas_t m1, m2;
    if (!params_ok()) return;
    measure(&m1, &m2);
    report("Measurement (manual gain)", &m1, &m2);
}

/* Highest |total gain| preset combo (INA x FDA1 x FDA2) whose predicted FDA1, FDA2 and
 * INA outputs stay inside limits. Ties: higher INA gain, then higher FDA1 gain.      */
static uint8_t pick_best(float bpk, float den, int8_t *bi, uint8_t *b1, uint8_t *b2, float gmax)
{
    uint8_t i, j, k, r1, r2, found = 0;
    float   best = -1.0f, bgi = 0.0f, bg1 = 0.0f, g1, g2, o1, o2;

    for (i = 0; i < N_INA; i++) {
        float pred_ina = bpk * K_INA * ina_gain_act[i] * max_si();
        if (pred_ina > INA_OUT_LIM_V) continue;
        for (j = 0; j < 4; j++) {
            r1 = FDA_ORDER[j];
            g1 = fabsf(CHAIN1(fda1_gain[r1], ina_gain_act[i]));
            for (k = 0; k < 4; k++) {
                r2 = FDA_ORDER[k];
                g2 = fabsf(CHAIN2(fda1_gain[r1], ina_gain_act[i], fda2_gain[r2]));
                if (g2 >= gmax) continue;
                get_offsets(ina_code[i], r1, r2, &o1, &o2);
                if (bpk * g1 * den + fabsf(o1) > FDA_TARGET_FRAC * VREF_V) continue;
                if (bpk * g2 * den + fabsf(o2) > FDA_TARGET_FRAC * VREF_V) continue;
                if (g2 > best * 1.0001f ||
                    (g2 > best * 0.9999f && (ina_gain_act[i] > bgi ||
                                             (ina_gain_act[i] == bgi && g1 > bg1)))) {
                    best = g2; bgi = ina_gain_act[i]; bg1 = g1;
                    *bi = (int8_t)i; *b1 = r1; *b2 = r2; found = 1;
                }
            }
        }
    }
    return found;
}

static void measure_auto(void)
{
    meas_t  m1, m2;
    float   o1, o2, pk, bpk, den, gnow;
    int8_t  bi = 0;
    uint8_t br1 = FDA_ORDER[0], br2 = FDA_ORDER[0], tries;

    if (!params_ok()) return;
    den = fabsf(den_si());

    /* 1. Coarse read at the lowest gain (INA ~2, FDA1 1, FDA2 1) */
    apply_config(ina_code[0], FDA_ORDER[0], FDA_ORDER[0]);
    measure(&m1, &m2);
    if (is_sat(&m1) && is_sat(&m2)) {
        report("OVER-RANGE at minimum gain", &m1, &m2);
        return;
    }
    get_offsets(cur_code, cur_r1, cur_r2, &o1, &o2);

    /* 2. Peak field estimate (FDA2 if not clipped, else FDA1) -> best gain */
    if (!is_sat(&m2)) { pk = peak_net(&m2, o2); bpk = pk / (fabsf(chain2_now()) * den); }
    else              { pk = peak_net(&m1, o1); bpk = pk / (fabsf(chain1_now()) * den); }
    if (pick_best(bpk, den, &bi, &br1, &br2, 1.0e9f)) apply_config(ina_code[bi], br1, br2);

    /* 3. Fine read; step down while FDA1 or FDA2 clips */
    for (tries = 0; tries < 64; tries++) {
        measure(&m1, &m2);
        if (!is_sat(&m1) && !is_sat(&m2)) break;
        gnow = fabsf(chain2_now());
        bi = 0; br1 = FDA_ORDER[0]; br2 = FDA_ORDER[0];
        if (!pick_best(0.0f, den, &bi, &br1, &br2, gnow)) break;      /* next lower total gain */
        apply_config(ina_code[bi], br1, br2);
    }
    report("Measurement (auto-range)", &m1, &m2);
}

/* Zero-field offset calibration: plates in zero field, bias ON */
static void zero_current(void)
{
    meas_t m1, m2;
    int8_t i = preset_index(cur_code);
    measure(&m1, &m2);
    if (i >= 0) {
        off1_tab[i][cur_r1] = m1.mean;          off1_ok[i][cur_r1] = 1;
        off2_tab[i][cur_r1][cur_r2] = m2.mean;  off2_ok[i][cur_r1][cur_r2] = 1;
    }
    man_o1 = m1.mean; man_o2 = m2.mean;
    man_code = cur_code; man_r1 = cur_r1; man_r2 = cur_r2; man_ok = 1;
    uart_puts("Offsets stored: FDA1 "); uart_putf(m1.mean * 1000.0f, 3);
    uart_puts(" mV, FDA2 "); uart_putf(m2.mean * 1000.0f, 3); uart_puts(" mV\r\n");
}

static void zero_all(void)
{
    meas_t  m1, m2;
    uint8_t i, j, k, r1, r2;
    uint8_t keep_code = cur_code, keep_r1 = cur_r1, keep_r2 = cur_r2;

    uart_puts("Zero-field calibration of all 64 auto-range settings (keep B = 0)...\r\n");
    for (i = 0; i < N_INA; i++) {
        for (j = 0; j < 4; j++) {
            r1 = FDA_ORDER[j];
            for (k = 0; k < 4; k++) {
                r2 = FDA_ORDER[k];
                apply_config(ina_code[i], r1, r2);
                measure(&m1, &m2);
                off1_tab[i][r1] = m1.mean;      off1_ok[i][r1] = 1;
                off2_tab[i][r1][r2] = m2.mean;  off2_ok[i][r1][r2] = 1;
                uart_puts("  G_INA "); uart_putf(ina_gain_act[i], 2);
                uart_puts(", G_FDA1 "); uart_putu((uint32_t)FDA_NOM[r1]);
                uart_puts(", G_FDA2 "); uart_putu((uint32_t)FDA_NOM[r2]);
                uart_puts(": FDA1 "); uart_putf(m1.mean * 1000.0f, 3);
                uart_puts(" mV, FDA2 "); uart_putf(m2.mean * 1000.0f, 3); uart_puts(" mV\r\n");
            }
        }
    }
    apply_config(keep_code, keep_r1, keep_r2);
    uart_puts("Done.\r\n");
}

/* ================================================================ */
/* Pin monitor: FDA1 (P4.5 / P4.4) and FDA2 (P4.7 / P4.6)            */
/* ================================================================ */
#define MON_SE_N       128u
#define MON_DIF_N      512u
#define MON_HDR_EVERY  20u
#define MON_RAIL_CNT   164                       /* ~1 % of 16384 counts = near rail */

#define MON_ONCE   0u
#define MON_TABLE  1u
#define MON_CSV    2u

/* table column widths */
#define W_T    8
#define W_V    8
#define W_VD   9
#define W_B    9
#define W_DIR  4

typedef struct { float vp, vn, vcm, vp_pp, vn_pp, vd, vd_rms, vd_pp, b, b_rms, lsb; uint8_t clip, sat; } stage_t;
typedef struct { stage_t f1, f2; uint8_t b_ok, has_off; } mon_t;

static void stage_se(stage_t *s, int64_t sp, int64_t sn, int32_t pmin, int32_t pmax,
                     int32_t nmin, int32_t nmax)
{
    float kse = VREF_V / 16384.0f;
    s->vp    = (float)sp / (float)MON_SE_N * kse;
    s->vn    = (float)sn / (float)MON_SE_N * kse;
    s->vcm   = 0.5f * (s->vp + s->vn);
    s->vp_pp = (float)(pmax - pmin) * kse;
    s->vn_pp = (float)(nmax - nmin) * kse;
    s->clip  = (pmax >= 16383 - MON_RAIL_CNT || nmax >= 16383 - MON_RAIL_CNT ||
                pmin <= MON_RAIL_CNT         || nmin <= MON_RAIL_CNT);
}

static void stage_diff(stage_t *s, const acc_t *a, float sign, float gain, float off, uint8_t b_ok)
{
    float   kd = VREF_V / 8192.0f, dpk;
    int64_t var_num = (int64_t)MON_DIF_N * a->sumsq - a->sum * a->sum;
    s->vd     = sign * (float)a->sum / (float)MON_DIF_N * kd;
    s->vd_rms = (var_num > 0) ? (float)(sqrt((double)var_num) / (double)MON_DIF_N) * kd : 0.0f;
    s->vd_pp  = (float)(a->mx - a->mn) * kd;
    dpk       = (float)((a->mx > -a->mn) ? a->mx : -a->mn) * kd;
    s->sat    = (dpk >= FDA_SAT_FRAC * VREF_V);
    if (b_ok) {
        float gden = gain * den_si();
        s->b     = (s->vd - off) / gden * 1000.0f;
        s->b_rms = s->vd_rms / fabsf(gden) * 1000.0f;
        s->lsb   = kd / fabsf(gden) * 1000.0f;
    } else {
        s->b = s->b_rms = s->lsb = 0.0f;
    }
}

static void monitor_sample(mon_t *r)
{
    int64_t  sp1 = 0, sn1 = 0, sp2 = 0, sn2 = 0;
    int32_t  p1, n1, p2, n2, d1, d2;
    int32_t  p1mn = 16383, p1mx = 0, n1mn = 16383, n1mx = 0;
    int32_t  p2mn = 16383, p2mx = 0, n2mn = 16383, n2mx = 0;
    uint32_t k;
    acc_t    a1, a2;
    float    o1, o2;

    adc_mode_se();
    for (k = 0; k < MON_SE_N; k++) {
        adc_read_se(&p1, &n1, &p2, &n2);
        sp1 += p1; sn1 += n1; sp2 += p2; sn2 += n2;
        if (p1 < p1mn) p1mn = p1;
        if (p1 > p1mx) p1mx = p1;
        if (n1 < n1mn) n1mn = n1;
        if (n1 > n1mx) n1mx = n1;
        if (p2 < p2mn) p2mn = p2;
        if (p2 > p2mx) p2mx = p2;
        if (n2 < n2mn) n2mn = n2;
        if (n2 > n2mx) n2mx = n2;
    }
    adc_mode_diff();
    acc_reset(&a1); acc_reset(&a2);
    for (k = 0; k < MON_DIF_N; k++) {
        adc_read_diff(&d1, &d2);
        acc_add(&a1, d1); acc_add(&a2, d2);
    }

    r->has_off = get_offsets(cur_code, cur_r1, cur_r2, &o1, &o2);
    r->b_ok    = params_valid();
    stage_se(&r->f1, sp1, sn1, p1mn, p1mx, n1mn, n1mx);
    stage_se(&r->f2, sp2, sn2, p2mn, p2mx, n2mn, n2mx);
    stage_diff(&r->f1, &a1, DIR_SIGN1, chain1_now(), o1, r->b_ok);
    stage_diff(&r->f2, &a2, DIR_SIGN2, chain2_now(), o2, r->b_ok);
}

static const char *mon_dir(const mon_t *r)
{
    const stage_t *s = (!r->f2.sat && (r->has_off & 2u)) ? &r->f2 : &r->f1;
    if (!r->b_ok) return "?";
    if (fabsf(s->b) < 2.0f * s->lsb) return "0";
    return (s->b > 0.0f) ? "+" : "-";
}

static void mon_flags(const mon_t *r)
{
    uint8_t any = 0;
    if (r->f1.clip) { uart_puts("CLIP1 "); any = 1; }
    if (r->f2.clip) { uart_puts("CLIP2 "); any = 1; }
    if (r->f1.sat)  { uart_puts("SAT1 ");  any = 1; }
    if (r->f2.sat)  { uart_puts("SAT2 ");  any = 1; }
    if (!(r->has_off & 1u)) { uart_puts("NOZ1 "); any = 1; }
    if (!(r->has_off & 2u)) { uart_puts("NOZ2 "); any = 1; }
    if (r->b_ok && fabsf(r->f2.b) > B_SPEC_MAX_MT && fabsf(r->f1.b) > B_SPEC_MAX_MT) { uart_puts(">10mT "); any = 1; }
    if (!any) uart_puts("ok");
}

static void mon_info(uint8_t style, uint32_t period_ms)
{
    uart_puts("\r\nPin monitor  : INA "); uart_putf(cur_ina_gain, 3);
    uart_puts(", FDA1 "); uart_putf(fda1_gain[cur_r1], 3); uart_puts(" (s"); uart_putu(cur_r1);
    uart_puts("), FDA2 "); uart_putf(fda2_gain[cur_r2], 3); uart_puts(" (s"); uart_putu(cur_r2);
    uart_puts("), chain FDA1 "); uart_putf(chain1_now(), 2);
    uart_puts(", FDA2 "); uart_putf(chain2_now(), 2);
    uart_puts(" V/V, mode "); uart_putc(mode);
    if (style != MON_ONCE) {
        uart_puts(", period "); uart_putu(period_ms); uart_puts(" ms -> any key stops");
    }
    uart_puts("\r\n");
    if (style == MON_TABLE) {
        uart_puts("Flags        : CLIPn = FDAn pin within 1% of a rail, SATn = |Vdiff n| > 90% FS,\r\n");
        uart_puts("               NOZn = no zero-field offset for FDAn (run z / za), Dir from FDA2 (FDA1 if FDA2 unusable)\r\n");
    }
}

static void mon_table_rule(void)
{
    put_rep('-', W_T);          uart_puts("-+");
    put_rep('-', 2 * W_V);      uart_puts("-+");
    put_rep('-', 2 * W_V);      uart_puts("-+");
    put_rep('-', 2 * W_VD);     uart_puts("-+");
    put_rep('-', 3 * W_B);      uart_puts("-+");
    put_rep('-', W_DIR + 16);   uart_puts("\r\n");
}

static void mon_table_header(void)
{
    put_sw("time", W_T);     uart_puts(" |");
    put_sw("FDA1+", W_V);    put_sw("FDA1-", W_V);   uart_puts(" |");
    put_sw("FDA2+", W_V);    put_sw("FDA2-", W_V);   uart_puts(" |");
    put_sw("Vd1 DC", W_VD);  put_sw("Vd2 DC", W_VD); uart_puts(" |");
    put_sw("B1 DC", W_B);    put_sw("B2 DC", W_B);   put_sw("B2-B1", W_B); uart_puts(" |");
    put_sw("Dir", W_DIR);    uart_puts("  Flags\r\n");

    put_sw("[s]", W_T);      uart_puts(" |");
    put_sw("[mV]", W_V);     put_sw("[mV]", W_V);    uart_puts(" |");
    put_sw("[mV]", W_V);     put_sw("[mV]", W_V);    uart_puts(" |");
    put_sw("[mV]", W_VD);    put_sw("[mV]", W_VD);   uart_puts(" |");
    put_sw("[mT]", W_B);     put_sw("[mT]", W_B);    put_sw("[mT]", W_B); uart_puts(" |\r\n");
    mon_table_rule();
}

static void mon_table_row(uint32_t t_ms, const mon_t *r)
{
    put_fw((float)t_ms / 1000.0f, 2, W_T);     uart_puts(" |");
    put_fw(r->f1.vp * 1000.0f, 1, W_V);
    put_fw(r->f1.vn * 1000.0f, 1, W_V);        uart_puts(" |");
    put_fw(r->f2.vp * 1000.0f, 1, W_V);
    put_fw(r->f2.vn * 1000.0f, 1, W_V);        uart_puts(" |");
    put_fw(r->f1.vd * 1000.0f, 2, W_VD);
    put_fw(r->f2.vd * 1000.0f, 2, W_VD);       uart_puts(" |");
    if (r->b_ok) {
        put_fw(r->f1.b, 4, W_B);
        put_fw(r->f2.b, 4, W_B);
        put_fw(r->f2.b - r->f1.b, 4, W_B);
    } else {
        put_sw("NaN", W_B); put_sw("NaN", W_B); put_sw("NaN", W_B);
    }
    uart_puts(" |");
    put_sw(mon_dir(r), W_DIR);
    uart_puts("  ");
    mon_flags(r);
    uart_puts("\r\n");
}

static void mon_stage_block(const char *name, const stage_t *s, uint8_t b_ok)
{
    uart_puts(name); uart_puts(" VOUT+  : "); put_fw(s->vp * 1000.0f, 2, 9);
    uart_puts(" mV    pk-pk "); put_fw(s->vp_pp * 1000.0f, 2, 8); uart_puts(" mV\r\n");
    uart_puts(name); uart_puts(" VOUT-  : "); put_fw(s->vn * 1000.0f, 2, 9);
    uart_puts(" mV    pk-pk "); put_fw(s->vn_pp * 1000.0f, 2, 8); uart_puts(" mV\r\n");
    uart_puts(name); uart_puts(" Vcm    : "); put_fw(s->vcm * 1000.0f, 2, 9); uart_puts(" mV\r\n");
    uart_puts(name); uart_puts(" Vd DC  : "); put_fw(s->vd * 1000.0f, 2, 9);
    uart_puts(" mV    AC "); uart_putf(s->vd_rms * 1000.0f, 3); uart_puts(" mV rms, pk-pk ");
    uart_putf(s->vd_pp * 1000.0f, 2); uart_puts(" mV\r\n");
    if (b_ok) {
        uart_puts(name); uart_puts(" B DC   : "); put_fw(s->b, 4, 9);
        uart_puts(" mT    AC "); uart_putf(s->b_rms, 4); uart_puts(" mT rms, res ");
        uart_putf(s->lsb, 5); uart_puts(" mT/LSB\r\n");
    } else {
        uart_puts(name); uart_puts(" B      : NaN (set k and i first)\r\n");
    }
}

static void mon_block(const mon_t *r)
{
    uart_puts("---- Pin monitor: FDA1 (P4.5/P4.4) and FDA2 (P4.7/P4.6) ----\r\n");
    mon_stage_block("FDA1", &r->f1, r->b_ok);
    mon_stage_block("FDA2", &r->f2, r->b_ok);
    if (r->b_ok) {
        uart_puts("B2 - B1      : "); put_fw(r->f2.b - r->f1.b, 4, 9);
        uart_puts(" mT    direction "); uart_puts(mon_dir(r)); uart_puts("\r\n");
    }
    uart_puts("Flags        : "); mon_flags(r); uart_puts("\r\n");
}

static void mon_csv_header(void)
{
    uart_puts("t_ms,V1p_mV,V1n_mV,V2p_mV,V2n_mV,Vd1_DC_mV,Vd1_rms_mV,Vd1_pp_mV,"
              "Vd2_DC_mV,Vd2_rms_mV,Vd2_pp_mV,B1_DC_mT,B2_DC_mT,B1_rms_mT,B2_rms_mT\r\n");
}

static void mon_csv_row(uint32_t t_ms, const mon_t *r)
{
    uart_putu(t_ms);                        uart_putc(',');
    uart_putf(r->f1.vp * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f1.vn * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f2.vp * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f2.vn * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f1.vd * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f1.vd_rms * 1000.0f, 3);   uart_putc(',');
    uart_putf(r->f1.vd_pp * 1000.0f, 2);    uart_putc(',');
    uart_putf(r->f2.vd * 1000.0f, 2);       uart_putc(',');
    uart_putf(r->f2.vd_rms * 1000.0f, 3);   uart_putc(',');
    uart_putf(r->f2.vd_pp * 1000.0f, 2);    uart_putc(',');
    if (r->b_ok) {
        uart_putf(r->f1.b, 4);      uart_putc(',');
        uart_putf(r->f2.b, 4);      uart_putc(',');
        uart_putf(r->f1.b_rms, 4);  uart_putc(',');
        uart_putf(r->f2.b_rms, 4);
    } else {
        uart_puts("NaN,NaN,NaN,NaN");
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
    uart_puts("  gf <1|2|4|6>   : FDA1 gain\r\n");
    uart_puts("  gf2 <1|2|4|6>  : FDA2 gain\r\n");
    uart_puts("  gfc <n> <G>    : store measured gain of FDA1 setting n, e.g. gfc 6 5.2\r\n");
    uart_puts("  gfc2 <n> <G>   : store measured gain of FDA2 setting n\r\n");
    uart_puts("  kab <ohms>     : measured AD8403 end-to-end resistance\r\n");
    uart_puts("  z              : zero-field offsets (FDA1 + FDA2) at present gain\r\n");
    uart_puts("  za             : zero-field offsets at all 64 auto-range gains (~10 s)\r\n");
    uart_puts("  m              : measure at present gain (B from FDA1 and FDA2)\r\n");
    uart_puts("  a              : auto-range measurement (INA x FDA1 x FDA2)\r\n");
    uart_puts("  ac             : continuous auto-range (any key stops)\r\n");
    uart_puts("  v              : read FDA1 and FDA2 output pins once\r\n");
    uart_puts("  vc [ms]        : continuous monitor table FDA1 + FDA2, 20..5000 ms (default 200)\r\n");
    uart_puts("  vcsv [ms]      : continuous monitor, raw CSV for logging\r\n");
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
    uart_puts(" ohm), FDA1 gain = "); uart_putf(fda1_gain[cur_r1], 3);
    uart_puts(" (s"); uart_putu(cur_r1); uart_puts("), FDA2 gain = "); uart_putf(fda2_gain[cur_r2], 3);
    uart_puts(" (s"); uart_putu(cur_r2); uart_puts(")\r\nChain gain: FDA1 "); uart_putf(chain1_now(), 2);
    uart_puts(", FDA2 "); uart_putf(chain2_now(), 2); uart_puts(" V/V\r\n");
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
            apply_config(ina_gain_to_code(v), cur_r1, cur_r2);
            uart_puts("INA gain = "); uart_putf(cur_ina_gain, 3);
            uart_puts(" (RG "); uart_putf(code_to_ohms(cur_code), 0); uart_puts(" ohm)\r\n");
        } else uart_puts("Invalid: gi <2.0 .. 17.5>\r\n");
    }
    else if (eq(w, "gf") || eq(w, "gf2")) {
        uint8_t two = (w[2] == '2');
        if (parse_float(&p, &v) && (r = fda_row_for(v)) > 0) {
            if (two) apply_config(cur_code, cur_r1, (uint8_t)r);
            else     apply_config(cur_code, (uint8_t)r, cur_r2);
            uart_puts(two ? "FDA2 gain = " : "FDA1 gain = ");
            uart_putf(two ? fda2_gain[r] : fda1_gain[r], 3);
            uart_puts(" (s"); uart_putu((uint32_t)r); uart_puts(")\r\n");
        } else uart_puts(two ? "Invalid: gf2 1 | 2 | 4 | 6\r\n" : "Invalid: gf 1 | 2 | 4 | 6\r\n");
    }
    else if (eq(w, "gfc") || eq(w, "gfc2")) {
        uint8_t two = (w[3] == '2');
        if (parse_float(&p, &v) && (r = fda_row_for(v)) > 0 && parse_float(&p, &v2) && v2 > 0.0f) {
            if (two) fda2_gain[r] = v2; else fda1_gain[r] = v2;
            uart_puts(two ? "FDA2 setting " : "FDA1 setting "); uart_putu((uint32_t)FDA_NOM[r]);
            uart_puts(" calibrated to "); uart_putf(v2, 3); uart_puts(" V/V\r\n");
        } else uart_puts("Invalid: gfc/gfc2 <1|2|4|6> <measured gain>\r\n");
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

    apply_config(ina_code[0], FDA_ORDER[0], FDA_ORDER[0]);   /* safe start: lowest gain */

    uart_puts("\r\nMSP432 Dual Hall Plate Field Meter, INA -> FDA1 -> FDA2 (0.1 .. 10 mT)\r\n");
    uart_puts("Setup: k <S>, i <mA>, place plates in zero field, za, then a / ac / vc\r\n");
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
