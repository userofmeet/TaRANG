"""
Hall AFE automatic-gain-control (AGC) sweep for LTspice - DC field, TWO-FDA chain, ALL 16 CURRENTS
==================================================================================================
Chain:
  2x HW322B (phases A/B) -> 2x AD8226 (Rg = AD8403-50k rheostat, G_ina <= 15)
  -> FDA1 (Rf = 12.4k, Rg selects gain 1/2/4/6)
  -> FDA2 (Rf = 12.4k, Rg selects gain 1/2/4/6) -> differential output Vd = Vo_fda2+ - Vo_fda2-
  Schematic names: FDA1 Rg = R1C/R2C, Rf = R1D/R2D;  FDA2 Rg = R1/R2, Rf = R3/R4.

Magnetic field = DC OFFSET of the Vmag1 sine source (amplitude 0, freq 0):
  Vmag1 = SINE(B_SIGN*B 0 0)        (B in tesla, 1 V <-> 1 T; B_SIGN = -1 = your polarity)

Sweep:
  * Bias current: ISET = 227 uV/K * T / Rset, Rset = parallel of switched 200/100/49.9/24.9 ohm
                  -> all 16 switch codes (SW0000 = 0 A, simulated once per B as zero-bias reference
                     unless SKIP_ZERO_CURRENT = True)
  * Field: 0.10 ... 10.00 mT in 0.01 mT steps (991 points)

DC model:
  Vh      = S*I*B
  Vd      = 2*G_ina*G_fda1*G_fda2*Vh       (INA1/INA2 opposite polarity -> factor 2)
AGC: pick (AD8403 code, FDA1 gain, FDA2 gain) so |Vd| is as large as possible but <= 1.2 V,
     with FDA1 |Vout1| <= FDA1_SWING_MAX and INA swing <= INA_SWING_MAX.
     Simulate -> measure -> re-pick and re-run if over / under (< 80 %) / clipping.
Back-calculation: B_est = |Vd| / (2*G_total*S*I)

Outputs (OUT_DIR):
  agc_dc_results.csv                 final chosen run for every (current, B) in the REPORT column
                                     format (plate / INA / FDA1 / FDA2 expected vs simulated, blank
                                     MEASURED columns + Excel formulas for measured gains and B)
  per_current/SWxxxx_I_x.xxxxmA.csv  same format, one file per current
  agc_dc_summary_raw.csv             final runs, all internal quantities (machine-readable)
  agc_dc_iterations.csv              every simulation including AGC retries
  agc_dc_plots.png

Requires: pip install spicelib numpy matplotlib
"""

import csv
import os
import threading
import time
from dataclasses import dataclass

import numpy as np

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except Exception as _e:
    plt = None
    print(f"[warn] matplotlib unavailable ({_e}); plots skipped, CSVs still written")
from spicelib import RawRead, SimRunner, SpiceEditor
from spicelib.simulators.ltspice_simulator import LTspice

# =============================================================================
# USER CONFIG
# =============================================================================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ASC_NAME = "magnisense_v1_agc_simulation.asc"        # .asc in the same folder as this script
ASC_FILE = os.path.join(SCRIPT_DIR, ASC_NAME)
NETLIST_FILE = None          # set to a .net path to skip netlist generation
LTSPICE_EXE = None           # e.g. r"C:\Program Files\ADI\LTspice\LTspice.exe" if auto-detect fails
OUT_DIR = os.path.join(SCRIPT_DIR, "agc_runs_dc_2fda_allcurrents_0p1_to_10p0_0p01steps")  # output folder (created if missing)
PARALLEL_SIMS = 4
VERBOSE = False              # True: print every non-OK run (thousands of lines)

# --- analysis: short transient, all sources DC --------------------------------
TRAN_CMD = ".tran 0 50u 0 0.5u"
AVG_FRAC = 0.25              # average the last 25 % of the run

# --- bias current: ISET = 227 uV/K * T / Rset ---------------------------------
K_ISET = 227e-6              # V/K
TEMP_C = 27.0                # -> V_SET = 68.135 mV
V_SET = K_ISET * (TEMP_C + 273.15)
R_OUT = [200.0, 100.0, 49.9, 24.9]         # ohm, bit order SW1 SW2 SW3 SW4
SW_CODES = [f"{(i >> 3) & 1}{(i >> 2) & 1}{(i >> 1) & 1}{i & 1}" for i in range(16)]  # 0000..1111
SKIP_ZERO_CURRENT = False    # True: do not simulate SW0000 (I = 0)


def sw_current(sw):
    return V_SET * sum(1.0 / r for bit, r in zip(sw, R_OUT) if bit == "1")


# --- Hall plate / field (DC offset of Vmag1) ----------------------------------
S_HALL = 2000.0              # V/(A*T)
B_MIN_mT, B_MAX_mT, B_STEP_mT = 0.00, 10.00, 0.01
B_SIGN = -1.0                # Vmag1 offset = B_SIGN*B (your convention: negative = +field)

# --- output limit -------------------------------------------------------------
TARGET_V = 1.2               # V, max |Vd| = |Vo_fda2+ - Vo_fda2-|
MARGIN = 1.0
LOW_FRAC = 0.80              # re-run if |Vd| < 80 % of limit (and gain can rise)
MAX_ITER = 8
TIE_TOL = 0.03

# --- AD8403 (50k) as rheostat W-B for AD8226 Rg ------------------------------
R_AB = 50e3
R_W = 50.0
N_CODES = 256
G_INA_MAX = 15.0
INA_SWING_MAX = 1.30

# --- FDA1 and FDA2 (gain set 1/2/4/6) -----------------------------------------
RF_FDA1 = 12.4e3
FDA1_RG = {1: 12.4e3, 2: 6.19e3, 4: 3.09e3, 6: 2.05e3}
RF_FDA2 = 12.4e3
FDA2_RG = {1: 12.4e3, 2: 6.19e3, 4: 3.09e3, 6: 2.05e3}
FDA1_SWING_MAX = 2.40

K_INIT = 2.0
K_BACK = 2.0

# --- component / node names in the schematic ----------------------------------
SRC_VMAG = "Vmag1"
SRC_IBIAS = ["Ibias1", "Ibias2"]
RG_INA = ["R1G", "R2G"]
RG_FDA1 = ["R1C", "R2C"]
RG_FDA2 = ["R1", "R2"]
NODES = {
    "a_l": "a_l", "a_r": "a_r", "b_t": "b_t", "b_b": "b_b",
    "ina1": "vo_ina1", "ina2": "vo_ina2",
    "fda1p": "vo_fda1+", "fda1n": "vo_fda1-",
    "fdap": "vo_fda2+", "fdan": "vo_fda2-",
    "vocm": "vocm", "vsupp": "vsupp",
}

# --- report CSV options ---------------------------------------------------------
FDA_SW_CODE = {1: "00", 2: "01", 4: "10", 6: "11"}   # FDA gain -> switch code (edit to your board)
FDA2_INVERTS = True          # FDA2 inputs cross-wired (Vo_fda1+ -> VIN-): Vd = -G_fda2*(FDA1+ - FDA1-)
EXCEL_FORMULAS = True        # measured-gain / B columns as Excel formulas (fill MEASURED cols on bench)
EXCEL_TEXT_CODES = True      # write switch / binary codes as ="0010" so Excel keeps leading zeros

RAIL_MARGIN = 0.10
KEEP_RAW = False             # delete .raw after reading
KEEP_NET_LOG = False         # delete per-run .net/.log after reading (kept on errors)
SMOKE_TEST = False           # True: one case per current at 5 mT only

# =============================================================================
# GAIN TABLES
# =============================================================================
CODES = np.arange(N_CODES)
R_WB = CODES / N_CODES * R_AB + R_W
G_INA = 1.0 + 49.4e3 / R_WB
FDA1_LIST = [(g, RF_FDA1 / rg) for g, rg in FDA1_RG.items()]
FDA2_LIST = [(g, RF_FDA2 / rg) for g, rg in FDA2_RG.items()]


def choose_gains(vh, k, x_in, g_ina_cap, g_s1_cap, g_tot_cap):
    """Largest |Vd| <= TARGET*MARGIN within INA / FDA1 swing limits.
    Near-ties -> lowest INA gain, then highest FDA1 gain."""
    lim = TARGET_V * MARGIN
    cand = []
    ina_ok = (G_INA <= min(G_INA_MAX, g_ina_cap)) & (G_INA * x_in <= INA_SWING_MAX)
    for n1, g1 in FDA1_LIST:
        for n2, g2 in FDA2_LIST:
            v1 = k * vh * G_INA * g1
            v = v1 * g2
            ok = (ina_ok & (G_INA * g1 <= g_s1_cap) & (G_INA * g1 * g2 <= g_tot_cap)
                  & (v <= lim) & (v1 <= FDA1_SWING_MAX))
            for j in np.where(ok)[0]:
                cand.append((v[j], G_INA[j], g1, int(CODES[j]), n1, n2))
    if not cand:
        return (N_CODES - 1, min(FDA1_RG), min(FDA2_RG))
    best = max(c[0] for c in cand)
    near = [c for c in cand if c[0] >= best * (1 - TIE_TOL)]
    _, _, _, code, n1, n2 = min(near, key=lambda c: (c[1], -c[2], -c[0]))
    return (code, n1, n2)


# =============================================================================
# CASE STATE
# =============================================================================
@dataclass
class Case:
    idx: int
    sw: str
    b_T: float
    k: float = K_INIT
    x_in: float = 0.0
    g_ina_cap: float = G_INA_MAX
    g_s1_cap: float = 1e9
    g_tot_cap: float = 1e9
    code: int = 0
    fda1: int = 1
    fda2: int = 1
    it: int = 0
    done: bool = False
    status: str = ""

    @property
    def i_bias(self):
        return sw_current(self.sw)

    @property
    def vh_pred(self):
        b = abs(self.b_T) if self.b_T != 0 else B_STEP_mT * 1e-3
        return S_HALL * self.i_bias * b

    @property
    def g_ina(self):
        return float(G_INA[self.code])

    @property
    def g_fda1(self):
        return RF_FDA1 / FDA1_RG[self.fda1]

    @property
    def g_fda2(self):
        return RF_FDA2 / FDA2_RG[self.fda2]

    @property
    def g_tot(self):
        return self.g_ina * self.g_fda1 * self.g_fda2

    @property
    def name(self):
        return f"d{self.idx:05d}_it{self.it}"

    def pick(self):
        self.code, self.fda1, self.fda2 = choose_gains(self.vh_pred, self.k, self.x_in,
                                                       self.g_ina_cap, self.g_s1_cap, self.g_tot_cap)


# =============================================================================
# RAW / LOG HELPERS
# =============================================================================
def read_traces(raw_path):
    raw = RawRead(raw_path, verbose=False)
    plots = list(getattr(raw, "plots", [])) or [raw]

    def _has_axis(p):
        h = getattr(p, "has_axis", False)
        return h() if callable(h) else bool(h)
    tran = [p for p in plots if _has_axis(p) and "tran" in p.get_plot_name().lower()]
    tran = tran or [p for p in plots if _has_axis(p)]
    if not tran:
        raise RuntimeError("no transient data in RAW; plots found: "
                           + ", ".join(p.get_plot_name() for p in plots)
                           + "  -> check that .tran is an active directive")
    raw = tran[0]
    names = {n.lower(): n for n in raw.get_trace_names()}
    t = np.abs(np.asarray(raw.get_trace(0).get_wave(0), float))
    t, ui = np.unique(t, return_index=True)
    out = {"t": t}
    for key, node in NODES.items():
        n = names.get(f"v({node.lower()})")
        out[key] = None if n is None else np.asarray(raw.get_trace(n).get_wave(0), float)[ui]
    return out


def measure(raw_path):
    """DC value of every node = mean of the last AVG_FRAC of the transient."""
    tr = read_traces(raw_path)
    t = tr["t"]
    sel = t >= t[-1] * (1 - AVG_FRAC)
    v = {k: float(np.mean(y[sel])) for k, y in tr.items() if k != "t" and y is not None}
    m = {}
    for k in ("a_l", "a_r", "b_b", "b_t"):
        if k in v:
            m[f"{k}_dc"] = v[k]
    if "a_l" in v and "a_r" in v:
        m["vhA_dc"] = v["a_l"] - v["a_r"]
    if "b_b" in v and "b_t" in v:
        m["vhB_dc"] = v["b_b"] - v["b_t"]
    vs = v.get("vsupp", 3.3)
    vref = v.get("vocm", vs / 2)
    m["vsupp_dc"], m["vocm_dc"] = vs, vref
    for k in ("ina1", "ina2", "fda1p", "fda1n", "fdap", "fdan"):
        if k in v:
            m[f"{k}_dc"] = v[k]
    if "fdap" not in v or "fdan" not in v:
        raise RuntimeError("FDA2 output nodes not found in raw file (check NODES fdap/fdan)")
    if "fda1p" in v and "fda1n" in v:
        m["vout1_dc"] = v["fda1p"] - v["fda1n"]
        m["vout1_abs"] = abs(m["vout1_dc"])
    m["vout_dc"] = v["fdap"] - v["fdan"]          # Vd
    m["vout_abs"] = abs(m["vout_dc"])
    if "ina1" in v and "ina2" in v:
        m["ina_diff_dc"] = v["ina1"] - v["ina2"]
        m["ina_exc_max"] = max(abs(v["ina1"] - vref), abs(v["ina2"] - vref))
    else:
        m["ina_exc_max"] = float("nan")
    near = lambda x: x < RAIL_MARGIN or x > vs - RAIL_MARGIN
    m["ina_sat"] = any(near(v[k]) for k in ("ina1", "ina2") if k in v)
    m["fda1_sat"] = any(near(v[k]) for k in ("fda1p", "fda1n") if k in v)
    m["fda2_sat"] = any(near(v[k]) for k in ("fdap", "fdan") if k in v)
    m["fda_sat"] = m["fda1_sat"] or m["fda2_sat"]
    return m


def read_log(path):
    if not os.path.exists(path):
        return ""
    b = open(path, "rb").read()
    enc = "utf-16-le" if b[1:2] == b"\x00" else "latin-1"
    return b.decode(enc, errors="ignore").replace("\x00", "")


def log_errors(path):
    keys = ("error", "can't", "cannot", "not found", "unknown", "fatal",
            "singular", "abort", "failed", "timestep too small", "missing")
    return [l.strip() for l in read_log(path).splitlines() if any(k in l.lower() for k in keys)]


def absolutize_includes(net_path, base_dir):
    """Make relative .lib/.inc paths absolute (runs happen in OUT_DIR)."""
    lines = open(net_path, "r", errors="ignore").read().splitlines()
    out = []
    for ln in lines:
        t = ln.strip()
        if t.lower().startswith((".lib", ".inc", ".include")):
            parts = t.split(None, 1)
            if len(parts) == 2:
                f = parts[1].strip().strip('"')
                if not os.path.isabs(f):
                    cand = os.path.join(base_dir, f)
                    if os.path.exists(cand):
                        ln = f'{parts[0]} "{os.path.abspath(cand)}"'
        out.append(ln)
    new_path = os.path.splitext(net_path)[0] + "_abs.net"
    with open(new_path, "w") as fh:
        fh.write("\n".join(out) + "\n")
    return new_path


def cleanup(name):
    exts = ([] if KEEP_RAW else [".raw", ".op.raw"]) + ([] if KEEP_NET_LOG else [".net", ".log"])
    for ext in exts:
        p = os.path.join(OUT_DIR, name + ext)
        if os.path.exists(p):
            try:
                os.remove(p)
            except OSError:
                pass


_PROG = {"n": 0, "tot": 0, "t0": 0.0}
_LOCK = threading.Lock()


def progress_cb(raw_file, log_file):
    with _LOCK:
        _PROG["n"] += 1
        n, tot = _PROG["n"], _PROG["tot"]
        el = time.time() - _PROG["t0"]
        eta = el / n * (tot - n)
        if n == 1 or n % 100 == 0 or n == tot:
            print(f"  sim {n:6d}/{tot}  elapsed {el/60:6.1f} min  ETA {eta/60:6.1f} min", flush=True)


# =============================================================================
# AGC DECISION
# =============================================================================
def update(c: Case, m: dict):
    v = m["vout_abs"]
    if c.i_bias == 0:
        c.done, c.status = True, "I=0 (SW0000, no bias)"
        return
    if c.b_T == 0:
        c.done, c.status = True, "B=0 (zero-field offset)"
        return
    sat_i, sat_f1, sat_f2 = m["ina_sat"], m["fda1_sat"], m["fda2_sat"]
    sat_f = sat_f1 or sat_f2
    if not (sat_i or sat_f) and LOW_FRAC * TARGET_V <= v <= TARGET_V:
        c.done, c.status = True, "OK"
        return
    old = (c.code, c.fda1, c.fda2)
    if sat_i:
        c.g_ina_cap = min(c.g_ina_cap, 0.5 * c.g_ina)
    else:
        c.x_in = max(c.vh_pred, m["ina_exc_max"] / c.g_ina)
    if sat_f1:
        c.g_s1_cap = min(c.g_s1_cap, 0.7 * c.g_ina * c.g_fda1)
    if sat_f2:
        c.g_tot_cap = min(c.g_tot_cap, 0.7 * c.g_tot)
    if not (sat_i or sat_f):
        lin = c.vh_pred * c.g_tot
        c.k = float(np.clip(v / lin, 0.05, 20.0)) if lin > 0 else c.k
    c.pick()
    if (c.code, c.fda1, c.fda2) == old:
        c.done = True
        c.status = ("LIMIT: max gain reached" if (v < LOW_FRAC * TARGET_V and not (sat_i or sat_f))
                    else "LIMIT: clipping/over target at min gain")
        return
    if c.it + 1 >= MAX_ITER:
        c.code, c.fda1, c.fda2 = old
        c.done, c.status = True, "MAX_ITER reached"
        return
    c.it += 1


# =============================================================================
# OUTPUT HELPERS
# =============================================================================
def write_csv(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


# ---- report CSV (user column format) ----------------------------------------
REPORT_COLS = [
    ("B", "B (mT)"),
    ("vmag", "Vmag (V)\n(1 V = 1 T)"),
    ("I", "I_bias (mA)"),
    ("sw", "I_bias switch code\n(SW1 SW2 SW3 SW4)"),
    ("vsib", "V = S*I*B\n(mV)"),
    ("a_l", "Plate A LEFT (a_l)\nDC (V)"),
    ("a_r", "Plate A RIGHT (a_r)\nDC (V)"),
    ("vhA", "Plate A LEFT-RIGHT\n(mV)"),
    ("b_b", "Plate B BOTTOM (b_b)\nDC (V)"),
    ("b_t", "Plate B TOP (b_t)\nDC (V)"),
    ("vhB", "Plate B BOTTOM-TOP\n(mV)"),
    ("g_ina", "INA1 & INA2 gain\n1+49.4k/Rg"),
    ("code", "AD8403 code\n(decimal 0-255)"),
    ("code_bin", "AD8403 code\n(binary)"),
    ("ina1", "Simulated INA1 out\nDC (V)"),
    ("ina2", "Simulated INA2 out\nDC (V)"),
    ("g_ina_sim", "Simulated INA gain\n=(INA1-INA2)/(VhA-VhB)"),
    ("g_f1", "FDA1 gain\n(R1D/R1C)"),
    ("sw_f1", "FDA1 switch code"),
    ("e_f1p", "Expected FDA1+\nDC (V)"),
    ("e_f1n", "Expected FDA1-\nDC (V)"),
    ("f1p", "Simulated FDA1+\nDC (V)"),
    ("f1n", "Simulated FDA1-\nDC (V)"),
    ("f1d", "Simulated FDA1+ - FDA1-\n(V)"),
    ("g_f2", "FDA2 gain\n(R3/R1)"),
    ("sw_f2", "FDA2 switch code"),
    ("g_tot", "Total gain\nG_ina x G_fda1 x G_fda2"),
    ("e_f2p", "Expected FDA2+ (Vout+)\nDC (V)"),
    ("e_f2n", "Expected FDA2- (Vout-)\nDC (V)"),
    ("e_vd", "Expected |Vout+ - Vout-|\n(V)"),
    ("f2p", "Simulated FDA2+ (Vout+)\nDC (V)"),
    ("f2n", "Simulated FDA2- (Vout-)\nDC (V)"),
    ("vd", "Simulated Vout+ - Vout-\n(V)"),
    ("vocm", "Simulated Vocm\n(V)"),
    ("sat", "Saturation status"),
    ("m_ina1", "MEASURED INA1 out\nDC (V)"),
    ("m_ina2", "MEASURED INA2 out\nDC (V)"),
    ("m_f1p", "MEASURED FDA1+\nDC (V)"),
    ("m_f1n", "MEASURED FDA1-\nDC (V)"),
    ("m_f2p", "MEASURED FDA2+ (Vout+)\nDC (V)"),
    ("m_f2n", "MEASURED FDA2- (Vout-)\nDC (V)"),
    ("mg_ina", "Measured INA gain\n=(INA1-INA2)/(VhA-VhB)"),
    ("mg_f1", "Measured FDA1 gain\n=|FDA1+-FDA1-|/|INA1-INA2|"),
    ("mg_f2", "Measured FDA2 gain\n=|Vout+-Vout-|/|FDA1+-FDA1-|"),
    ("m_B", "B from measurement (mT)\n=|Vout+-Vout-|/(2*Gtot*S*I)"),
    ("m_Berr", "B error (%)"),
    ("agc", "AGC status"),
]


def _col_letter(i):
    s = ""
    i += 1
    while i:
        i, rem = divmod(i - 1, 26)
        s = chr(65 + rem) + s
    return s


COL = {k: _col_letter(i) for i, (k, _) in enumerate(REPORT_COLS)}


def _txt(s):
    return f'="{s}"' if EXCEL_TEXT_CODES else s


def _sat_text(r):
    vs = r.get("vsupp_dc")
    if vs is None:
        return ""
    names = [("ina1_dc", "INA1"), ("ina2_dc", "INA2"), ("fda1p_dc", "FDA1+"), ("fda1n_dc", "FDA1-"),
             ("fdap_dc", "FDA2+"), ("fdan_dc", "FDA2-")]
    hit = [n for k, n in names if k in r and (r[k] < RAIL_MARGIN or r[k] > vs - RAIL_MARGIN)]
    return "none" if not hit else "SAT: " + ", ".join(hit)


def report_row(r, xl_row):
    g = lambda k: r.get(k, "")
    vhA, vhB = r.get("vhA_dc"), r.get("vhB_dc")
    vocm = r.get("vocm_dc")
    d = {k: "" for k, _ in REPORT_COLS}
    d.update(B=r["B_mT"], vmag=r["Vmag_offset_V"], I=r["I_mA"], sw=_txt(r["SW"]),
             vsib=r["V_SIB_mV"], g_ina=r["G_ina"], code=r["code"], code_bin=_txt(f"{r['code']:08b}"),
             g_f1=r["G_fda1"], sw_f1=_txt(FDA_SW_CODE.get(r["G_fda1_nom"], str(r["G_fda1_nom"]))),
             g_f2=r["G_fda2"], sw_f2=_txt(FDA_SW_CODE.get(r["G_fda2_nom"], str(r["G_fda2_nom"]))),
             g_tot=r["G_ina"] * r["G_fda1"] * r["G_fda2"], agc=r.get("status", ""),
             a_l=g("a_l_dc"), a_r=g("a_r_dc"), b_b=g("b_b_dc"), b_t=g("b_t_dc"),
             ina1=g("ina1_dc"), ina2=g("ina2_dc"), f1p=g("fda1p_dc"), f1n=g("fda1n_dc"),
             f1d=g("vout1_dc"), f2p=g("fdap_dc"), f2n=g("fdan_dc"), vd=g("vout_dc"), vocm=g("vocm_dc"),
             sat=_sat_text(r))
    if vhA is not None and vhB is not None:
        d["vhA"], d["vhB"] = vhA * 1e3, vhB * 1e3
        dvh = vhA - vhB
        if "ina1_dc" in r and "ina2_dc" in r and dvh != 0:
            d["g_ina_sim"] = (r["ina1_dc"] - r["ina2_dc"]) / dvh
        if vocm is not None:
            e1 = r["G_ina"] * r["G_fda1"] * dvh                 # expected FDA1+ - FDA1-
            e2 = (-1 if FDA2_INVERTS else 1) * r["G_fda2"] * e1  # expected Vout+ - Vout-
            d.update(e_f1p=vocm + e1 / 2, e_f1n=vocm - e1 / 2,
                     e_f2p=vocm + e2 / 2, e_f2n=vocm - e2 / 2, e_vd=abs(e2))
    if EXCEL_FORMULAS:
        c = {k: f"{COL[k]}{xl_row}" for k in COL}
        d["mg_ina"] = (f'=IF(COUNT({c["m_ina1"]},{c["m_ina2"]})<2,"",IFERROR(({c["m_ina1"]}-{c["m_ina2"]})'
                       f'/(({c["vhA"]}-{c["vhB"]})/1000),""))')
        d["mg_f1"] = (f'=IF(COUNT({c["m_f1p"]},{c["m_f1n"]},{c["m_ina1"]},{c["m_ina2"]})<4,"",'
                      f'IFERROR(ABS({c["m_f1p"]}-{c["m_f1n"]})/ABS({c["m_ina1"]}-{c["m_ina2"]}),""))')
        d["mg_f2"] = (f'=IF(COUNT({c["m_f2p"]},{c["m_f2n"]},{c["m_f1p"]},{c["m_f1n"]})<4,"",'
                      f'IFERROR(ABS({c["m_f2p"]}-{c["m_f2n"]})/ABS({c["m_f1p"]}-{c["m_f1n"]}),""))')
        d["m_B"] = (f'=IF(COUNT({c["m_f2p"]},{c["m_f2n"]})<2,"",IFERROR(ABS({c["m_f2p"]}-{c["m_f2n"]})'
                    f'*1000000/(2*{c["g_tot"]}*{S_HALL:g}*{c["I"]}),""))')
        d["m_Berr"] = f'=IF({c["m_B"]}="","",IFERROR(({c["m_B"]}/ABS({c["B"]})-1)*100,""))'
    return d


def write_report(path, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow([h for _, h in REPORT_COLS])
        for n, r in enumerate(rows):
            d = report_row(r, n + 2)
            w.writerow([d[k] for k, _ in REPORT_COLS])


def make_plots(final):
    if plt is None:
        return
    data = [r for r in final if "vout_abs" in r and r["I_mA"] > 0]
    if not data:
        print("No valid results to plot - see log errors above.")
        return
    sws = sorted({r["SW"] for r in data}, key=sw_current)
    cmap = plt.get_cmap("viridis")
    fig, ax = plt.subplots(2, 3, figsize=(18, 9.5), sharex=True)
    for i, sw in enumerate(sws):
        d = sorted([r for r in data if r["SW"] == sw], key=lambda r: r["B_mT"])
        col = cmap(i / max(1, len(sws) - 1))
        B = [r["B_mT"] for r in d]
        lab = f"SW{sw} {sw_current(sw)*1e3:.3f} mA"
        ax[0, 0].plot(B, [r["vout_abs"] for r in d], "-", lw=0.8, color=col, label=lab)
        ax[0, 1].semilogy(B, [r["G_total"] for r in d], "-", lw=0.8, color=col)
        ax[1, 0].plot(B, [r["code"] for r in d], "-", lw=0.8, color=col)
        ax[1, 1].step(B, [r["G_fda1_nom"] for r in d], where="mid", lw=0.8, color=col, ls="-")
        ax[1, 1].step(B, [r["G_fda2_nom"] for r in d], where="mid", lw=0.8, color=col, ls="--")
        db = [r for r in d if r.get("B_est_cal_mT", "") != "" and r["B_mT"] != 0]
        ax[0, 2].plot([r["B_mT"] for r in db], [r["B_est_cal_mT"] for r in db], "-", lw=0.8, color=col)
        ax[1, 2].plot([r["B_mT"] for r in db], [r["B_err_cal_pct"] for r in db], "-", lw=0.8, color=col)
    ax[0, 0].axhline(TARGET_V, color="k", ls="--", lw=1)
    ax[0, 0].axhline(LOW_FRAC * TARGET_V, color="grey", ls=":", lw=1)
    ax[0, 2].plot([0, B_MAX_mT], [0, B_MAX_mT], "k--", lw=1)
    ax[0, 0].set_ylabel("|Vd| = |Vo_fda2+ - Vo_fda2-| (V)")
    ax[0, 1].set_ylabel("Total gain G_ina*G_fda1*G_fda2")
    ax[1, 0].set_ylabel("AD8403 code")
    ax[1, 1].set_ylabel("FDA1 gain (solid), FDA2 gain (dashed)")
    ax[0, 2].set_ylabel("B back-calculated (mT, calibrated)")
    ax[1, 2].set_ylabel("B error (%)")
    ax[1, 2].set_ylim(-20, 20)
    for a in ax.flat:
        a.grid(alpha=0.3)
    for a in ax[1]:
        a.set_xlabel("B (mT)")
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="center right", fontsize=7)
    fig.tight_layout(rect=(0, 0, 0.87, 1))
    fig.savefig(os.path.join(OUT_DIR, "agc_dc_plots.png"), dpi=150)
    plt.close(fig)


# =============================================================================
# MAIN
# =============================================================================
def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    if not os.path.exists(ASC_FILE) and not NETLIST_FILE:
        raise FileNotFoundError(f"Schematic not found: {ASC_FILE}  -> set ASC_NAME at the top")
    sim = LTspice.create_from(LTSPICE_EXE) if LTSPICE_EXE else LTspice
    runner = SimRunner(output_folder=OUT_DIR, simulator=sim, parallel_sims=PARALLEL_SIMS)

    net_path = str(NETLIST_FILE or sim.create_netlist(ASC_FILE))
    net_path = absolutize_includes(net_path, os.path.dirname(os.path.abspath(ASC_FILE)))
    print(f"Netlist: {net_path}\nResults folder: {OUT_DIR}")
    print("(spicelib 'Could not find library' warnings are harmless - LTspice finds them)")
    net = SpiceEditor(net_path)
    missing = []
    for ref in [SRC_VMAG] + SRC_IBIAS + RG_INA + RG_FDA1 + RG_FDA2:
        try:
            net.get_component_value(ref)
        except Exception:
            missing.append(ref)
    if missing:
        raise RuntimeError(f"These components are not in {net_path}: {missing}")
    net.add_instruction(TRAN_CMD)
    net.add_instruction(".options plotwinsize=0")

    # field list: 0.10 ... 10.00 mT, step 0.01 mT (integer steps -> no float drift)
    n0, n1 = round(B_MIN_mT / B_STEP_mT), round(B_MAX_mT / B_STEP_mT)
    b_list = [round(n * B_STEP_mT, 4) * 1e-3 for n in range(n0, n1 + 1)]
    sw_run = [s for s in SW_CODES if not (SKIP_ZERO_CURRENT and sw_current(s) == 0)]

    cases = []
    for sw in sw_run:
        for b in b_list:
            c = Case(idx=len(cases), sw=sw, b_T=float(b))
            c.x_in = c.vh_pred
            if c.i_bias == 0:
                c.code, c.fda1, c.fda2 = N_CODES - 1, 1, 1
            else:
                c.pick()
            cases.append(c)
    if SMOKE_TEST:
        cases = [c for c in cases if abs(c.b_T - 5e-3) < 1e-9]
        print("SMOKE_TEST: one case per current at B = 5 mT")
    print(f"{len(cases)} cases = {len(sw_run)} currents x {len(b_list)} fields "
          f"({B_MIN_mT}..{B_MAX_mT} mT, step {B_STEP_mT} mT), target |Vd| <= {TARGET_V} V")
    for sw in sw_run:
        print(f"   SW{sw}: I = {sw_current(sw)*1e3:.4f} mA")

    history = []
    pending = cases
    rnd = 0
    while pending:
        print(f"\n=== AGC round {rnd}: {len(pending)} simulations ===", flush=True)
        _PROG.update(n=0, tot=len(pending), t0=time.time())
        for c in pending:
            net.set_element_model(SRC_VMAG, f"SINE({B_SIGN * c.b_T:.9g} 0 0)")   # field = DC offset
            for s in SRC_IBIAS:
                net.set_component_value(s, f"{c.i_bias:.9g}")
            for r in RG_INA:
                net.set_component_value(r, f"{R_WB[c.code]:.6g}")
            for r in RG_FDA1:
                net.set_component_value(r, f"{FDA1_RG[c.fda1]:.6g}")
            for r in RG_FDA2:
                net.set_component_value(r, f"{FDA2_RG[c.fda2]:.6g}")
            runner.run(net, run_filename=f"{c.name}.net", callback=progress_cb)
        runner.wait_completion()

        nxt, n_ok = [], 0
        for c in pending:
            raw_path = os.path.join(OUT_DIR, f"{c.name}.raw")
            row = dict(case=c.idx, iter=c.it, SW=c.sw, I_mA=c.i_bias * 1e3,
                       B_mT=round(c.b_T * 1e3, 4), Vmag_offset_V=B_SIGN * c.b_T,
                       V_SIB_mV=S_HALL * c.i_bias * c.b_T * 1e3,
                       code=c.code, Rg_ina=R_WB[c.code], G_ina=c.g_ina,
                       G_fda1_nom=c.fda1, Rg_fda1=FDA1_RG[c.fda1], G_fda1=c.g_fda1,
                       G_fda2_nom=c.fda2, Rg_fda2=FDA2_RG[c.fda2], G_fda2=c.g_fda2,
                       G_fda=c.g_fda1 * c.g_fda2, k_used=c.k,
                       Vd_pred=c.k * c.vh_pred * c.g_tot)
            try:
                m = measure(raw_path)
            except Exception as e:
                log_path = os.path.join(OUT_DIR, f"{c.name}.log")
                c.done, c.status = True, f"SIM/READ ERROR: {e}"
                print(f"\n[{c.name}] {e}\n  log: {log_path}")
                for l in (log_errors(log_path) or read_log(log_path).splitlines()[-15:]):
                    print("   ", l)
                row["status"] = c.status
                history.append(row)
                continue
            update(c, m)
            row.update(m)
            row["status"] = c.status if c.done else "retry"
            history.append(row)
            cleanup(c.name)
            if c.done:
                n_ok += row["status"] == "OK"
            else:
                nxt.append(c)
            if VERBOSE and row["status"] != "OK":
                print(f"SW{c.sw} I={c.i_bias*1e3:6.3f}mA B={c.b_T*1e3:6.2f}mT code={row['code']:3d} "
                      f"Gina={row['G_ina']:6.2f} Gfda1={row['G_fda1']:4.2f} Gfda2={row['G_fda2']:4.2f} "
                      f"Vd={m['vout_dc']:+.4f}V -> {row['status']}")
        print(f"  round {rnd}: {n_ok} OK, {len(nxt)} need another run")
        pending = nxt
        rnd += 1

    # ---- final table -----------------------------------------------------------
    write_csv(os.path.join(OUT_DIR, "agc_dc_iterations.csv"), history)
    by_case = {}
    for r in history:
        by_case.setdefault(r["case"], []).append(r)
    final = []
    for k in sorted(by_case):
        runs = sorted(by_case[k], key=lambda r: r["iter"])
        last = runs[-1]
        valid = [r for r in runs if "vout_abs" in r and not r["ina_sat"] and not r["fda_sat"]
                 and r["vout_abs"] <= TARGET_V]
        if valid and last["status"] != "OK" and not last["status"].startswith(("I=0", "B=0")):
            best = dict(max(valid, key=lambda r: r["vout_abs"]))
            best["status"] = ("OK" if best["vout_abs"] >= LOW_FRAC * TARGET_V
                              else f"best valid run ({last['status']})")
            final.append(best)
        else:
            final.append(dict(last))
    for r in final:
        r["G_total"] = r["G_ina"] * r["G_fda1"] * r["G_fda2"]
        ib, b = r["I_mA"] * 1e-3, r["B_mT"] * 1e-3
        ok = ib > 0 and "vout_abs" in r
        if ok and b != 0 and "vhA_dc" in r:
            r["S_eff_A"] = abs(r["vhA_dc"]) / (ib * abs(b))
            if abs(r["vhA_dc"]) > 0:
                r["chain_ratio"] = r["vout_abs"] / (K_BACK * r["G_total"] * abs(r["vhA_dc"]))
        if ok:
            r["Vh_back_mV"] = r["vout_abs"] / (K_BACK * r["G_total"]) * 1e3
            r["B_est_mT"] = r["Vh_back_mV"] * 1e-3 / (S_HALL * ib) * 1e3
            r["B_err_pct"] = (r["B_est_mT"] / abs(r["B_mT"]) - 1) * 100 if b != 0 else ""

    ratios = [r["B_est_mT"] / r["B_mT"] for r in final
              if "B_est_mT" in r and r["B_mT"] != 0 and r["status"] == "OK"]
    cal = float(np.median(ratios)) if ratios else 1.0
    print(f"\nBack-calc factor (B_est/B_true, median over OK points) = {cal:.4f}")
    for r in final:
        if "B_est_mT" in r:
            r["B_est_cal_mT"] = r["B_est_mT"] / cal
            r["B_err_cal_pct"] = (r["B_est_cal_mT"] / abs(r["B_mT"]) - 1) * 100 if r["B_mT"] != 0 else ""

    final.sort(key=lambda r: (r["I_mA"], r["B_mT"]))
    write_csv(os.path.join(OUT_DIR, "agc_dc_summary_raw.csv"), final)
    write_report(os.path.join(OUT_DIR, "agc_dc_results.csv"), final)
    per_dir = os.path.join(OUT_DIR, "per_current")
    os.makedirs(per_dir, exist_ok=True)
    for sw in sw_run:
        rows = [r for r in final if r["SW"] == sw]
        if rows:
            write_report(os.path.join(per_dir, f"SW{sw}_I_{sw_current(sw)*1e3:.4f}mA.csv"), rows)

    counts = {}
    for r in final:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    print(f"\nResults folder: {OUT_DIR}")
    print("  agc_dc_results.csv, per_current/*.csv, agc_dc_summary_raw.csv, "
          "agc_dc_iterations.csv, agc_dc_plots.png")
    for k, v in counts.items():
        print(f"  {v:6d}  {k}")
    make_plots(final)


if __name__ == "__main__":
    main()
