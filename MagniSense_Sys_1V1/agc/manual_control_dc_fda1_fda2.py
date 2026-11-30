"""
Hall AFE automatic-gain-control (AGC) sweep for LTspice
=======================================================
Circuit: 2x HW322B (spinning phases A/B) -> 2x AD8226 (Rg = AD8403-50k rheostat)
         -> FDA (Rf = 12.4k, Rg selects gain 1/2/4/6) -> diff output.

Sweep: all 16 bias-switch codes (SW0000..SW1111)  x  B = 0..10 mT (0.1 mT step)
  I     = V_SET * sum(1/R_i, switch i ON)          (SW1111 -> 5.1237 mA)
  Vmag1 = SINE(-B/2 0 F_SIG)                    (field swings 0..B, B in tesla)

AGC (closed loop, per point):
  pick (AD8403 code, FDA gain) so Vout_pp = V(vo_fda+)-V(vo_fda-) is as large as
  possible but <= 1.2 Vpp, preferring LOW INA gain (bandwidth + Hall-offset headroom)
  -> simulate -> measure -> if over/under/clipping: recalibrate and re-run.

Back-calculation:  Vh = Vout_pp / (K_BACK*G_ina*G_fda),  B_est = Vh / (S*I)

Outputs (OUT_DIR = <script folder>/agc_runs):
  agc_summary.csv, agc_iterations.csv, agc_plots.png

Requires: pip install spicelib numpy matplotlib   (pandas NOT needed)
"""

import os
import csv
import math
import time
import threading
from dataclasses import dataclass, field

import numpy as np
try:
    import matplotlib.pyplot as plt
except Exception as _e:          # e.g. blocked by Windows Application Control
    plt = None
    print(f"[warn] matplotlib unavailable ({_e}); plots skipped, CSVs still written")
from spicelib import SimRunner, SpiceEditor, RawRead
from spicelib.simulators.ltspice_simulator import LTspice

# =============================================================================
# USER CONFIG
# =============================================================================
ASC_FILE = r"C:\Users\meet\Downloads\LTspice\LTspice\NA_Block_Schematic\magnisense_v1_agc_simulation.asc"
NETLIST_FILE = None          # set to a .net path to skip netlist generation
LTSPICE_EXE = None           # e.g. r"C:\Program Files\ADI\LTspice\LTspice.exe" if auto-detect fails
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(SCRIPT_DIR, "agc_runs")   # all results go here
PARALLEL_SIMS = 4

# --- bias current: 4 switched resistors in parallel ---------------------------
# I = V_SET * sum(1/R_i for switches ON). V_SET = 68.135 mV reproduces your
# hall_sweep_out currents: SW1000 0.3407, SW0100 0.6813, SW0010 1.3654,
# SW0001 2.7363, SW1111 5.1237 mA
V_SET = 0.068135                           # V
R_OUT = [200.0, 100.0, 49.9, 24.9]         # ohm, bit order SW1 SW2 SW3 SW4
SW_CODES = [f"{i & 1}{(i >> 1) & 1}{(i >> 2) & 1}{(i >> 3) & 1}" for i in range(16)]  # all 16
# SW_CODES = ["1000", "0100", "0010", "0001", "1111"]   # <- quicker subset


def sw_current(sw):
    return V_SET * sum(1.0 / r for bit, r in zip(sw, R_OUT) if bit == "1")


# --- Hall plate / field ------------------------------------------------------
S_HALL = 2000.0                            # V/(A*T)  -> Vh = S*I*B
B_MAX_mT = 10.0
B_STEP_mT = 0.1
F_SIG = 100e3                              # Hz, Vmag sine frequency

# --- output limit ------------------------------------------------------------
TARGET_VPP = 1.2                           # V, max differential FDA output
MARGIN = 0.95                              # aim at 95 % of the limit
LOW_FRAC = 0.80                            # re-run if Vpp < 80 % of limit (and gain can rise)
MAX_ITER = 8
TIE_TOL = 0.03                             # combos within 3 % of best Vpp -> pick lowest INA gain

# --- AD8403 (50k) used as rheostat W-B for AD8226 Rg -------------------------
R_AB = 50e3
R_W = 50.0                                 # wiper resistance (typ.)
N_CODES = 256
G_INA_MAX = 15.0                           # max INA gain allowed (AD8403 code >= 18)
INA_SWING_MAX = 1.30                       # V, max one-sided INA output excursion from REF

# --- FDA ---------------------------------------------------------------------
RF_FDA = 12.4e3
FDA_RG = {1: 12.4e3, 2: 6.19e3, 4: 3.09e3, 6: 2.05e3}   # E96 values

# --- combination factor ------------------------------------------------------
K_INIT = 2.0          # Vo_ina1 and Vo_ina2 antiphase -> FDA sees 2x (recalibrated from sim)
K_BACK = 2.0          # factor used to back-calculate B from Vout (ideal = 2)

# --- component / node names in the schematic --------------------------------
SRC_VMAG = "Vmag1"
SRC_IBIAS = ["Ibias1", "Ibias2"]
RG_INA = ["R1G", "R2G"]
RG_FDA = ["R1C", "R2C"]
NODES = {
    "a_l": "a_l", "a_r": "a_r", "b_t": "b_t", "b_b": "b_b",
    "ina1": "vo_ina1", "ina2": "vo_ina2",
    "fdap": "vo_fda+", "fdan": "vo_fda-",
    "vocm": "vocm", "vsupp": "vsupp",
}

# --- measurement ---------------------------------------------------------------
N_CYC = 10                 # steady-state window = last N_CYC periods
RAIL_MARGIN = 0.10         # V, clipping detection margin to rails
KEEP_RAW = False           # delete .raw after reading (they are large)
SAVE_WAVEFORMS = False     # save steady-state waveforms per final case (npz)
SMOKE_TEST = False         # True: run ONE case only (SW1111, 5 mT)

# =============================================================================
# GAIN TABLES
# =============================================================================
CODES = np.arange(N_CODES)
R_WB = CODES / N_CODES * R_AB + R_W
G_INA = 1.0 + 49.4e3 / R_WB
FDA_LIST = [(g, RF_FDA / rg) for g, rg in FDA_RG.items()]   # (nominal, actual)


def choose_gains(vh_pp, k, x_in, g_ina_cap, g_tot_cap):
    """Return (code, fda_nominal).
    vh_pp : expected Hall p-p (V)       k : FDA-combination/chain factor
    x_in  : worst input-referred INA excursion incl. offset (V)
    Maximise Vout <= TARGET*MARGIN; among near-best combos take the LOWEST INA gain."""
    lim = TARGET_VPP * MARGIN
    cand = []
    for g_nom, g_fda in FDA_LIST:
        ok = ((G_INA <= min(G_INA_MAX, g_ina_cap)) & (G_INA * g_fda <= g_tot_cap)
              & (G_INA * x_in <= INA_SWING_MAX))
        vpp = k * vh_pp * G_INA * g_fda
        ok &= vpp <= lim
        for j in np.where(ok)[0]:
            cand.append((vpp[j], G_INA[j], int(CODES[j]), g_nom))
    if not cand:
        return (N_CODES - 1, min(FDA_RG))          # minimum possible gain
    best = max(c[0] for c in cand)
    near = [c for c in cand if c[0] >= best * (1 - TIE_TOL)]
    _, _, code, g_nom = min(near, key=lambda c: (c[1], -c[0]))
    return (code, g_nom)


# =============================================================================
# CASE STATE
# =============================================================================
@dataclass
class Case:
    idx: int
    sw: str
    b_T: float
    k: float = K_INIT
    x_in: float = 0.0                 # input-referred INA excursion (set from vh_pred / meas)
    g_ina_cap: float = G_INA_MAX
    g_tot_cap: float = 1e9
    code: int = 0
    fda: int = 1
    it: int = 0
    done: bool = False
    status: str = ""

    @property
    def i_bias(self):
        return sw_current(self.sw)

    @property
    def vh_pred(self):
        b = self.b_T if self.b_T > 0 else B_STEP_mT * 1e-3
        return S_HALL * self.i_bias * b

    @property
    def g_ina(self):
        return float(G_INA[self.code])

    @property
    def g_fda(self):
        return RF_FDA / FDA_RG[self.fda]

    @property
    def name(self):
        return f"c{self.idx:04d}_it{self.it}"

    def pick(self):
        self.code, self.fda = choose_gains(self.vh_pred, self.k, self.x_in,
                                           self.g_ina_cap, self.g_tot_cap)


# =============================================================================
# RAW / LOG HELPERS
# =============================================================================
def read_traces(raw_path):
    raw = RawRead(raw_path, verbose=False)
    # LTspice may store several plots (e.g. Operating Point + Transient) -> pick the transient one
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
    # trace 0 is the time axis (avoids a spicelib get_axis() bug)
    t = np.abs(np.asarray(raw.get_trace(0).get_wave(0), float))
    t, ui = np.unique(t, return_index=True)
    out = {"t": t}
    for key, node in NODES.items():
        n = names.get(f"v({node.lower()})")
        out[key] = None if n is None else np.asarray(raw.get_trace(n).get_wave(0), float)[ui]
    return out


def steady(tr, npts_per_cyc=200):
    """Resample last N_CYC periods on a uniform grid."""
    t_end = tr["t"][-1]
    t0 = t_end - N_CYC / F_SIG
    if t0 < 0:
        raise RuntimeError("Transient too short for N_CYC periods")
    tu = np.linspace(t0, t_end, N_CYC * npts_per_cyc, endpoint=False)
    res = {"t": tu}
    for k, y in tr.items():
        if k != "t" and y is not None:
            res[k] = np.interp(tu, tr["t"], y)
    return res


def fund(tu, y):
    """Fundamental phasor (peak amplitude, phase deg) at F_SIG."""
    x = 2.0 / len(y) * np.sum((y - y.mean()) * np.exp(-2j * np.pi * F_SIG * tu))
    return abs(x), math.degrees(np.angle(x))


def pp(y):
    return float(np.max(y) - np.min(y))


def measure(raw_path):
    s = steady(read_traces(raw_path))
    tu = s["t"]
    m = {}
    if "a_l" in s and "a_r" in s:
        m["vhA_pp"] = pp(s["a_l"] - s["a_r"])
        m["vhA_dc"] = float(np.mean(s["a_l"] - s["a_r"]))
    if "b_b" in s and "b_t" in s:
        m["vhB_pp"] = pp(s["b_b"] - s["b_t"])
        m["vhB_dc"] = float(np.mean(s["b_b"] - s["b_t"]))
    # each Hall terminal separately: peak amplitude (=pp/2) and DC (mean)
    for key in ("a_l", "a_r", "b_b", "b_t"):
        if key in s:
            m[f"{key}_amp"] = pp(s[key]) / 2
            m[f"{key}_dc"] = float(np.mean(s[key]))
    vs_min = float(np.min(s["vsupp"])) if "vsupp" in s else 3.3
    m["vsupp_min"] = vs_min
    vref = float(np.mean(s["vocm"])) if "vocm" in s else vs_min / 2
    m["vocm_dc"] = vref
    sat = {}
    for key in ("ina1", "ina2", "fdap", "fdan"):
        if key in s:
            y = s[key]
            m[f"{key}_pp"] = pp(y)
            m[f"{key}_min"] = float(np.min(y))
            m[f"{key}_max"] = float(np.max(y))
            m[f"{key}_dc"] = float(np.mean(y))
            sat[key] = (np.min(y) < RAIL_MARGIN) or (np.max(y) > vs_min - RAIL_MARGIN)
    # worst INA excursion from REF (offset + signal), output-referred
    exc = [float(np.max(np.abs(s[k] - vref))) for k in ("ina1", "ina2") if k in s]
    m["ina_exc_max"] = max(exc) if exc else float("nan")
    if "ina1" in s and "ina2" in s:
        _, p1 = fund(tu, s["ina1"])
        _, p2 = fund(tu, s["ina2"])
        m["ina_phase_deg"] = (p1 - p2 + 180) % 360 - 180
        m["ina_diff_pp"] = pp(s["ina1"] - s["ina2"])
    if "fdap" in s and "fdan" in s:
        vd = s["fdap"] - s["fdan"]
        m["vout_pp"] = pp(vd)
        m["vout_dc"] = float(np.mean(vd))
    else:
        raise RuntimeError("FDA output nodes not found in raw file")
    m["ina_sat"] = bool(sat.get("ina1") or sat.get("ina2"))
    m["fda_sat"] = bool(sat.get("fdap") or sat.get("fdan"))
    return m, s


def read_log(path):
    """LTspice logs are often UTF-16; read either way."""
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
    """Make relative .lib/.inc paths absolute (runs happen in OUT_DIR, not next to the .asc)."""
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


_PROG = {"n": 0, "tot": 0, "t0": 0.0}
_LOCK = threading.Lock()


def progress_cb(raw_file, log_file):
    """Called by spicelib when each simulation finishes -> live progress + ETA."""
    with _LOCK:
        _PROG["n"] += 1
        n, tot = _PROG["n"], _PROG["tot"]
        el = time.time() - _PROG["t0"]
        eta = el / n * (tot - n)
        if n == 1 or n % 10 == 0 or n == tot:
            print(f"  sim {n:5d}/{tot}  elapsed {el/60:5.1f} min  ETA {eta/60:5.1f} min", flush=True)


# =============================================================================
# AGC DECISION
# =============================================================================
def update(c: Case, m: dict):
    vpp = m["vout_pp"]
    if c.i_bias == 0:
        c.done, c.status = True, "I=0 (SW0000, no bias)"
        return
    if c.b_T == 0:
        c.done, c.status = True, "B=0 (no AC signal)"
        return
    sat_i, sat_f = m["ina_sat"], m["fda_sat"]
    if not (sat_i or sat_f) and LOW_FRAC * TARGET_VPP <= vpp <= TARGET_VPP:
        c.done, c.status = True, "OK"
        return

    old = (c.code, c.fda)
    if sat_i:      # INA clipping (signal + Hall offset) -> halve INA gain ceiling
        c.g_ina_cap = min(c.g_ina_cap, 0.5 * c.g_ina)
    else:          # learn real input-referred excursion (includes Hall offset)
        c.x_in = max(c.vh_pred, m["ina_exc_max"] / c.g_ina)
    if sat_f:      # FDA clipping -> lower total-gain ceiling
        c.g_tot_cap = min(c.g_tot_cap, 0.7 * c.g_ina * c.g_fda)
    if not (sat_i or sat_f):   # measurement trustworthy -> recalibrate chain factor
        lin = c.vh_pred * c.g_ina * c.g_fda
        c.k = float(np.clip(vpp / lin, 0.05, 20.0)) if lin > 0 else c.k
    c.pick()
    if (c.code, c.fda) == old:
        c.done = True
        c.status = ("LIMIT: max gain reached" if (vpp < LOW_FRAC * TARGET_VPP and not (sat_i or sat_f))
                    else "LIMIT: clipping/over target at min gain")
        c.code, c.fda = old
        return
    if c.it + 1 >= MAX_ITER:
        c.code, c.fda = old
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


def make_plots(final):
    if plt is None:
        return
    data = [r for r in final if "vout_pp" in r and r["I_mA"] > 0]
    if not data:
        print("No valid results to plot - see log errors above.")
        return
    sws = sorted({r["SW"] for r in data}, key=lambda s: sw_current(s))
    cmap = plt.get_cmap("viridis")
    fig, ax = plt.subplots(2, 3, figsize=(17, 9), sharex=True)
    for i, sw in enumerate(sws):
        d = [r for r in data if r["SW"] == sw]
        col = cmap(i / max(1, len(sws) - 1))
        B = [r["B_mT"] for r in d]
        lab = f"SW{sw} {sw_current(sw)*1e3:.3f} mA"
        ax[0, 0].plot(B, [r["vout_pp"] for r in d], ".-", ms=3, lw=0.8, color=col, label=lab)
        ax[0, 1].semilogy(B, [r["G_total"] for r in d], ".-", ms=3, lw=0.8, color=col, label=lab)
        ax[1, 0].plot(B, [r["code"] for r in d], ".-", ms=3, lw=0.8, color=col, label=lab)
        ax[1, 1].step(B, [r["G_fda_nom"] for r in d], where="mid", lw=0.8, color=col, label=lab)
        db = [r for r in d if r["B_mT"] > 0 and r.get("B_est_cal_mT", "") != ""]
        ax[0, 2].plot([r["B_mT"] for r in db], [r["B_est_cal_mT"] for r in db], ".", ms=3, color=col, label=lab)
        ax[1, 2].plot([r["B_mT"] for r in db], [r["B_err_cal_pct"] for r in db], ".-", ms=3, lw=0.8,
                      color=col, label=lab)
    ax[0, 0].axhline(TARGET_VPP, color="k", ls="--", lw=1)
    ax[0, 2].plot([0, B_MAX_mT], [0, B_MAX_mT], "k--", lw=1)
    ax[0, 0].set_ylabel("Vout diff (Vpp)")
    ax[0, 1].set_ylabel("Total gain G_ina*G_fda")
    ax[1, 0].set_ylabel("AD8403 code")
    ax[1, 1].set_ylabel("FDA gain")
    ax[0, 2].set_ylabel("B back-calculated (mT, calibrated)")
    ax[1, 2].set_ylabel("B error (%)")
    ax[1, 2].set_ylim(-20, 20)
    for a in ax.flat:
        a.grid(alpha=0.3)
    for a in ax[1]:
        a.set_xlabel("B (mT)")
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="center right", fontsize=7)
    fig.tight_layout(rect=(0, 0, 0.88, 1))
    fig.savefig(os.path.join(OUT_DIR, "agc_plots.png"), dpi=150)
    plt.show()


# =============================================================================
# MAIN
# =============================================================================
def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    sim = LTspice.create_from(LTSPICE_EXE) if LTSPICE_EXE else LTspice
    runner = SimRunner(output_folder=OUT_DIR, simulator=sim, parallel_sims=PARALLEL_SIMS)

    net_path = str(NETLIST_FILE or sim.create_netlist(ASC_FILE))   # writes .net next to the .asc
    net_path = absolutize_includes(net_path, os.path.dirname(os.path.abspath(ASC_FILE)))
    print(f"Netlist: {net_path}\nResults folder: {OUT_DIR}")
    print("(spicelib 'Could not find library' warnings are harmless - LTspice finds them)")
    net = SpiceEditor(net_path)
    net.add_instruction(".options plotwinsize=0")   # no waveform compression

    b_list = np.round(np.arange(0, B_MAX_mT + B_STEP_mT / 2, B_STEP_mT), 6) * 1e-3
    cases = []
    for sw in SW_CODES:
        for b in b_list:
            c = Case(idx=len(cases), sw=sw, b_T=float(b))
            c.x_in = c.vh_pred
            if c.i_bias == 0:
                c.code, c.fda = N_CODES - 1, 1          # I=0: just record, min gain
            else:
                c.pick()
            cases.append(c)
    if SMOKE_TEST:
        cases = [c for c in cases if c.sw == "1111" and abs(c.b_T - 5e-3) < 1e-9][:1]
        print("SMOKE_TEST: running only SW1111, B=5 mT")
    print(f"{len(cases)} cases:")
    for sw in SW_CODES:
        print(f"   SW{sw}: I = {sw_current(sw)*1e3:.4f} mA")

    history = []
    pending = cases
    rnd = 0
    while pending:
        print(f"\n=== AGC round {rnd}: {len(pending)} simulations "
              f"(results print when the round finishes) ===", flush=True)
        _PROG.update(n=0, tot=len(pending), t0=time.time())
        for c in pending:
            vb = c.b_T / 2
            net.set_element_model(SRC_VMAG, f"SINE({-vb:.9g} {-vb:.9g} {F_SIG:.9g})")
            for s in SRC_IBIAS:
                net.set_component_value(s, f"{c.i_bias:.9g}")
            for r in RG_INA:
                net.set_component_value(r, f"{R_WB[c.code]:.6g}")
            for r in RG_FDA:
                net.set_component_value(r, f"{FDA_RG[c.fda]:.6g}")
            runner.run(net, run_filename=f"{c.name}.net", callback=progress_cb)
        runner.wait_completion()

        nxt = []
        for c in pending:
            raw_path = os.path.join(OUT_DIR, f"{c.name}.raw")
            row = dict(case=c.idx, iter=c.it, SW=c.sw, I_mA=c.i_bias * 1e3,
                       B_mT=c.b_T * 1e3, code=c.code, Rg_ina=R_WB[c.code],
                       G_ina=c.g_ina, G_fda_nom=c.fda, Rg_fda=FDA_RG[c.fda],
                       G_fda=c.g_fda, k_used=c.k,
                       Vout_pred=c.k * c.vh_pred * c.g_ina * c.g_fda)
            try:
                m, s = measure(raw_path)
            except Exception as e:
                log_path = os.path.join(OUT_DIR, f"{c.name}.log")
                errs = log_errors(log_path)
                c.done, c.status = True, f"SIM/READ ERROR: {e}"
                print(f"\n[{c.name}] {e}\n  raw exists: {os.path.exists(raw_path)}\n  log: {log_path}")
                for l in (errs or read_log(log_path).splitlines()[-15:]):
                    print("   ", l)
                row["status"] = c.status
                history.append(row)
                continue
            update(c, m)
            row.update(m)
            row["status"] = c.status if c.done else "retry"
            history.append(row)
            if c.done and SAVE_WAVEFORMS:
                np.savez(os.path.join(OUT_DIR, f"wave_{c.idx:04d}.npz"), **s)
            if not KEEP_RAW and os.path.exists(raw_path):
                os.remove(raw_path)
            if not c.done:
                nxt.append(c)
            if row["status"] != "OK" or rnd > 0:
                b_est = (m["vout_pp"] / (K_BACK * row["G_ina"] * row["G_fda"]) / (S_HALL * c.i_bias) * 1e3
                         if c.i_bias > 0 else float("nan"))
                print(f"SW{c.sw} I={c.i_bias*1e3:6.3f}mA B={c.b_T*1e3:5.1f}mT code={row['code']:3d} "
                      f"Gina={row['G_ina']:7.2f} Gfda={row['G_fda']:4.2f} Vout={m['vout_pp']:.4f}Vpp "
                      f"B_est={b_est:6.3f}mT satINA={m['ina_sat']} satFDA={m['fda_sat']} -> {row['status']}")
        pending = nxt
        rnd += 1

    # ---- final table ------------------------------------------------------------
    write_csv(os.path.join(OUT_DIR, "agc_iterations.csv"), history)
    # final point per case = BEST valid run (no clipping, Vout <= limit, largest Vout);
    # if no run is valid, keep the last one
    by_case = {}
    for r in history:
        by_case.setdefault(r["case"], []).append(r)
    final = []
    for k in sorted(by_case):
        runs = sorted(by_case[k], key=lambda r: r["iter"])
        last = runs[-1]
        valid = [r for r in runs if "vout_pp" in r and not r["ina_sat"] and not r["fda_sat"]
                 and r["vout_pp"] <= TARGET_VPP]
        if valid and last["status"] not in ("OK",) and not last["status"].startswith(("B=0", "I=0")):
            best = dict(max(valid, key=lambda r: r["vout_pp"]))
            best["status"] = ("OK" if best["vout_pp"] >= LOW_FRAC * TARGET_VPP
                              else f"best valid run ({last['status']})")
            final.append(best)
        else:
            final.append(dict(last))
    for r in final:
        r["G_total"] = r["G_ina"] * r["G_fda"]
        ib, b = r["I_mA"] * 1e-3, r["B_mT"] * 1e-3
        ok_ib = ib > 0 and "vout_pp" in r
        r["S_eff_A"] = r["vhA_pp"] / (ib * b) if (ok_ib and "vhA_pp" in r and b > 0) else ""
        # chain gain actually achieved vs ideal (shows INA bandwidth loss at F_SIG)
        if ok_ib and r.get("vhA_pp", 0) > 0:
            r["G_chain_meas"] = r["vout_pp"] / r["vhA_pp"]
            r["G_chain_ideal"] = K_BACK * r["G_total"]
            r["chain_ratio"] = r["G_chain_meas"] / r["G_chain_ideal"]
        # back-calculation: Vout -> Vh -> B
        if ok_ib:
            r["Vh_back_mV"] = r["vout_pp"] / (K_BACK * r["G_total"]) * 1e3
            r["B_est_mT"] = r["Vh_back_mV"] * 1e-3 / (S_HALL * ib) * 1e3
            r["B_err_pct"] = (r["B_est_mT"] / r["B_mT"] - 1) * 100 if b > 0 else ""

    ratios = [r["B_est_mT"] / r["B_mT"] for r in final
              if "B_est_mT" in r and r["B_mT"] > 0 and r["status"] == "OK"]
    cal = float(np.median(ratios)) if ratios else 1.0
    print(f"\nBack-calc factor (B_est/B_true, median over OK points) = {cal:.4f}")
    for r in final:
        if "B_est_mT" in r:
            r["B_est_cal_mT"] = r["B_est_mT"] / cal
            r["B_err_cal_pct"] = (r["B_est_cal_mT"] / r["B_mT"] - 1) * 100 if r["B_mT"] > 0 else ""
    write_csv(os.path.join(OUT_DIR, "agc_summary.csv"), final)

    counts = {}
    for r in final:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    print(f"\nResults folder: {OUT_DIR}")
    print("  agc_summary.csv, agc_iterations.csv, agc_plots.png")
    for k, v in counts.items():
        print(f"  {v:5d}  {k}")
    make_plots(final)


if __name__ == "__main__":
    main()
