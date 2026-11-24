"""
ergun_pressure_calibration.py -- Standalone Ergun pressure-drop calibration.

Fits the lumped Ergun model:

    dP [Pa] = alpha * (mu_mix [Pa*s]    * F_vol [cm^3/s])
            + beta  * (rho_mix [kg/m^3] * F_vol^2 [cm^6/s^2])

alpha and beta are purely geometric bed constants (particle size, void
fraction, bed length).  All dependence on temperature and composition enters
analytically through the gas-property functions:

    mu_mix  -- Sutherland's law + Wilke's mixing rule
    rho_mix -- ideal gas law for the mixture
    F_vol   -- SCCM corrected to actual conditions via the ideal gas law

Because alpha and beta are condition-independent, fitting them at one
(T, composition) pair and evaluating the gas properties at any other pair
gives the predicted pressure drop at that condition.

Experimental sequence
---------------------
  Phase 0 -- Zero-flow baseline.
              Set all MFCs to zero, wait BASELINE_SETTLE_S, then read pressure
              N_BASELINE times. Used to detect transducer offset and correct
              all dP values.

  Phase 1 -- Calibration flow sweep.
              Ramp furnace to CALIB_T_C under N2 purge, then visit each flow
              rate in FLOW_RATES_SCCM at fixed (CALIB_X_H2, CALIB_X_BUT).
              At each setpoint: settle SETTLE_S s, then sample N_SAMPLES
              pressure readings at SAMPLE_INTERVAL_S intervals.
              Points with P_std > REJECT_STD_PSI are discarded.
              Fit alpha and beta by non-negative least squares.

  Phase 2 -- Verification at varied (T, composition).
              Visit each point in VERIFY_POINTS at the fixed flow
              VERIFY_FLOW_SCCM.  Compare model predictions to measurements.
              This checks whether the gas-property functions correctly capture
              the T and composition dependence without refitting alpha/beta.

Outputs
-------
  - Console log with per-point statistics, fit metrics, and verification table
  - ergun_fit.json (in PROCESSED_DIR, where controller_bo.py reads it) containing
    fit coefficients, calibration records, verification records, and per-phase
    statistics. Written to a .tmp file and then renamed, so a reader never sees
    a partly written fit.
  - ergun_calibration_results.csv (in PROCESSED_DIR) containing the same data in
    tabular form: metadata key-value rows, then one row per accepted calibration
    point (Phase 1) and one row per accepted verification point (Phase 2), with
    rejected-point sub-tables appended after each phase

Hardware is driven directly from Python with the same driver modules as the
controllers (furnace_control.py, mfc_control.py, valve_control.py,
pressure_control.py). The script takes the shared controller process lock, so
it cannot run while a controller is running, and the reverse.

No GC triggers, no ReportWatcher, no hydrogen pre-treatment, no Telegram.
Shutdown Mode (valves to the Close-Valves-other-than-N2 state, H2 / n-butane /
CH4 to zero, N2 to SHUTDOWN_N2_SCCM, furnace SV to SHUTDOWN_FURNACE_C) is
entered on normal completion, on too few accepted calibration points, and on
any Exception. Ctrl+C (KeyboardInterrupt) skips Shutdown Mode, as in the
controllers; ValveController.close() still applies the N2 valve state on exit.

Usage
-----
    python ergun_pressure_calibration.py      (from the reactor_pc folder)

Make sure:
  - No controller is running (the shared lock stops the script if one is).
  - COM4 (furnace) and COM7 (MFCs) are not held by another process (SDPROC
    Control software, a serial terminal, or a standalone driver run).
  - No LabVIEW VI is running and no NI MAX test panel is ON for the valve lines
    or the pressure channel. Both cDAQ chassis are connected and powered.
"""

import csv, os, sys, time, json, msvcrt
from datetime import datetime
from pathlib import Path
from statistics import median

import numpy as np
from scipy.optimize import nnls

from furnace_control import FurnaceController
from mfc_control import MFCController, FULL_SCALE_SCCM
from valve_control import ValveController
from pressure_control import PressureController

# =============================================================================
# Phase 1 -- Calibration design
# =============================================================================

# Fixed condition for the flow sweep.
# Mid-range of the BO space; change if a different reference is preferred.
CALIB_T_C   = 210.0    # degC
CALIB_X_H2  = 0.750    # H2 mole fraction
CALIB_X_BUT = 0.075    # n-butane mole fraction
# x_N2 = 1 - CALIB_X_H2 - CALIB_X_BUT (derived; not set here)

# Total flow rates to sweep [SCCM].  Must be > 0 and within MFC limits
# (0-500 SCCM = 0-100 %FS).  A 2.5x range gives the fit good leverage on
# the quadratic inertial term.
FLOW_RATES_SCCM = [100, 125, 150, 175, 200, 225, 250]

# =============================================================================
# Phase 2 -- Verification design
# =============================================================================

# Fixed flow rate used for all verification points [SCCM].
# 200 SCCM matches the BO campaign nominal flow and is mid-sweep.
VERIFY_FLOW_SCCM = 200.0

# (T_C, x_H2, x_but) points to visit for verification.
# Using all 8 BO initialisation points gives wide (T, composition) coverage.
VERIFY_POINTS = [
    [210.252599, 0.79109, 0.096643],   # iter 1
    [222.752599, 0.59109, 0.071643],   # iter 2
    [204.002599, 0.89109, 0.084143],   # iter 3
    [216.502599, 0.69109, 0.059143],   # iter 4
    [219.627599, 0.54109, 0.077893],   # iter 5
    [207.127599, 0.74109, 0.052893],   # iter 6
    [200.877599, 0.84109, 0.065393],   # iter 7
    [213.377599, 0.64109, 0.090393],   # iter 8
]

# =============================================================================
# Shared sampling parameters (used in both phases)
# =============================================================================

SETTLE_S          = 300.0   # wait after MFC switch before first reading [s]
N_SAMPLES         = 10      # pressure readings per setpoint
SAMPLE_INTERVAL_S = 60.0    # interval between readings [s]
REJECT_STD_PSI    = 0.5     # discard a point if P_std exceeds this [psi]

# MFC sanity check (matches the BO controller threshold)
# If any active channel reads below this fraction of its commanded setpoint,
# the script raises RuntimeError and enters shutdown_mode.
MFC_SANITY_MIN_FRACTION = 0.5   # 50 % of commanded %FS

# Zero-flow baseline (Phase 0): all MFCs are set to zero first
BASELINE_SETTLE_S = 120.0   # wait after setting all MFCs to zero [s]
N_BASELINE      = 5         # readings
BASELINE_INTV_S = 30.0      # interval [s]

# =============================================================================
# Controller constants (must match the BO controller)
# =============================================================================

FS_SCCM = FULL_SCALE_SCCM   # MFC full scale [SCCM], from mfc_control.py; 1 %FS = 5 SCCM

FURNACE_BAND_C        = 2.0
FURNACE_STABLE_S      = 60.0
FURNACE_TIMEOUT_S     = 7200.0
FURNACE_POLL_S        = 2.0
FURNACE_PRINT_EVERY_S = 60.0

SHUTDOWN_FURNACE_C  = 20.0
SHUTDOWN_N2_SCCM    = 100.0   # N2 flow in Shutdown Mode [SCCM]
PURGE_N2_SCCM       = 200.0   # N2 purge flow during the furnace ramp [SCCM]
SHUTDOWN_N2_PERCENT = 100.0 * SHUTDOWN_N2_SCCM / FS_SCCM
PURGE_N2            = 100.0 * PURGE_N2_SCCM / FS_SCCM
N2_ZERO_EPS         = 1e-6    # N2 below this %FS -> Nitrogen-close valve state (as in the controllers)

# Shared by ALL CHLOE controllers and this script, so two programs can never
# drive the same hardware at the same time.
LOCK_PATH = Path(r"C:\Scripts\LabVIEW control\.Controller.lock")

P_ATM_PSIA = 14.696   # downstream (atmospheric) reference pressure [psia]

# =============================================================================
# Output file paths (relative paths are resolved from the script's directory)
# =============================================================================

PROCESSED_DIR = Path(r"\\192.168.253.2\Processed-Files")
OUTPUT_JSON = PROCESSED_DIR / "ergun_fit.json"
OUTPUT_CSV  = PROCESSED_DIR / "ergun_calibration_results.csv"

# =============================================================================
# Logging
# =============================================================================

PID = os.getpid()

def log(msg: str) -> None:
    ts   = datetime.now().isoformat(sep=" ", timespec="seconds")
    text = f"[pid={PID}],{ts}: {msg}"
    try:
        print(text, flush=True)
    except UnicodeEncodeError:
        print(text.encode("ascii", errors="replace").decode("ascii"), flush=True)

def acquire_process_lock(lock_path: Path):
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    lock_f = open(lock_path, "w")
    try:
        msvcrt.locking(lock_f.fileno(), msvcrt.LK_NBLCK, 1)
    except OSError:
        lock_f.close()
        raise RuntimeError("Another controller instance is already running")
    return lock_f

def release_process_lock(lock_f) -> None:
    if not lock_f:
        return
    try:
        lock_f.seek(0)
        msvcrt.locking(lock_f.fileno(), msvcrt.LK_UNLCK, 1)
    except Exception:
        pass
    try:
        lock_f.close()
    except Exception:
        pass

# =============================================================================
# Composition validation
# =============================================================================

def validated_x_N2(x_H2: float, x_but: float, label: str = "") -> float:
    """
    Derive x_N2 = 1 - x_H2 - x_but and validate physical feasibility.
    Raises ValueError if x_N2 < -1e-6 (over-specified composition).
    A tiny floating-point residual in (-1e-6, 0] is clamped to 0.
    """
    x_N2 = 1.0 - x_H2 - x_but
    if x_N2 < -1e-6:
        tag = f" [{label}]" if label else ""
        raise ValueError(
            f"Invalid composition{tag}: x_H2 + x_but = {x_H2 + x_but:.6f} > 1  "
            f"(x_H2={x_H2:.6f}, x_but={x_but:.6f}, implied x_N2={x_N2:.6f})"
        )
    return max(0.0, x_N2)

# =============================================================================
# Gas physical-property functions
# =============================================================================

_MW = {"H2": 2.016, "N2": 28.014, "C4H10": 58.122}   # molecular weights [g/mol]

# Sutherland parameters: (mu_ref [Pa*s], T_ref [K], S [K])
_SUTH = {
    "H2":    (8.411e-6, 273.15,  97.0),
    "N2":    (1.663e-5, 273.15, 107.0),
    "C4H10": (9.35e-6,  293.15, 377.0),
}

R_GAS = 8.314   # J mol^-1 K^-1


def _sutherland(T_C: float, species: str) -> float:
    """Pure-component dynamic viscosity [Pa*s] at T_C degC (Sutherland's law)."""
    mu_ref, T_ref, S = _SUTH[species]
    T_K = T_C + 273.15
    return mu_ref * (T_K / T_ref) ** 1.5 * (T_ref + S) / (T_K + S)


def wilke_viscosity(T_C: float, x_H2: float, x_N2: float, x_but: float) -> float:
    """
    Mixture dynamic viscosity [Pa*s] at T_C degC via Wilke's mixing rule.

    phi_ij = [1 + (mu_i/mu_j)^0.5 * (M_j/M_i)^0.25]^2 / sqrt(8*(1 + M_i/M_j))
    mu_mix = sum_i  x_i * mu_i / sum_j (x_j * phi_ij)
    """
    keys = ["H2", "N2", "C4H10"]
    x  = [x_H2, x_N2, x_but]
    mu = [_sutherland(T_C, k) for k in keys]
    M  = [_MW[k] for k in keys]
    n  = len(keys)

    phi = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            phi[i, j] = (
                (1.0 + (mu[i] / mu[j]) ** 0.5 * (M[j] / M[i]) ** 0.25) ** 2
                / (8.0 * (1.0 + M[i] / M[j])) ** 0.5
            )

    mu_mix = 0.0
    for i in range(n):
        denom = sum(x[j] * phi[i, j] for j in range(n))
        if denom > 0.0:
            mu_mix += x[i] * mu[i] / denom
    return mu_mix


def gas_density(T_C: float, P_psia: float,
                x_H2: float, x_N2: float, x_but: float) -> float:
    """Ideal-gas mixture density [kg/m^3] at T_C degC and P_psia psia."""
    T_K   = T_C + 273.15
    P_Pa  = P_psia * 6894.76
    M_mix = (x_H2 * _MW["H2"] + x_N2 * _MW["N2"] + x_but * _MW["C4H10"]) * 1e-3
    return P_Pa * M_mix / (R_GAS * T_K)


def actual_vol_flow_cm3s(F_sccm: float, T_C: float, P_psia: float) -> float:
    """
    Convert F_sccm [standard cm^3/min, 0 degC, 1 atm] to actual volumetric
    flow [cm^3/s] at T_C degC and upstream pressure P_psia psia.
    """
    T_K  = T_C + 273.15
    P_Pa = P_psia * 6894.76
    return (F_sccm / 60.0) * (T_K / 273.15) * (101_325.0 / P_Pa)

# =============================================================================
# Ergun model: feature extraction, fitting, iterative prediction
# =============================================================================

def _ergun_features(T_C: float, P_psia: float,
                    x_H2: float, x_N2: float, x_but: float,
                    F_sccm: float) -> tuple[float, float]:
    """
    Regression features for one operating point at upstream pressure P_psia:

        feat1 = mu_mix  [Pa*s]    * F_vol [cm^3/s]
        feat2 = rho_mix [kg/m^3]  * F_vol^2 [cm^6/s^2]

    alpha and beta absorb the implicit units; the only requirement is that the
    same function is used for both training and prediction.
    """
    F_vol = actual_vol_flow_cm3s(F_sccm, T_C, P_psia)
    mu    = wilke_viscosity(T_C, x_H2, x_N2, x_but)
    rho   = gas_density(T_C, P_psia, x_H2, x_N2, x_but)
    return mu * F_vol, rho * F_vol ** 2


def fit_ergun_model(records: list[dict]) -> tuple[float, float]:
    """
    Fit (alpha, beta) by non-negative least squares on calibration records.

    Required record keys: T_C, x_H2, x_N2, x_but, F_sccm,
                          P_mean_psia, P_baseline_psia.
    dP is baseline-corrected: dP = P_mean - P_baseline.

    Returns (alpha, beta).
    """
    X_rows, y_rows = [], []
    for r in records:
        f1, f2 = _ergun_features(r["T_C"], r["P_mean_psia"],
                                  r["x_H2"], r["x_N2"], r["x_but"],
                                  r["F_sccm"])
        dP_Pa = (r["P_mean_psia"] - r["P_baseline_psia"]) * 6894.76
        X_rows.append([f1, f2])
        y_rows.append(dP_Pa)

    coeffs, _ = nnls(np.array(X_rows), np.array(y_rows))
    return float(coeffs[0]), float(coeffs[1])


def ergun_predict_dP_psi(alpha: float, beta: float,
                         T_C: float,
                         x_H2: float, x_N2: float, x_but: float,
                         F_sccm: float,
                         tol_psi: float = 1e-4,
                         max_iter: int = 60) -> float:
    """
    Predict gauge pressure drop [psi] by iterating to convergence.
    rho and F_vol both depend on upstream pressure, so a fixed-point
    iteration is needed.  Converges in < 10 steps for typical conditions.

    Initial guess: dP = 0 (P_upstream = P_atm).
    """
    P_up   = P_ATM_PSIA
    dP_psi = 0.0

    for _ in range(max_iter):
        f1, f2  = _ergun_features(T_C, P_up, x_H2, x_N2, x_but, F_sccm)
        dP_Pa   = alpha * f1 + beta * f2
        dP_psi  = dP_Pa / 6894.76
        P_new   = P_ATM_PSIA + dP_psi
        if abs(P_new - P_up) < tol_psi:
            break
        P_up = P_new

    return dP_psi

# =============================================================================
# Hardware helpers (same driver modules as the controllers)
# =============================================================================

def read_mfc_actual_flows(mfc) -> dict:
    """Read all four Aalborg MFC actual flows (% of full scale) directly from the SDPROC.
    Returns dict with keys H2, N2, but, CH4."""
    flows = mfc.read()
    log(f"[MFC READ] H2={flows['H2']:.3f}%  N2={flows['N2']:.3f}%  "
        f"but={flows['but']:.3f}%  CH4={flows['CH4']:.3f}%")
    return flows


def enforce_actual_flow_sanity(
    commanded_pct: dict,
    actual_pct: dict,
    *,
    min_fraction: float = MFC_SANITY_MIN_FRACTION,
    channels: tuple = ("H2", "N2", "but"),
) -> None:
    """Raise RuntimeError if any active MFC reads below min_fraction of its setpoint.

    Channels commanded at or near zero are skipped (intentionally off).
    A RuntimeError propagates to main()'s except block, which calls shutdown_mode.
    """
    eps = 1e-9
    for ch in channels:
        cmd = float(commanded_pct.get(ch, 0.0))
        act = float(actual_pct.get(ch, 0.0))
        if cmd <= eps:
            continue                          # channel intentionally off
        threshold = min_fraction * cmd
        if act < threshold:
            raise RuntimeError(
                f"[MFC SANITY] {ch}: commanded={cmd:.3f}%FS  "
                f"actual={act:.3f}%FS  threshold={threshold:.3f}%FS -- "
                f"flow too low, entering shutdown"
            )


def set_furnace_sv(furnace, T_C: float) -> None:
    """Set furnace SV directly through the Love 16B Modbus controller (read-back verified)."""
    furnace.set_setpoint(T_C, verify=True)
    log(f"[Furnace] SV -> {T_C:.1f} degC")


def wait_for_furnace_at_T(furnace, target_T: float) -> None:
    """Block until furnace PV is within +/-FURNACE_BAND_C of target for FURNACE_STABLE_S."""
    t_start    = time.time()
    t_in_band  = None
    last_print = 0.0
    log(f"[Furnace] Waiting for PV = {target_T:.1f} degC "
        f"(+/-{FURNACE_BAND_C} degC for {FURNACE_STABLE_S:.0f} s, "
        f"timeout {FURNACE_TIMEOUT_S:.0f} s)")
    while True:
        now = time.time()
        if now - t_start > FURNACE_TIMEOUT_S:
            raise RuntimeError(
                f"Furnace stabilisation timeout after {FURNACE_TIMEOUT_S:.0f} s "
                f"(target {target_T:.1f} degC)"
            )
        pv = furnace.read_temperature()
        within = abs(pv - target_T) <= FURNACE_BAND_C

        if within:
            if t_in_band is None:
                t_in_band = now
            if now - t_in_band >= FURNACE_STABLE_S:
                log(f"[Furnace] Stable at {pv:.1f} degC [OK]")
                return
        else:
            t_in_band = None
            if now - last_print >= FURNACE_PRINT_EVERY_S:
                log(f"[Furnace] PV={pv:.1f} degC  target={target_T:.1f} degC  "
                    f"err={pv - target_T:+.1f} degC")
                last_print = now

        time.sleep(FURNACE_POLL_S)


def set_mfc_setpoints(mfc, H2: float, N2: float, but: float, CH4: float = 0.0) -> None:
    """Set all four Aalborg MFC setpoints (% of full scale) through the SDPROC."""
    mfc.set_setpoints(H2=H2, N2=N2, but=but, CH4=CH4)
    log(f"[MFCs] H2={H2:.3f}  N2={N2:.3f}  But={but:.3f}  CH4={CH4:.3f}  (%FS)")


def set_flow_valves(valves, N2_pct: float) -> None:
    """Valve state for a flowing condition, with the same rule as the controllers:
    Nitrogen-close state if the N2 setpoint is zero, otherwise OpenValves state."""
    if abs(N2_pct) < N2_ZERO_EPS:
        valves.n2_valve_close()
        log("[Valves] Nitrogen-close state (N2 setpoint is zero)")
    else:
        valves.open_valves()
        log("[Valves] OpenValves state")


def _read_one_pressure(pressure) -> float:
    """
    Read the pressure transmitter once and return psia.
    Raises on failure (callers decide how to handle individual sample errors).
    """
    return float(pressure.read_psig()) + 14.7   # psig -> psia


def take_pressure_samples(vi,
                           n_samples: int,
                           interval_s: float,
                           label: str = "") -> dict:
    """
    Take n_samples consecutive pressure readings separated by interval_s seconds.

    Returns a dict:
        readings   -- list of accepted psia values
        P_mean     -- mean  [psia]
        P_median   -- median [psia]
        P_std      -- sample std-dev [psia]
        n_accepted -- number of successful reads
        n_failed   -- number of failed read attempts

    Raises RuntimeError if fewer than 2 readings succeed.
    """
    readings = []
    n_failed = 0
    tag = f"[{label}] " if label else ""

    for k in range(n_samples):
        try:
            p = _read_one_pressure(vi)
            readings.append(p)
            log(f"  {tag}sample {k+1}/{n_samples}: {p:.4f} psia")
        except Exception as e:
            n_failed += 1
            log(f"  {tag}sample {k+1}/{n_samples}: READ FAILED -- {e!r}")

        if k < n_samples - 1:
            time.sleep(interval_s)

    if len(readings) < 2:
        raise RuntimeError(
            f"{tag}Too few successful readings ({len(readings)}/{n_samples})."
        )

    arr    = np.array(readings)
    result = {
        "readings":   readings,
        "P_mean":     float(arr.mean()),
        "P_median":   float(median(readings)),
        "P_std":      float(arr.std(ddof=1)),
        "n_accepted": len(readings),
        "n_failed":   n_failed,
    }
    log(f"  {tag}mean={result['P_mean']:.4f}  median={result['P_median']:.4f}  "
        f"std={result['P_std']:.4f}  n={len(readings)}/{n_samples}  [psia]")
    return result


def shutdown_mode(furnace, mfc, valves, reason: str = "") -> None:
    """
    Shutdown Mode (same as the controllers): valves to the Close-Valves-other-than-N2
    state, H2 / n-butane / CH4 to zero and N2 to SHUTDOWN_N2_SCCM, furnace SV to
    SHUTDOWN_FURNACE_C. Each step is attempted even if an earlier one fails.
    """
    log(f"[SHUTDOWN] Entering shutdown mode.  Reason: {reason or '(none given)'}")
    steps = [
        ("close non-N2 valves",
         lambda: valves.close_all_valves_other_than_n2()),
        ("set MFCs to N2-only",
         lambda: set_mfc_setpoints(mfc, H2=0.0,
                                   N2=SHUTDOWN_N2_PERCENT, but=0.0, CH4=0.0)),
        (f"set furnace SV -> {SHUTDOWN_FURNACE_C:.0f} degC",
         lambda: set_furnace_sv(furnace, SHUTDOWN_FURNACE_C)),
    ]
    for label, fn in steps:
        try:
            fn()
        except Exception as e:
            log(f"[SHUTDOWN] WARNING -- {label} failed: {e!r}  (continuing)")

# =============================================================================
# Reporting helpers
# =============================================================================

def _regression_stats(dp_meas: np.ndarray,
                      dp_pred: np.ndarray) -> tuple[float, float]:
    """Return (R^2, RMSE [psi]) for arrays of measured and predicted dP values."""
    ss_res = float(np.sum((dp_meas - dp_pred) ** 2))
    ss_tot = float(np.sum((dp_meas - dp_meas.mean()) ** 2))
    r2   = (1.0 - ss_res / ss_tot) if ss_tot > 1e-12 else float("nan")
    rmse = float(np.sqrt(ss_res / len(dp_meas)))
    return r2, rmse

# =============================================================================
# =============================================================================
# CSV output
# =============================================================================

def write_results_csv(fit_result, csv_path):
    """Write all calibration and verification results to a CSV file.

    The CSV has three sections separated by blank rows:
      1. Metadata / fit summary (key -> value rows)
      2. Phase 1 calibration records (one row per accepted flow point)
      3. Phase 2 verification records (one row per accepted verify point)

    Rejected points from each phase are appended as a sub-table after
    the accepted rows for that phase.

    Columns for data sections (identical for both phases):
        phase, point_idx, F_sccm, T_C, x_H2, x_N2, x_but,
        P_mean_psia, P_median_psia, P_std_psi, P_baseline_psia,
        dP_meas_psi, dP_pred_psi, resid_psi, n_accepted, n_failed
    """
    alpha  = fit_result["alpha"]
    beta   = fit_result["beta"]
    P_base = fit_result["P_baseline_psia"]

    data_cols = [
        "phase", "point_idx", "F_sccm", "T_C",
        "x_H2", "x_N2", "x_but",
        "P_mean_psia", "P_median_psia", "P_std_psi", "P_baseline_psia",
        "dP_meas_psi", "dP_pred_psi", "resid_psi",
        "n_accepted", "n_failed",
    ]

    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)

        # ------------------------------------------------------------------
        # Section 1 -- Metadata / fit summary
        # ------------------------------------------------------------------
        w.writerow(["## Ergun Pressure-Drop Calibration -- Fit Summary"])
        for key, val in [
            ("fitted_at",          fit_result["fitted_at"]),
            ("alpha",              fit_result["alpha"]),
            ("beta",               fit_result["beta"]),
            ("feat_corr",          fit_result["feat_corr"]),
            ("calib_r2",           fit_result["calib_r2"]),
            ("calib_rmse_psi",     fit_result["calib_rmse_psi"]),
            ("verify_r2",          fit_result["verify_r2"]),
            ("verify_rmse_psi",    fit_result["verify_rmse_psi"]),
            ("P_baseline_psia",    fit_result["P_baseline_psia"]),
            ("P_baseline_std_psi", fit_result["P_baseline_std_psi"]),
            ("calib_T_C",          fit_result["calib_T_C"]),
            ("calib_x_H2",         fit_result["calib_x_H2"]),
            ("calib_x_N2",         fit_result["calib_x_N2"]),
            ("calib_x_but",        fit_result["calib_x_but"]),
            ("verify_flow_sccm",   fit_result["verify_flow_sccm"]),
            ("P_atm_psia",         fit_result["P_atm_psia"]),
            ("FS_SCCM",            fit_result["FS_SCCM"]),
        ]:
            w.writerow([key, val])
        w.writerow([])

        # ------------------------------------------------------------------
        # Section 2 -- Phase 1 calibration records
        # ------------------------------------------------------------------
        w.writerow(["## Phase 1 -- Calibration Records (flow sweep, "
                    "fixed T and composition)"])
        w.writerow(data_cols)
        for r in fit_result["calib_records"]:
            dP_meas = r["P_mean_psia"] - P_base
            dP_pred = ergun_predict_dP_psi(
                alpha, beta,
                r["T_C"], r["x_H2"], r["x_N2"], r["x_but"], r["F_sccm"],
            )
            resid = dP_pred - dP_meas
            w.writerow([
                "calib",
                r["point_idx"], r["F_sccm"], r["T_C"],
                r["x_H2"], r["x_N2"], r["x_but"],
                r["P_mean_psia"], r["P_median_psia"], r["P_std_psi"],
                r["P_baseline_psia"],
                round(dP_meas, 6), round(dP_pred, 6), round(resid, 6),
                r["n_accepted"], r["n_failed"],
            ])

        if fit_result.get("calib_rejected"):
            w.writerow([])
            w.writerow(["## Phase 1 -- Rejected Points"])
            w.writerow(["F_sccm", "reason", "P_std_psi"])
            for r in fit_result["calib_rejected"]:
                w.writerow([
                    r.get("F_sccm", ""),
                    r.get("reason", ""),
                    r.get("P_std", ""),
                ])
        w.writerow([])

        # ------------------------------------------------------------------
        # Section 3 -- Phase 2 verification records
        # ------------------------------------------------------------------
        w.writerow(["## Phase 2 -- Verification Records (varied T and "
                    "composition, fixed flow)"])
        w.writerow(data_cols)
        for r in fit_result["verify_records"]:
            w.writerow([
                "verify",
                r["point_idx"], r["F_sccm"], r["T_C"],
                r["x_H2"], r["x_N2"], r["x_but"],
                r["P_mean_psia"], r["P_median_psia"], r["P_std_psi"],
                r["P_baseline_psia"],
                round(r["dP_meas_psi"], 6),
                round(r["dP_pred_psi"], 6),
                round(r["resid_psi"], 6),
                r["n_accepted"], r["n_failed"],
            ])

        if fit_result.get("verify_rejected"):
            w.writerow([])
            w.writerow(["## Phase 2 -- Rejected Points"])
            w.writerow(["point_idx", "T_C", "reason", "P_std_psi"])
            for r in fit_result["verify_rejected"]:
                w.writerow([
                    r.get("point_idx", ""),
                    r.get("T_C", ""),
                    r.get("reason", ""),
                    r.get("P_std", ""),
                ])


# =============================================================================
# Main workflow
# =============================================================================

def main() -> None:
    log("=" * 70)
    log("ergun_pressure_calibration.py -- starting")
    log("=" * 70)

    # Validate compositions before touching any hardware.
    calib_x_N2 = validated_x_N2(CALIB_X_H2, CALIB_X_BUT, label="calibration")
    verify_compositions = []
    for k, (T, xH2, xbut) in enumerate(VERIFY_POINTS):
        xN2 = validated_x_N2(xH2, xbut, label=f"verify point {k+1}")
        verify_compositions.append(xN2)

    log(f"Phase 1 calibration condition:")
    log(f"  T = {CALIB_T_C:.1f} degC   x_H2={CALIB_X_H2:.4f}  "
        f"x_N2={calib_x_N2:.4f}  x_but={CALIB_X_BUT:.4f}")
    log(f"  Flow sweep: {FLOW_RATES_SCCM} SCCM")
    log(f"Phase 2 verification: {len(VERIFY_POINTS)} points at "
        f"{VERIFY_FLOW_SCCM:.0f} SCCM")
    log(f"Sampling: {N_SAMPLES} reads x {SAMPLE_INTERVAL_S:.0f} s "
        f"after {SETTLE_S:.0f} s settle  |  reject if P_std > {REJECT_STD_PSI} psi")

    lock_f = acquire_process_lock(LOCK_PATH)
    furnace = FurnaceController(logger=log)
    mfc = MFCController(logger=log, verify=False)
    valves = ValveController(logger=log)
    pressure = PressureController(logger=log)
    try:
        pressure.open()
        log("[Init] Direct NI-9203 pressure acquisition established")
        valves.open()
        log("[Init] Direct NI-DAQmx valve control established (all relays de-energized)")
        furnace.open()
        log("[Init] Direct furnace Modbus connection established")
        mfc.open()
        log("[Init] Direct MFC serial connection established")

        # ====================================================================
        # Phase 0 -- Zero-flow baseline
        # ====================================================================
        log(f"\n{'=' * 70}")
        log(f"Phase 0: Zero-flow baseline  "
            f"({N_BASELINE} reads, {BASELINE_INTV_S:.0f} s intervals)")
        set_mfc_setpoints(mfc, H2=0.0, N2=0.0, but=0.0, CH4=0.0)
        log(f"  All MFCs set to zero. Settling {BASELINE_SETTLE_S:.0f} s ...")
        time.sleep(BASELINE_SETTLE_S)

        baseline = take_pressure_samples(pressure,
                                         n_samples=N_BASELINE,
                                         interval_s=BASELINE_INTV_S,
                                         label="baseline")
        P_baseline = baseline["P_mean"]
        offset_psi = P_baseline - P_ATM_PSIA
        log(f"  P_baseline = {P_baseline:.4f} psia  "
            f"(transducer offset vs P_atm = {offset_psi:+.4f} psi)")
        if abs(offset_psi) > 1.0:
            log("  [WARN] Transducer offset > 1 psi -- check sensor calibration.")

        # ====================================================================
        # Phase 1 -- Calibration flow sweep
        # ====================================================================
        log(f"\n{'=' * 70}")
        log(f"Phase 1: Calibration flow sweep at "
            f"T={CALIB_T_C:.1f} degC, x_H2={CALIB_X_H2:.3f}, "
            f"x_but={CALIB_X_BUT:.3f}")

        # Ramp furnace under N2 purge
        valves.n2_valve_open_purge()
        set_mfc_setpoints(mfc, H2=0.0, N2=PURGE_N2, but=0.0)
        set_furnace_sv(furnace, CALIB_T_C)
        wait_for_furnace_at_T(furnace, CALIB_T_C)

        calib_records = []
        calib_rejected = []

        for i, F_sccm in enumerate(sorted(FLOW_RATES_SCCM)):
            pct     = F_sccm / FS_SCCM * 100.0
            H2_pct  = CALIB_X_H2  * pct
            but_pct = CALIB_X_BUT * pct
            N2_pct  = calib_x_N2  * pct

            log(f"\n" + "-" * 70)
            log(f"[Calib {i+1}/{len(FLOW_RATES_SCCM)}]  "
                f"F = {F_sccm} SCCM ({pct:.1f} %FS)")
            log(f"  MFCs: H2={H2_pct:.3f}  N2={N2_pct:.3f}  But={but_pct:.3f}  (%FS)")

            set_mfc_setpoints(mfc, H2=H2_pct, N2=N2_pct, but=but_pct)
            set_flow_valves(valves, N2_pct)
            log(f"  Settling {SETTLE_S:.0f} s ...")
            time.sleep(SETTLE_S)

            # MFC sanity check -- actual readback must be >= 50 % of commanded.
            # RuntimeError here propagates to main()'s except -> shutdown_mode.
            commanded_pct = {"H2": H2_pct, "N2": N2_pct, "but": but_pct}
            actual_pct = read_mfc_actual_flows(mfc)
            log(f"  [MFC SANITY] "
                f"cmd H2={H2_pct:.3f}% act={actual_pct['H2']:.3f}%  "
                f"cmd N2={N2_pct:.3f}% act={actual_pct['N2']:.3f}%  "
                f"cmd but={but_pct:.3f}% act={actual_pct['but']:.3f}%")
            enforce_actual_flow_sanity(commanded_pct, actual_pct)

            log(f"  Sampling ({N_SAMPLES} reads x {SAMPLE_INTERVAL_S:.0f} s)...")
            try:
                stats = take_pressure_samples(pressure,
                                              n_samples=N_SAMPLES,
                                              interval_s=SAMPLE_INTERVAL_S,
                                              label=f"calib F={F_sccm}")
            except RuntimeError as e:
                log(f"  [REJECT] Sampling failed: {e!r}")
                calib_rejected.append({"F_sccm": F_sccm, "reason": str(e)})
                continue

            if stats["P_std"] > REJECT_STD_PSI:
                reason = (f"P_std={stats['P_std']:.4f} psi "
                          f"> threshold {REJECT_STD_PSI} psi")
                log(f"  [REJECT] {reason}")
                calib_rejected.append({"F_sccm": F_sccm, "reason": reason,
                                        "P_std": stats["P_std"]})
                continue

            dP = stats["P_mean"] - P_baseline
            log(f"  dP (baseline-corrected) = {dP:.4f} psi  "
                f"(P_mean={stats['P_mean']:.4f} psia, std={stats['P_std']:.4f} psi)")

            calib_records.append({
                "point_idx":       i + 1,
                "F_sccm":          F_sccm,
                "T_C":             CALIB_T_C,
                "x_H2":            CALIB_X_H2,
                "x_N2":            calib_x_N2,
                "x_but":           CALIB_X_BUT,
                "P_mean_psia":     stats["P_mean"],
                "P_median_psia":   stats["P_median"],
                "P_std_psi":       stats["P_std"],
                "P_baseline_psia": P_baseline,
                "n_accepted":      stats["n_accepted"],
                "n_failed":        stats["n_failed"],
                "readings_psia":   stats["readings"],
            })

        if calib_rejected:
            log(f"\n  {len(calib_rejected)} calibration point(s) rejected:")
            for r in calib_rejected:
                log(f"    F={r['F_sccm']} SCCM -- {r['reason']}")

        if len(calib_records) < 3:
            log(f"\n[FIT] Only {len(calib_records)} accepted calibration point(s) "
                f"-- need at least 3.  Aborting.")
            shutdown_mode(furnace, mfc, valves, reason="insufficient calibration points")
            return

        # -- Fit -------------------------------------------------------------
        log("\n" + "=" * 70)
        log(f"Fitting Ergun model to {len(calib_records)} calibration points ...")
        alpha, beta = fit_ergun_model(calib_records)
        log(f"  alpha = {alpha:.6e}   (viscous,  linear in F_vol)")
        log(f"  beta  = {beta:.6e}   (inertial, quadratic in F_vol)")

        # Feature collinearity diagnostic
        feats  = [_ergun_features(r["T_C"], r["P_mean_psia"],
                                   r["x_H2"], r["x_N2"], r["x_but"], r["F_sccm"])
                  for r in calib_records]
        f1_arr = np.array([f[0] for f in feats])
        f2_arr = np.array([f[1] for f in feats])
        feat_corr = float(np.corrcoef(f1_arr, f2_arr)[0, 1])
        log(f"  Feature correlation: {feat_corr:.4f}")
        if abs(feat_corr) > 0.98:
            log("  [WARN] Features still highly correlated (>0.98).  "
                "Consider widening the flow range.")

        # Calibration residuals
        dp_calib_meas = np.array([r["P_mean_psia"] - r["P_baseline_psia"]
                                   for r in calib_records])
        dp_calib_pred = np.array([
            ergun_predict_dP_psi(alpha, beta, r["T_C"],
                                  r["x_H2"], r["x_N2"], r["x_but"], r["F_sccm"])
            for r in calib_records
        ])

        hdr1 = (f"{'Pt':>3}  {'F[SCCM]':>8}  "
                f"{'dP_meas[psi]':>13}  {'dP_pred[psi]':>13}  "
                f"{'Resid[psi]':>11}  {'P_std[psi]':>11}")
        log("\n" + "-" * len(hdr1))
        log("Phase 1 calibration fit residuals:")
        log(hdr1)
        log("-" * len(hdr1))
        for idx, r in enumerate(calib_records):
            log(f"{r['point_idx']:>3}  {r['F_sccm']:>8}  "
                f"{dp_calib_meas[idx]:>13.4f}  {dp_calib_pred[idx]:>13.4f}  "
                f"{dp_calib_pred[idx] - dp_calib_meas[idx]:>+11.4f}  "
                f"{r['P_std_psi']:>11.4f}")
        log("-" * len(hdr1))
        r2_calib, rmse_calib = _regression_stats(dp_calib_meas, dp_calib_pred)
        log(f"  Calibration R^2 = {r2_calib:.4f}   RMSE = {rmse_calib:.4f} psi")

        # ====================================================================
        # Phase 2 -- Verification at varied (T, composition)
        # ====================================================================
        log("\n" + "=" * 70)
        log(f"Phase 2: Verification at {len(VERIFY_POINTS)} (T, composition) "
            f"points  |  fixed flow = {VERIFY_FLOW_SCCM:.0f} SCCM")
        log("  alpha and beta are NOT refitted -- this tests generalisation.")

        verify_pct   = VERIFY_FLOW_SCCM / FS_SCCM * 100.0
        verify_order = sorted(range(len(VERIFY_POINTS)),
                              key=lambda k: VERIFY_POINTS[k][0])

        verify_records  = []
        verify_rejected = []

        for rank, k in enumerate(verify_order):
            T_C, x_H2, x_but = VERIFY_POINTS[k]
            x_N2 = verify_compositions[k]
            H2_pct  = x_H2  * verify_pct
            but_pct = x_but * verify_pct
            N2_pct  = x_N2  * verify_pct

            log("\n" + "-" * 70)
            log(f"[Verify {rank+1}/{len(VERIFY_POINTS)}]  "
                f"T={T_C:.2f} degC   x_H2={x_H2:.4f}  "
                f"x_N2={x_N2:.4f}  x_but={x_but:.4f}")
            log(f"  MFCs: H2={H2_pct:.3f}  N2={N2_pct:.3f}  "
                f"But={but_pct:.3f}  (%FS)  [{VERIFY_FLOW_SCCM:.0f} SCCM]")

            set_furnace_sv(furnace, T_C)
            wait_for_furnace_at_T(furnace, T_C)

            set_mfc_setpoints(mfc, H2=H2_pct, N2=N2_pct, but=but_pct)
            set_flow_valves(valves, N2_pct)
            log(f"  Settling {SETTLE_S:.0f} s ...")
            time.sleep(SETTLE_S)

            # MFC sanity check -- actual readback must be >= 50 % of commanded.
            # RuntimeError here propagates to main()'s except -> shutdown_mode.
            commanded_pct = {"H2": H2_pct, "N2": N2_pct, "but": but_pct}
            actual_pct = read_mfc_actual_flows(mfc)
            log(f"  [MFC SANITY] "
                f"cmd H2={H2_pct:.3f}% act={actual_pct['H2']:.3f}%  "
                f"cmd N2={N2_pct:.3f}% act={actual_pct['N2']:.3f}%  "
                f"cmd but={but_pct:.3f}% act={actual_pct['but']:.3f}%")
            enforce_actual_flow_sanity(commanded_pct, actual_pct)

            log(f"  Sampling ({N_SAMPLES} reads x {SAMPLE_INTERVAL_S:.0f} s)...")
            try:
                stats = take_pressure_samples(pressure,
                                              n_samples=N_SAMPLES,
                                              interval_s=SAMPLE_INTERVAL_S,
                                              label=f"verify T={T_C:.1f}")
            except RuntimeError as e:
                log(f"  [REJECT] Sampling failed: {e!r}")
                verify_rejected.append({"point_idx": k + 1, "T_C": T_C,
                                         "reason": str(e)})
                continue

            if stats["P_std"] > REJECT_STD_PSI:
                reason = (f"P_std={stats['P_std']:.4f} psi "
                          f"> threshold {REJECT_STD_PSI} psi")
                log(f"  [REJECT] {reason}")
                verify_rejected.append({"point_idx": k + 1, "T_C": T_C,
                                         "reason": reason,
                                         "P_std": stats["P_std"]})
                continue

            dP_meas = stats["P_mean"] - P_baseline
            dP_pred = ergun_predict_dP_psi(alpha, beta, T_C,
                                            x_H2, x_N2, x_but,
                                            VERIFY_FLOW_SCCM)
            resid = dP_pred - dP_meas
            log(f"  dP_meas={dP_meas:.4f} psi   dP_pred={dP_pred:.4f} psi   "
                f"resid={resid:+.4f} psi")

            verify_records.append({
                "point_idx":       k + 1,
                "T_C":             T_C,
                "x_H2":            x_H2,
                "x_N2":            x_N2,
                "x_but":           x_but,
                "F_sccm":          VERIFY_FLOW_SCCM,
                "P_mean_psia":     stats["P_mean"],
                "P_median_psia":   stats["P_median"],
                "P_std_psi":       stats["P_std"],
                "P_baseline_psia": P_baseline,
                "dP_meas_psi":     dP_meas,
                "dP_pred_psi":     dP_pred,
                "resid_psi":       resid,
                "n_accepted":      stats["n_accepted"],
                "n_failed":        stats["n_failed"],
            })

        if verify_records:
            hdr2 = (f"{'Pt':>3}  {'T[degC]':>8}  "
                    f"{'x_H2':>6}  {'x_N2':>6}  {'x_but':>6}  "
                    f"{'dP_meas[psi]':>13}  {'dP_pred[psi]':>13}  "
                    f"{'Resid[psi]':>11}  {'P_std[psi]':>11}")
            log("\n" + "-" * len(hdr2))
            log("Phase 2 verification residuals:")
            log(hdr2)
            log("-" * len(hdr2))
            for r in verify_records:
                log(f"{r['point_idx']:>3}  {r['T_C']:>8.2f}  "
                    f"{r['x_H2']:>6.4f}  {r['x_N2']:>6.4f}  {r['x_but']:>6.4f}  "
                    f"{r['dP_meas_psi']:>13.4f}  {r['dP_pred_psi']:>13.4f}  "
                    f"{r['dP_pred_psi'] - r['dP_meas_psi']:>+11.4f}  "
                    f"{r['P_std_psi']:>11.4f}")
            log("-" * len(hdr2))

            dp_v_meas = np.array([r["dP_meas_psi"] for r in verify_records])
            dp_v_pred = np.array([r["dP_pred_psi"] for r in verify_records])
            r2_verify, rmse_verify = _regression_stats(dp_v_meas, dp_v_pred)
            log(f"  Verification R^2 = {r2_verify:.4f}   RMSE = {rmse_verify:.4f} psi")

            if rmse_verify < 0.5:
                log("  [OK] RMSE < 0.5 psi -- gas-property functions capture "
                    "T/composition dependence well.")
            elif rmse_verify < 1.5:
                log("  [WARN] RMSE 0.5-1.5 psi -- model captures the trend but "
                    "has moderate T/composition error.  Use P_est with caution.")
            else:
                log("  [WARN] RMSE > 1.5 psi -- significant T/composition "
                    "generalisation error.  The Ergun model may need "
                    "condition-dependent correction before use in the BO controller.")
        else:
            log("  No accepted verification points -- cannot assess generalisation.")
            r2_verify   = float("nan")
            rmse_verify = float("nan")

        # ====================================================================
        # Save results
        # ====================================================================
        fit_result = {
            "description": (
                "Lumped Ergun fit: dP [Pa] = alpha*(mu_mix*F_vol) + beta*(rho_mix*F_vol^2). "
                "alpha and beta are geometric bed constants fitted by NNLS on a flow-rate "
                "sweep at fixed (T, composition).  T and composition dependence in "
                "predictions is handled analytically by the gas-property functions "
                "(Sutherland+Wilke for viscosity, ideal gas for density).  "
                "Phase 2 verification checks whether this analytical dependence holds."
            ),
            "alpha":              alpha,
            "beta":               beta,
            "feat_corr":          feat_corr,
            "calib_r2":           r2_calib,
            "calib_rmse_psi":     rmse_calib,
            "verify_r2":          r2_verify,
            "verify_rmse_psi":    rmse_verify,
            "P_baseline_psia":    P_baseline,
            "P_baseline_std_psi": baseline["P_std"],
            "calib_T_C":          CALIB_T_C,
            "calib_x_H2":         CALIB_X_H2,
            "calib_x_N2":         calib_x_N2,
            "calib_x_but":        CALIB_X_BUT,
            "verify_flow_sccm":   VERIFY_FLOW_SCCM,
            "P_atm_psia":         P_ATM_PSIA,
            "FS_SCCM":            FS_SCCM,
            "fitted_at":          datetime.now().isoformat(timespec="seconds"),
            "calib_records":      calib_records,
            "calib_rejected":     calib_rejected,
            "verify_records":     verify_records,
            "verify_rejected":    verify_rejected,
        }

        tmp_json = OUTPUT_JSON.with_suffix(OUTPUT_JSON.suffix + ".tmp")
        with tmp_json.open("w", encoding="utf-8") as fh:
            json.dump(fit_result, fh, indent=2)
        tmp_json.replace(OUTPUT_JSON)   # atomic: controller_bo.py never reads a partial fit
        log(f"\n[OUT] JSON saved  -> {OUTPUT_JSON.resolve()}")

        write_results_csv(fit_result, OUTPUT_CSV)
        log(f"[OUT] CSV saved   -> {OUTPUT_CSV.resolve()}")

        shutdown_mode(furnace, mfc, valves, reason="calibration complete")

    except Exception as exc:
        log(f"\n[ERROR] Unhandled exception: {exc!r}")
        shutdown_mode(furnace, mfc, valves, reason=f"exception: {exc!r}")
        exit_code = 1
    else:
        exit_code = 0
    finally:
        try:
            pressure.close()
        finally:
            try:
                valves.close()
            finally:
                try:
                    mfc.close()
                finally:
                    try:
                        furnace.close()
                    finally:
                        release_process_lock(lock_f)

    if exit_code:
        sys.exit(exit_code)
    log("\n" + "=" * 70)
    log("ergun_pressure_calibration.py -- complete.")
    log("=" * 70)


if __name__ == "__main__":
    main()