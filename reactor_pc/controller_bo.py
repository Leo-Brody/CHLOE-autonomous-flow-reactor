"""
controller_bo.py
================

Closed-loop Heterogeneous Learning and Optimization Experimentation (CHLOE):
Bayesian Optimization (BO) controller.

--------
OVERVIEW
--------
This controller script performs the following functionalities:
(1) Controls the reactor hardware directly from Python through four driver modules (furnace_control.py, mfc_control.py,
    valve_control.py, pressure_control.py), exactly as controller_fixed_conditions.py does.
(2) Reads system pressure upstream of the reactor bed (psig + 14.7 = psia) and the actual MFC flows before each GC trigger. If the
    actual H2, N2, or butane flow is less than 50% of its commanded setpoint, the controller raises an error and enters Shutdown Mode.
(3) Schedules GC measurement "triggers" by writing .json files to the shared "Job Files" directory, with the current condition
    (T, commanded and actual flows, pressure), condition ID, replicate number, run_id, session_id, and BO iteration/point. It sends
    one GC Standby trigger when the campaign has ended or if an error has occurred.
(4) Works with the ReportWatcher, which turns processed GC .json files into rows of GC_results.csv and writes the acknowledgement state
    file. An acknowledgement counts only if its session_id and run_id match this run and its timestamp is newer than the trigger.
(5) Runs a Gaussian-process BO campaign (scikit-optimize) that maximizes the mean ethane yield. Each proposed point is checked by
    check_bo_safety() before it is run. N2 is back-calculated so that H2 + n-butane + N2 = TOTAL_FLOW_SCCM. The GP search space is
    selected by BO_SEARCH_SPACE:
    - "partial_pressure": the GP works in (T_C, P_H2, P_but) [psia]. Partial pressures are converted to mole fractions with the Ergun
      pressure-drop fit in ERGUN_FIT_PATH (made by ergun_pressure_calibration.py). The controller stops at startup if the fit cannot
      be loaded.
    - "mole_fraction": the legacy GP space (T_C, x_H2, x_but). The Ergun fit is not used.
    The GP's predicted optimum is appended to BO_PREDICTIONS_CSV after every iteration.
(6) Sends itself into Shutdown Mode when the campaign is complete, or when any part of the workflow raises an exception. In Shutdown
    Mode the furnace SV is set to SHUTDOWN_FURNACE_C, all MFCs are set to zero except N2 at SHUTDOWN_N2_SCCM, and the valves are set
    to the Close-Valves-other-than-N2 state.

--------------------------------
HIGH-LEVEL EXPERIMENTAL WORKFLOW
--------------------------------
(1) Check the reference condition, BO_BOUNDS against BO_SAFETY_LIMITS, the fixed initialization points (BO_INIT_MODE = "fixed"),
    and the Ergun fit (BO_SEARCH_SPACE = "partial_pressure") before anything is opened. A failed check stops the script here.
(2) Acquire the process lock (shared with the other CHLOE controllers), write this run's session ID to _current_session.json, and
    open the pressure transmitter, the valves (all relays de-energized at startup), the furnace, and the MFCs. Take an initial
    pressure reading.
(3) Ramp the furnace under flowing N2 (PURGE_N2_SCCM, Nitrogen-open-purge valve state) to HYDROGEN_PRETREATMENT_TEMP, then run the
    H2 pre-treatment (Close-All-Valves-Other-Than-Hydrogen state) with up to GC_REPLICATES GC measurements.
(4) Visit the reference condition once before the first BO point.
(5) For each of BO_MAX_ITERATIONS points: propose a point (fixed or Sobol initialization points first, then GP-guided points), run
    it (CONDITION_HOLD_S hold, GC_REPLICATES GC measurements), read this session's GC_results.csv rows for the iteration, and give
    the mean ethane yield to the optimizer. If replicates are missing, the same point is run again, up to BO_MAX_ITERATION_ATTEMPTS
    times. The reference condition is revisited every BO_REFERENCE_EVERY_N points. BO_WALL_CLOCK_MAX_S stops the campaign early.
(6) Send the GC Standby trigger and enter Shutdown Mode.

On script exit, ValveController.close() applies the Close-Valves-other-than-N2 state again. If a valve write failed during the run, it
instead attempts to de-energize all relays (N2 included). Closing the MFC and furnace connections does NOT change their setpoints.

-----------------------
GC ACK FAILURE HANDLING
-----------------------
- "retry.flag" (drop a fresh trigger for the same condition/replicate) and "shutdown.flag" (Shutdown Mode now) dropped into the
  shared "Intervention" folder are acted on within about a second, both while waiting normally for an acknowledgement and during
  the extended wait.
- If no acknowledgement arrives within GC_ACK_TIMEOUT_S, a Telegram alert is sent and the controller waits up to
  GC_ACK_EXTENDED_MAX_S more. "extend.flag" pushes that deadline back. A late acknowledgement lets the campaign continue.
- These three flags are cleared whenever a new trigger is dropped, so a flag always refers to the current trigger.
- If nothing resolves the failure before the hard deadline, the controller enters Shutdown Mode.

--------------
PAUSE / RESUME
--------------
Dropping "pause.flag" into the Intervention folder halts the controller before the next BO point, leaving the reactor holding at its
current setpoints so the GC is free for other users. "resume.flag" continues the campaign; the optimizer state is unchanged.
PAUSE_MAX_S auto-resumes the campaign to bound catalyst aging. Note that time spent paused counts toward BO_WALL_CLOCK_MAX_S.

---------------------
IMPORTANT CONVENTIONS
---------------------
- User-entered flows (REFERENCE_CONDITION_SCCM and the *_SCCM constants) are in SCCM and are converted at startup to % of 500 SCCM
  full scale. BO_BOUNDS, BO_SAFETY_LIMITS, and BO_FIXED_INIT_POINTS use mole fractions of the TOTAL_FLOW_SCCM gas mix.
- Iteration results use only GC_results.csv rows with this run's session_id, ofat_stage "bayes_opt", and the iteration's bo_iter.
  Replicates are identified by the "_repNN" suffix of run_id; if a replicate was retried, the latest run_id wins.
- Valve helper functions are named after the legacy LabVIEW VIs they replace (e.g., OpenValves.vi -> open_valves()).

------------------------------------------------------
POSSIBLE TRIP-UPS THAT CAN OCCUR AND HOW TO AVOID THEM
------------------------------------------------------
- Make sure the PC has internet access for Telegram alerts, and that the direct LAN link to the GC-TCD PC is up for the shared folders.
- Make sure COM4 (furnace) and COM7 (MFCs) are not held by another process (SDPROC Control software, a serial terminal, or a
  standalone run of a driver module).
- Make sure no LabVIEW VI is running and no NI MAX test panel is ON for the valve lines or the pressure channel.
- Make sure both cDAQ chassis (cDAQ1 and cDAQ2) are connected and powered; ValveController requires both.
- In "partial_pressure" mode, make sure ergun_fit.json is from a calibration of the CURRENT packed bed at TOTAL_FLOW_SCCM.
- Make sure a Windows Update is not scheduled during the experiment.
"""

import os, time, json, msvcrt, csv, math
from datetime import datetime
from pathlib import Path

from skopt import Optimizer
from skopt.space import Real

from furnace_control import FurnaceController
from mfc_control import MFCController, FULL_SCALE_SCCM
from valve_control import ValveController
from pressure_control import PressureController


# -----------------------------------------------------------------------------
# Terminal Logging and Telegram Alert Notifications
# -----------------------------------------------------------------------------

PID = os.getpid() # Obtain the process ID of the current, actively running process.

def log(msg):
    ts = datetime.now().isoformat(sep=' ', timespec='seconds')
    text = f"[pid={PID}],{ts}: {msg}"
    try:
        print(text, flush=True)
    except UnicodeEncodeError:
        print(text.encode("ascii", errors="replace").decode("ascii"), flush=True)

def send_telegram_alert(body: str) -> None:
    """Best-effort Telegram notification. Never raises; failures are logged
    and the calling code continues. Uses stdlib urllib to avoid an external
    dependency on the lab PCs."""
    if not (TELEGRAM_BOT_TOKEN and TELEGRAM_CHAT_ID):
        log("[NOTIFY] Telegram not configured; skipping alert.")
        return
    try:
        import urllib.request, urllib.parse
        url  = f"{TELEGRAM_API_URL.rstrip('/')}/bot{TELEGRAM_BOT_TOKEN}/sendMessage"
        data = urllib.parse.urlencode({
            "chat_id": TELEGRAM_CHAT_ID, "text": body,
        }).encode("utf-8")
        with urllib.request.urlopen(url, data=data, timeout=10) as r:
            resp = json.loads(r.read().decode("utf-8"))
        if resp.get("ok"):
            log(f"[NOTIFY] Telegram sent (msg_id={resp['result']['message_id']})")
        else:
            log(f"[NOTIFY] Telegram returned not-ok: {resp}")
    except Exception as e:
        log(f"[NOTIFY] Telegram send failed (continuing without): {e!r}")

class GCRetryRequested(Exception):
    """Raised inside the GC scheduling loop when the operator drops retry.flag.
    Caught by the per-replicate loop, which then drops a NEW trigger with the
    same condition_id/replicate but a fresh run_id. Never propagates to main()."""
    pass

# -----------------------------------------------------------------------------
# Lock Path Helper Functions
# -----------------------------------------------------------------------------

# Shared by ALL CHLOE controllers (fixed-conditions, OFAT, BO), so two
# controllers can never drive the same hardware at the same time.
LOCK_PATH = Path(r"C:\Scripts\LabVIEW control\.Controller.lock")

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

# -----------------------------------------------------------------------------
# User-Configurable Paths
# -----------------------------------------------------------------------------

TRIGGER_DIR = Path(r"C:\Scripts\LabVIEW control\Job Files") # Folder where GC trigger .json files are sent
TRIGGER_DIR.mkdir(parents=True, exist_ok=True)

STANDBY_TRIGGER_DIR = Path(r"C:\Scripts\LabVIEW control\Standby Triggers") # Folder where "GC Standby" trigger .json files are sent
STANDBY_TRIGGER_DIR.mkdir(parents=True, exist_ok=True)

PROCESSED_DIR = Path(r"\\192.168.253.2\Processed-Files") # Folder where processed ChemStation reports are populated as .json files
WATCHER_STATE_PATH = PROCESSED_DIR / "_watcher_state.json" # ReportWatcher acknowledgement state file
RESULTS_CSV = PROCESSED_DIR / "GC_results.csv" # Results table written by the ReportWatcher
CURRENT_SESSION_ID_PATH = PROCESSED_DIR / "_current_session.json"

# -----------------------------------------------------------------------------
# Unit conversion for user-entered flows
# -----------------------------------------------------------------------------
# Users enter flows in SCCM. The MFC driver and the ReportWatcher work in % of
# full scale (FULL_SCALE_SCCM = 500 SCCM), so every user-entered flow below is
# converted ONCE, at import time, before any hardware is opened.

def sccm_to_mfc_percent(flow_sccm: float, name: str = "flow") -> float:
    """Convert a flow in SCCM to % of MFC full scale. Raises if out of range."""
    pct = 100.0 * float(flow_sccm) / FULL_SCALE_SCCM
    if not 0.0 <= pct <= 100.0:
        raise ValueError(
            f"{name} = {flow_sccm} SCCM is outside the MFC range "
            f"0-{FULL_SCALE_SCCM:.0f} SCCM"
        )
    return pct

def pct_to_sccm(pct: float) -> float:
    """Convert % of MFC full scale back to SCCM (for logging only)."""
    return float(pct) * FULL_SCALE_SCCM / 100.0

_POINT_FLOW_KEYS = {"H2_sccm": "H2", "but_sccm": "but", "CH4_sccm": "CH4"}

def point_sccm_to_percent(point: dict, label: str) -> dict:
    """Convert a {T_C, H2_sccm, but_sccm[, CH4_sccm]} point (flows in SCCM) to
    the {T_C, H2, but, CH4} % of full scale keys used internally. N2 is not
    given: it is back-calculated from TOTAL_FLOW_SCCM when a condition is built.
    Rejects missing or unknown keys."""
    unknown = set(point) - {"T_C"} - set(_POINT_FLOW_KEYS)
    missing = {"T_C", "H2_sccm", "but_sccm"} - set(point)
    if unknown or missing:
        raise KeyError(
            f"{label}: unknown keys {sorted(unknown)}, missing keys {sorted(missing)}. "
            f"Expected T_C, H2_sccm, but_sccm, and optionally CH4_sccm."
        )
    out = {"T_C": float(point["T_C"])}
    for key_sccm, key_pct in _POINT_FLOW_KEYS.items():
        out[key_pct] = sccm_to_mfc_percent(point.get(key_sccm, 0.0), f"{label} {key_sccm}")
    return out

# -----------------------------------------------------------------------------
# Adjustable Experimental Settings and Constants
# -----------------------------------------------------------------------------

# General Parameters
GC_ACK_TIMEOUT_S = 1800.0 # Time after a GC trigger before the extended wait starts if no processed JSON is returned.
ACK_TO_NEXT_TRIGGER_DELAY_S = 200.0 # Time between receipt of a GC acknowledgement and the next trigger.
GC_REPLICATES = 3 # GC triggers (replicates) per condition hold.
TOTAL_FLOW_SCCM = 200.0 # Fixed total flow; N2 is back-calculated so H2 + n-butane + N2 = TOTAL_FLOW_SCCM.
TOTAL_PERCENT = sccm_to_mfc_percent(TOTAL_FLOW_SCCM, "TOTAL_FLOW_SCCM")
PURGE_N2_SCCM = 200.0 # N2 purge flow during heat-up (SCCM)
PURGE_N2 = sccm_to_mfc_percent(PURGE_N2_SCCM, "PURGE_N2_SCCM")
N2_ZERO_EPS = 1e-6 # N2 MFC threshold needed to establish if N2 valves should be closed (risky to use 0.0).

# Condition hold timing (screening points and reference visits)
CONDITION_HOLD_S = 4500.0 # Hold time at each condition (s)
CONDITION_GC_DELAY_S = 300.0 # Wait after the flow change before the hold and the first GC trigger (s)

# Furnace Parameters
FURNACE_BAND_C = 2.0 # Temperature band in degrees C around SV that PV must fall in for FURNACE_STABLE_S before FURNACE_TIMEOUT_S expires.
FURNACE_STABLE_S = 60.0 # Time requirement for stabilization within FURNACE_BAND_C.
FURNACE_TIMEOUT_S = 7200.0 # Time allotted for stabilization to be reached.
FURNACE_POLL_S = 2.0 # Frequency of polling the furnace.
FURNACE_PRINT_EVERY_S = 60.0 # Frequency of furnace PV reading printed to terminals.

# Hydrogen Pre-treatment Parameters
HYDROGEN_PRETREATMENT_TEMP = 200.0 # Hydrogen pre-treatment temperature (degrees C)
HYDROGEN_PRETREATMENT_FLOW_SCCM = 200.0 # H2 pre-treatment flow (SCCM)
HYDROGEN_PRETREATMENT_FLOW = sccm_to_mfc_percent(HYDROGEN_PRETREATMENT_FLOW_SCCM, "HYDROGEN_PRETREATMENT_FLOW_SCCM")
HYDROGEN_PRETREATMENT_HOLD_S = 7200.0 # Hydrogen pre-treatment hold time (s)
HYDROGEN_PRETREATMENT_GC_DELAY_S = 300.0 # GC trigger delay (s)

# Shutdown Mode Parameters
SHUTDOWN_FURNACE_C = 20.0 # Shutdown mode furnace SV (degrees C)
SHUTDOWN_N2_SCCM = 100.0 # N2 flow in Shutdown Mode (SCCM)
SHUTDOWN_N2_PERCENT = sccm_to_mfc_percent(SHUTDOWN_N2_SCCM, "SHUTDOWN_N2_SCCM")

# Reference condition, revisited between OFAT stages / every BO_REFERENCE_EVERY_N
# BO points to track catalyst drift. Flows in SCCM; N2 makes up TOTAL_FLOW_SCCM.
REFERENCE_CONDITION_SCCM = {"T_C": 200.0, "H2_sccm": 190.0, "but_sccm": 10.0, "CH4_sccm": 0.0}
REFERENCE_CONDITION = point_sccm_to_percent(REFERENCE_CONDITION_SCCM, "REFERENCE_CONDITION_SCCM")

# -----------------------------------------------------------------------------
# Telegram + extended-wait configuration
# -----------------------------------------------------------------------------

# When the standard GC_ACK_TIMEOUT_S elapses, the controller sends a Telegram
# alert and enters an extended-wait mode rather than shutting down immediately.
# Set GC_ACK_EXTENDED_MAX_S = 0.0 to disable and restore the original
# fail-fast-and-shutdown behavior.
GC_ACK_EXTENDED_MAX_S  = 5400.0   # 1.5 hr beyond initial timeout
GC_ACK_EXTENDED_POLL_S = 30.0     # poll interval during extended wait
GC_ACK_REMINDER_S      = 1800.0   # repeat Telegram every 30 min if still waiting

# Operator intervention files.
INTERVENTION_DIR = PROCESSED_DIR / "Intervention"
INTERVENTION_DIR.mkdir(parents=True, exist_ok=True)

# -----------------------------------------------------------------------------
# Telegram alert credentials (user-defined; NOT stored in this file)
# -----------------------------------------------------------------------------
# Each user must create their own Telegram bot and chat ID. Do not commit a
# token to this file or to the repository: anyone with the token can control
# the bot. Setup steps are in the README (Configuration -> Telegram alerts).
#
# Before launching (PowerShell, applies to this terminal session only):
#   $env:CHLOE_TELEGRAM_BOT_TOKEN = "<your bot token>"
#   $env:CHLOE_TELEGRAM_CHAT_ID   = "<your chat id>"
# Optional: CHLOE_TELEGRAM_API_URL overrides the Telegram Bot API base URL.
#
# If the token or chat ID is not set, alerts are skipped and logged; the
# controller still runs, but cannot reach the operator.
TELEGRAM_BOT_TOKEN = os.environ.get("CHLOE_TELEGRAM_BOT_TOKEN", "").strip()
TELEGRAM_CHAT_ID   = os.environ.get("CHLOE_TELEGRAM_CHAT_ID", "").strip()
TELEGRAM_API_URL   = os.environ.get("CHLOE_TELEGRAM_API_URL", "https://api.telegram.org").strip()

# Pause/resume -- suspend the campaign at a condition boundary so the GC is
# free for other users, then resume seamlessly. The reactor is left holding
# at its current setpoints during the pause.
PAUSE_POLL_S     = 30.0        # how often to check for resume.flag
PAUSE_REMINDER_S = 1800.0      # Telegram reminder cadence while paused
PAUSE_MAX_S      = 6 * 3600    # hard cap on pause length; set 0.0 for truly indefinite

# -----------------------------------------------------------------------------
# Bayesian Optimization Experimental Design
# -----------------------------------------------------------------------------

# BO search space: T_C in degrees C; x_H2 and x_but as mole fractions of the gas mix
BO_BOUNDS = {
    "T_C":   (200.0, 225.0),     # furnace SV, degrees C
    "x_H2":  (0.50, 0.90),       # mole fraction of H2 in the gas mix
    "x_but": (0.05, 0.10),       # mole fraction of n-butane
}

# Hard safety rails. These are enforced IN ADDITION to BO_BOUNDS, at the last moment
# before a point is executed, and are NEVER relaxed by the optimizer. They must bracket
# (or be tighter than) BO_BOUNDS. If you want a forced N2 diluent floor for LEL margin,
# set min_x_N2 > 0 (e.g. 0.10 = 20 SCCM minimum N2 at TOTAL_FLOW_SCCM = 200).
BO_SAFETY_LIMITS = {
    "T_C_max":   225.0,
    "T_C_min":   100.0,
    "x_H2_max":   1.00,
    "x_but_max":  0.25,
    "min_x_N2":   0.00,    # set > 0 to force an N2 diluent floor
}

# Experimental Budget
BO_N_INITIAL         = 8         # Sobol warm-up points
BO_MAX_ITERATIONS    = 18        # total points, inclusive of warm-up
BO_REPLICATES        = GC_REPLICATES  # GC triggers per point (run_condition uses GC_REPLICATES)
BO_REFERENCE_EVERY_N = 5         # revisit REFERENCE_CONDITION every N BO points
BO_WALL_CLOCK_MAX_S  = 60 * 3600 # hard stop regardless of iteration count
BO_EARLY_STOP_TOL    = None      # set a float to enable EI-based early stop; default off

#Initialization Mode
# "sobol"  — let skopt generate the warm-up points via the Sobol sequence (default, fully automatic).
# "fixed"  — visit a pre-defined table of BO_N_INITIAL points instead of letting skopt choose. Use this to replicate a previous campaign's initialization for a controlled comparison
BO_INIT_MODE = "fixed"   # "sobol" | "fixed"

# Pre-defined initialization points [[T_C, x_H2, x_but], ...] visited when BO_INIT_MODE = "fixed".
# Must contain exactly BO_N_INITIAL rows. Each point is safety-checked at startup before any
# hardware action. Points below are the 8 Sobol points from the 05-16 BO campaign.
BO_FIXED_INIT_POINTS = [
    [210.252599, 0.79109, 0.096643],   # 05-16 iter 1
    [222.752599, 0.59109, 0.071643],   # 05-16 iter 2
    [204.002599, 0.89109, 0.084143],   # 05-16 iter 3
    [216.502599, 0.69109, 0.059143],   # 05-16 iter 4
    [219.627599, 0.54109, 0.077893],   # 05-16 iter 5
    [207.127599, 0.74109, 0.052893],   # 05-16 iter 6
    [200.877599, 0.84109, 0.065393],   # 05-16 iter 7
    [213.377599, 0.64109, 0.090393],   # 05-16 iter 8
]

# GC-outage recovery: total run_condition attempts per BO point (must be >= 1).
# On an incomplete iteration the SAME point is re-run; only after every attempt
# fails does the reactor escalate to a safe shutdown.
BO_MAX_ITERATION_ATTEMPTS = 2

# Acquisition config (skopt)
BO_ACQ_FUNC     = "gp_hedge"
BO_RANDOM_STATE = 42

# GP search space
# "partial_pressure" -- GP inputs are (T_C, P_H2, P_but) in psia, from the Ergun fit
#                       below. The controller stops at startup if the fit cannot be loaded.
# "mole_fraction"    -- legacy GP inputs (T_C, x_H2, x_but). The Ergun fit is not used.
BO_SEARCH_SPACE = "partial_pressure"   # "partial_pressure" | "mole_fraction"

# Predicted-optimum log (one row per BO iteration)
BO_PREDICTIONS_CSV   = PROCESSED_DIR / "GP_predicted_optimum.csv"
BO_PREDICTION_GRID_N = 25   # grid points per dimension for argmin-mean search

# ===========================================================================
# Ergun Pressure-Drop Model -- partial-pressure GP inputs
# ===========================================================================
# ergun_fit.json is written by ergun_pressure_calibration.py and holds the fitted
# alpha, beta (and P_atm_psia) of the most recent Ergun calibration. It is read
# only when BO_SEARCH_SPACE = "partial_pressure".
ERGUN_FIT_PATH  = PROCESSED_DIR / "ergun_fit.json"
ERGUN_FLOW_SCCM = TOTAL_FLOW_SCCM   # total flow used during the BO campaign [SCCM]


# -----------------------------------------------------------------------------
# Reference condition helper
# -----------------------------------------------------------------------------

def build_reference_condition(reference_point: dict, hold_s: float, gc_delay_s: float) -> dict:
    """Build the fixed reference condition revsited between OFAT stages."""
    cond = {
        "T": reference_point["T_C"],
        "H2": reference_point["H2"],
        "but": reference_point["but"],
        "CH4": reference_point.get("CH4", 0.0),
        "hold_s": hold_s,
        "gc_delay_s": gc_delay_s,
    }
    cond["N2"] = TOTAL_PERCENT - cond["H2"] - cond["but"]

    if cond["N2"] < 0:
        raise ValueError(f"Reference condition gives negative N2: {cond}")
    return cond

# -----------------------------------------------------------------------------
# Results Loading
# -----------------------------------------------------------------------------

def load_results_rows(*, attempts: int = 8, delay_s: float = 2.0):
    """Read the current GC results CSV as a list of dict rows.
    Retries on PermissionError / OSError because the watcher writes the same file
    from the GC PC and Windows can transiently block our read while it appends.
    """
    if not RESULTS_CSV.exists():
        return []
    last_err = None
    for attempt in range(1, attempts + 1):
        try:
            with RESULTS_CSV.open("r", newline="", encoding="utf-8") as f:
                return list(csv.DictReader(f))
        except (PermissionError, OSError) as e:
            last_err = e
            log(f"[CSV] read attempt {attempt}/{attempts} failed: {e!r}; "
                f"retrying in {delay_s:.1f}s")
            time.sleep(delay_s)
    raise RuntimeError(
        f"[CSV] read failed after {attempts} attempts ({attempts*delay_s:.0f}s total): "
        f"{last_err!r}"
    )

# -----------------------------------------------------------------------------
# Results Loading / BO summarization
# -----------------------------------------------------------------------------

def ensure_bo_predictions_csv(path: Path) -> None:
    """Create the BO-predictions CSV with header if it doesn't exist. No-op
    if the file is already present (we never rewrite headers on an existing
    file, mirroring the watcher's CSV behavior)."""
    if path.exists():
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        csv.writer(f).writerow([
            "session_id", "timestamp_local", "bo_iter", "n_observations",
            "gp_fitted", "search_space",
            "T_C_opt", "x_H2_opt", "x_but_opt",
            "P_up_opt_psia", "P_H2_opt_psia", "P_but_opt_psia",
            "predicted_yield", "predicted_yield_std",
            "best_observed_yield", "notes",
        ])

def append_bo_prediction_row(path: Path, row: dict) -> None:
    """Append one row to BO_PREDICTIONS_CSV. The file is opened, written,
    flushed, and closed per row so a crash never leaves a partial line and
    a stale network handle can't accumulate across iterations."""
    schema = [
        "session_id", "timestamp_local", "bo_iter", "n_observations",
        "gp_fitted", "search_space",
        "T_C_opt", "x_H2_opt", "x_but_opt",
        "P_up_opt_psia", "P_H2_opt_psia", "P_but_opt_psia",
        "predicted_yield", "predicted_yield_std",
        "best_observed_yield", "notes",
    ]
    with path.open("a", encoding="utf-8", newline="") as f:
        csv.writer(f).writerow([row.get(k, "") for k in schema])
        f.flush()

# ===========================================================================
# Ergun gas-property functions
# ===========================================================================

_SUTH = {                                   # Sutherland's Law constants for determining individual dynamic viscosities: [reference viscoity (Pa*s), reference temperature (K), Sutherland temperature (K)]
    "H2":    (8.411e-6, 273.15,  97.0),
    "N2":    (1.663e-5, 273.15, 107.0),
    "C4H10": (7.24e-6,  293.15, 377.0),
}
_MW = {"H2": 2.016, "N2": 28.014, "C4H10": 58.122}   # molecular weights g/mol
# NOTE: these _SUTH constants are kept from the controller that produced the existing BO data. They are not
# identical to the constants in ergun_pressure_calibration.py; reconcile both files before a new calibration.

def _ergun_sutherland(T_C, species):
    mu_ref, T_ref, S = _SUTH[species]
    T_K = T_C + 273.15
    return mu_ref * (T_K / T_ref) ** 1.5 * (T_ref + S) / (T_K + S)

def _ergun_wilke_viscosity(T_C, x_H2, x_N2, x_but):
    spp = ["H2", "N2", "C4H10"]
    xs  = [x_H2, x_N2, x_but]
    mus = [_ergun_sutherland(T_C, sp) for sp in spp]
    Ms  = [_MW[sp] for sp in spp]
    mu_mix = 0.0
    for i in range(3):
        denom = 0.0
        for j in range(3):
            phi = ((1 + (mus[i]/mus[j])**0.5 * (Ms[j]/Ms[i])**0.25)**2
                   / (8.0 * (1.0 + Ms[i]/Ms[j]))**0.5)
            denom += xs[j] * phi
        if denom > 0.0:
            mu_mix += xs[i] * mus[i] / denom
    return mu_mix

def _ergun_gas_density(T_C, P_psia, x_H2, x_N2, x_but):
    P_Pa = P_psia * 6894.76 #Convert from psia to Pa
    T_K  = T_C + 273.15
    M_mix_kg = (x_H2*_MW["H2"] + x_N2*_MW["N2"] + x_but*_MW["C4H10"]) / 1000.0
    return P_Pa * M_mix_kg / (8.314 * T_K)

def _ergun_actual_flow(F_sccm, T_C, P_psia):
    """STP-to-actual volumetric flow [cm^3/s]."""
    return (F_sccm / 60.0) * ((T_C + 273.15) / 273.15) * (101325.0 / (P_psia * 6894.76))

def ergun_predict_dP_psi(alpha, beta, T_C, x_H2, x_N2, x_but, F_sccm,
                          P_atm_psia=14.696, tol=1e-4, max_iter=60):
    """Predict pressure drop [psi] by fixed-point iteration (Ergun equation)."""
    P_up = P_atm_psia
    dP   = 0.0
    for _ in range(max_iter):
        F_v  = _ergun_actual_flow(F_sccm, T_C, P_up)
        mu   = _ergun_wilke_viscosity(T_C, x_H2, x_N2, x_but)
        rho  = _ergun_gas_density(T_C, P_up, x_H2, x_N2, x_but)
        dP   = (alpha * mu * F_v + beta * rho * F_v**2) / 6894.76
        P_new = P_atm_psia + dP
        if abs(P_new - P_up) < tol:
            break
        P_up = P_new
    return dP

def load_ergun_fit(path):
    """Load alpha, beta, P_atm from ergun_fit.json. Returns (alpha, beta, P_atm_psia)."""
    with open(path, encoding="utf-8") as fh:
        d = json.load(fh)
    return float(d["alpha"]), float(d["beta"]), float(d.get("P_atm_psia", 14.696))

def ergun_molfrac_to_pp(T_C, x_H2, x_but, alpha, beta, F_sccm, P_atm_psia=14.696):
    """Convert commanded mole fractions -> (P_up_psia, P_H2_psia, P_but_psia)."""
    x_N2 = max(0.0, 1.0 - x_H2 - x_but)
    dP   = ergun_predict_dP_psi(alpha, beta, T_C, x_H2, x_N2, x_but, F_sccm, P_atm_psia)
    P_up = P_atm_psia + dP
    return P_up, x_H2 * P_up, x_but * P_up

def ergun_pp_to_molfrac(T_C, P_H2_target, P_but_target, alpha, beta, F_sccm,
                         P_atm_psia=14.696, tol=1e-5, max_iter=40):
    """Inverse Ergun iteration: target partial pressures -> (x_H2, x_N2, x_but)."""
    P_up = P_atm_psia
    for _ in range(max_iter):
        x_H2  = P_H2_target  / P_up
        x_but = P_but_target / P_up
        x_N2  = max(0.0, 1.0 - x_H2 - x_but)
        dP    = ergun_predict_dP_psi(alpha, beta, T_C, x_H2, x_N2, x_but, F_sccm, P_atm_psia)
        P_new = P_atm_psia + dP
        if abs(P_new - P_up) < tol:
            P_up = P_new
            break
        P_up = P_new
    x_H2  = max(0.0, P_H2_target  / P_up)
    x_but = max(0.0, P_but_target / P_up)
    x_N2  = max(0.0, 1.0 - x_H2 - x_but)
    return x_H2, x_N2, x_but

def compute_pp_bounds(alpha, beta, F_sccm, P_atm_psia=14.696, margin=0.05):
    """Compute P_H2 and P_but optimizer bounds from the corners of BO_BOUNDS.
    Adds a fractional margin so GP candidates never clip hard against the wall."""
    import itertools
    P_H2_list, P_but_list = [], []
    for T in BO_BOUNDS["T_C"]:
        for xH2 in BO_BOUNDS["x_H2"]:
            for xb in BO_BOUNDS["x_but"]:
                xN2 = 1.0 - xH2 - xb
                if xN2 < -1e-9:
                    continue
                dP  = ergun_predict_dP_psi(alpha, beta, T, xH2, max(0.0,xN2), xb, F_sccm, P_atm_psia)
                P_u = P_atm_psia + dP
                P_H2_list.append(xH2 * P_u)
                P_but_list.append(xb  * P_u)
    return {
        "P_H2":  (min(P_H2_list)*(1-margin), max(P_H2_list)*(1+margin)),
        "P_but": (min(P_but_list)*(1-margin), max(P_but_list)*(1+margin)),
    }

# -----------------------------------------------------------------------------
# Bayesian Optimization Driver Helper Functions
# -----------------------------------------------------------------------------

def build_bo_space(ergun_alpha=None, ergun_beta=None, ergun_P_atm=14.696):
    """Return the skopt search-space dimensions.
    - Ergun mode (alpha and beta both provided): (T_C, P_H2_psia, P_but_psia)
      with partial-pressure bounds derived from compute_pp_bounds().
    - Fallback (either alpha or beta is None): (T_C, x_H2, x_but) — the legacy
      mole-fraction space. Every helper below assumes the (T, *, *) order; do
      not reorder casually."""
    if ergun_alpha is not None and ergun_beta is not None:
        pp = compute_pp_bounds(ergun_alpha, ergun_beta,
                                ERGUN_FLOW_SCCM, ergun_P_atm)
        return [
            Real(*BO_BOUNDS["T_C"], name="T_C"),
            Real(*pp["P_H2"],       name="P_H2"),
            Real(*pp["P_but"],      name="P_but"),
        ]
    return [
        Real(*BO_BOUNDS["T_C"],   name="T_C"),
        Real(*BO_BOUNDS["x_H2"],  name="x_H2"),
        Real(*BO_BOUNDS["x_but"], name="x_but"),
    ]


def check_bo_safety(point) -> tuple[bool, str]:
    """Authoritative safety gate for any proposed BO point. Independent of the GP/optimizer.
    Returns (ok, reason). Reason is a short string describing the first violation found.
    Caller MUST refuse to execute any point for which ok is False."""
    EPS_SAFETY = 1e-9
    if len(point) != 3:
        return False, f"point has wrong arity (expected 3, got {len(point)})"
    T_C, x_H2, x_but = float(point[0]), float(point[1]), float(point[2])

    # Temperature rails
    if T_C < BO_SAFETY_LIMITS["T_C_min"] - EPS_SAFETY:
        return False, f"T_C={T_C:.2f} below T_C_min={BO_SAFETY_LIMITS['T_C_min']:.2f}"
    if T_C > BO_SAFETY_LIMITS["T_C_max"] + EPS_SAFETY:
        return False, f"T_C={T_C:.2f} above T_C_max={BO_SAFETY_LIMITS['T_C_max']:.2f}"

    # Mole-fraction rails (per channel)
    if x_H2 < 0.0 or x_H2 > BO_SAFETY_LIMITS["x_H2_max"] + EPS_SAFETY:
        return False, f"x_H2={x_H2:.4f} outside [0, {BO_SAFETY_LIMITS['x_H2_max']}]"
    if x_but < 0.0 or x_but > BO_SAFETY_LIMITS["x_but_max"] + EPS_SAFETY:
        return False, f"x_but={x_but:.4f} outside [0, {BO_SAFETY_LIMITS['x_but_max']}]"

    # N2 balance: x_N2 = 1 - x_H2 - x_but must satisfy min_x_N2
    x_N2 = 1.0 - x_H2 - x_but
    if x_N2 < BO_SAFETY_LIMITS["min_x_N2"] - EPS_SAFETY:
        return False, (
            f"x_N2={x_N2:.4f} below min_x_N2={BO_SAFETY_LIMITS['min_x_N2']:.4f} "
            f"(x_H2={x_H2:.4f}, x_but={x_but:.4f})"
        )

    # Paranoia: derived %FS must be physically writable
    H2_pct  = x_H2  * TOTAL_PERCENT
    but_pct = x_but * TOTAL_PERCENT
    N2_pct  = TOTAL_PERCENT - H2_pct - but_pct
    if N2_pct < -1e-9:
        return False, f"derived N2_pct={N2_pct:.4f} negative"

    return True, ""

def _project_molfrac_to_safe(x_H2: float, x_but: float,
                              eps: float = 1e-4) -> tuple[float, float]:
    """Project a possibly-infeasible (x_H2, x_but) into the region the safety
    gate accepts. Used by bo_propose_next as the fallback when penalty-telling
    fails to coax skopt off an infeasible corner.

    Order of operations:
      1. Clamp x_H2 to [0, x_H2_max] and x_but to [0, x_but_max] (per-axis rails).
      2. If the simplex constraint x_H2 + x_but <= 1 - min_x_N2 is still violated,
         radially scale (x_H2, x_but) to satisfy it. Radial scaling preserves the
         H2:butane ratio the GP asked for — the most physically faithful way to
         honor the optimizer's intent while staying feasible.

    eps gives the projection a small margin INSIDE the simplex boundary so the
    safety check (which uses < limit + EPS_SAFETY tolerance) cannot reject the
    projected point on a floating-point edge case."""
    x_H2_max = BO_SAFETY_LIMITS["x_H2_max"]
    x_but_max = BO_SAFETY_LIMITS["x_but_max"]
    min_x_N2 = BO_SAFETY_LIMITS["min_x_N2"]

    # Step 1: per-axis clamp
    x_H2  = max(0.0, min(x_H2_max,  x_H2))
    x_but = max(0.0, min(x_but_max, x_but))

    # Step 2: simplex compliance via radial scaling
    threshold = 1.0 - min_x_N2 - eps
    s = x_H2 + x_but
    if s > threshold and s > 0:
        k = threshold / s
        x_H2  *= k
        x_but *= k

    return x_H2, x_but

def bo_point_to_condition(point, hold_s: float, gc_delay_s: float) -> dict:
    """Convert a (T_C, x_H2, x_but) BO point into the condition dict shape that
    run_condition() expects. Re-runs check_bo_safety as a defense-in-depth gate;
    raises RuntimeError if the point would be unsafe.
    Mole fraction is converted to %FS exactly once, here. No other helper should do it."""
    ok, reason = check_bo_safety(point)
    if not ok:
        raise RuntimeError(
            f"[BO] bo_point_to_condition refused unsafe point: {reason} (point={list(point)})"
        )

    T_C, x_H2, x_but = float(point[0]), float(point[1]), float(point[2])
    H2_pct  = x_H2  * TOTAL_PERCENT
    but_pct = x_but * TOTAL_PERCENT
    N2_pct  = TOTAL_PERCENT - H2_pct - but_pct

    cond = {
        "T":  T_C,
        "H2": H2_pct,
        "but": but_pct,
        "CH4": 0.0,
        "N2": N2_pct,
        "hold_s": float(hold_s),
        "gc_delay_s": float(gc_delay_s),
    }
    if cond["N2"] < 0:
        # check_bo_safety should have caught this already.
        raise RuntimeError(f"[BO] Internal: negative N2 in condition: {cond}")
    return cond


def bo_propose_next(opt, alpha=None, beta=None, P_atm_psia=14.696,
                    n_candidates: int = 20,
                    n_safety_retries: int = 20):
    """Propose the next BO point and guarantee it satisfies check_bo_safety.

    Ergun mode (alpha+beta both provided):
      Uses opt.ask(n_points=n_candidates, strategy="cl_mean") to obtain a
      diversified candidate batch from skopt's acquisition function. The
      Constant Liar strategy operates on a COPY of the optimizer internally
      and rolls back — opt.Xi / opt.yi are unchanged after the call, so NO
      synthetic observations enter the GP. We walk the candidates in
      acquisition order and return the first one whose inverse-Ergun
      composition passes check_bo_safety. If all n_candidates are infeasible,
      project the first candidate (the highest-acquisition one) onto the
      simplex via _project_molfrac_to_safe and return that.

      This replaces the earlier penalty-tell approach, which injected up to
      5 synthetic infeasibility observations per iteration. The synthetic
      tells biased the GP's posterior mean upward in the high-x_H2 corner
      and dragged the reported predicted optimum below the actual best-
      observed yield. The constant-liar strategy gives skopt the freedom to
      diversify its own proposals without contaminating the GP's training
      data.

    Legacy mole-fraction mode (alpha or beta is None):
      Unchanged — the box equals the feasible region, so penalty-telling /
      multi-candidate filtering would only fire on a genuinely misconfigured
      BO_BOUNDS vs BO_SAFETY_LIMITS.

    Returns (pp_point, molfrac_point). Raises RuntimeError only if the
    projection fallback itself produces an unsafe point (a contract
    violation in _project_molfrac_to_safe, never expected in practice)."""

    ergun_mode = (alpha is not None and beta is not None)

    # ── Legacy mole-fraction mode: original retry loop, unchanged ─────────
    if not ergun_mode:
        for attempt in range(1, n_safety_retries + 1):
            pp_point = list(opt.ask())
            ok, reason = check_bo_safety(pp_point)
            if ok:
                if attempt > 1:
                    log(f"[BO] proposed point accepted after {attempt} attempts")
                return pp_point, pp_point
            log(f"[BO] proposed point REJECTED (attempt {attempt}/{n_safety_retries}): "
                f"{reason} (point={pp_point})")
        raise RuntimeError(
            f"[BO] {n_safety_retries} consecutive unsafe proposals (mole-fraction "
            f"mode) — check BO_BOUNDS vs BO_SAFETY_LIMITS for inconsistency."
        )

    # ── Ergun mode: multi-candidate ask + feasibility filtering ───────────
    try:
        candidates = list(opt.ask(n_points=n_candidates, strategy="cl_mean"))
    except Exception as e:
        # Most likely failure: too few observations for batch strategy.
        # Fall back to a single ask so we always have at least one candidate.
        log(f"[BO] WARNING: multi-candidate ask failed ({e!r}). "
            f"Falling back to single ask for this iteration.")
        candidates = [opt.ask()]

    first_pp = None
    first_molfrac = None
    n_infeasible = 0

    for k, cand in enumerate(candidates, start=1):
        cand_list = list(cand)
        T_C  = float(cand_list[0])
        P_H2 = float(cand_list[1])
        P_but = float(cand_list[2])
        try:
            x_H2, _, x_but = ergun_pp_to_molfrac(
                T_C, P_H2, P_but, alpha, beta, ERGUN_FLOW_SCCM, P_atm_psia)
        except Exception as e:
            log(f"[BO] candidate {k}/{len(candidates)}: inverse Ergun failed "
                f"({e!r}); skipping.")
            n_infeasible += 1
            continue
        molfrac_point = [T_C, x_H2, x_but]
        if k == 1:
            first_pp      = cand_list
            first_molfrac = molfrac_point
        ok, reason = check_bo_safety(molfrac_point)
        if ok:
            if k > 1:
                log(f"[BO] proposal accepted (candidate {k}/{len(candidates)}; "
                    f"{n_infeasible} candidate(s) skipped as infeasible).")
            return cand_list, molfrac_point
        n_infeasible += 1
        log(f"[BO] candidate {k}/{len(candidates)} infeasible: {reason} "
            f"(pp={cand_list}, molfrac={molfrac_point})")

    # ── Projection fallback ──────────────────────────────────────────────
    if first_pp is None or first_molfrac is None:
        raise RuntimeError(
            f"[BO] All {len(candidates)} candidates failed inverse Ergun. "
            f"Cannot propose a point."
        )
    log(f"[BO] All {len(candidates)} candidates infeasible. Projecting first "
        f"candidate onto the simplex and using projection.")
    T_C = float(first_molfrac[0])
    x_H2_proj, x_but_proj = _project_molfrac_to_safe(
        float(first_molfrac[1]), float(first_molfrac[2]))
    projected_molfrac = [T_C, x_H2_proj, x_but_proj]
    ok, reason = check_bo_safety(projected_molfrac)
    if not ok:
        raise RuntimeError(
            f"[BO] Simplex projection produced an unsafe point ({reason}). "
            f"Original molfrac={first_molfrac}, projected={projected_molfrac}."
        )
    P_up_proj, P_H2_proj, P_but_proj = ergun_molfrac_to_pp(
        T_C, x_H2_proj, x_but_proj, alpha, beta, ERGUN_FLOW_SCCM, P_atm_psia)
    projected_pp = [T_C, P_H2_proj, P_but_proj]
    log(f"[BO] Projected: molfrac=[T={T_C:.3f}, x_H2={x_H2_proj:.4f}, "
        f"x_but={x_but_proj:.4f}], pp=[T={T_C:.3f}, P_H2={P_H2_proj:.3f}, "
        f"P_but={P_but_proj:.3f} psia].")
    return projected_pp, projected_molfrac

def validate_bo_bounds():
    """Startup-time check that the BO_BOUNDS rectangle fits inside the feasible
    mole-fraction simplex (x_H2 + x_but + min_x_N2 <= 1.0) and is bracketed by
    BO_SAFETY_LIMITS on T_C. Raises before any hardware action so a misconfigured
    bounds box can never burn pretreatment time as it did in the 2026-05-01 run."""
    hi_H2  = BO_BOUNDS["x_H2"][1]
    hi_but = BO_BOUNDS["x_but"][1]
    lo_H2  = BO_BOUNDS["x_H2"][0]
    lo_but = BO_BOUNDS["x_but"][0]
    min_N2 = BO_SAFETY_LIMITS["min_x_N2"]
    worst_case_sum = hi_H2 + hi_but + min_N2

    if worst_case_sum > 1.0 + 1e-9:
        raise RuntimeError(
            f"[BO] Bounds infeasible: max(x_H2)+max(x_but)+min_x_N2 = "
            f"{hi_H2:.3f}+{hi_but:.3f}+{min_N2:.3f} = {worst_case_sum:.3f} > 1.0. "
            f"Tighten BO_BOUNDS so the rectangle fits inside the simplex."
        )

    # Lower bounds must also be physical
    if lo_H2 < 0.0 or lo_but < 0.0:
        raise RuntimeError(
            f"[BO] Bounds infeasible: negative lower bound "
            f"(x_H2 lo={lo_H2}, x_but lo={lo_but})."
        )

    # Per-channel rails must agree with safety limits
    if hi_H2 > BO_SAFETY_LIMITS["x_H2_max"]:
        raise RuntimeError(
            f"[BO] BO_BOUNDS x_H2 max={hi_H2} exceeds "
            f"BO_SAFETY_LIMITS x_H2_max={BO_SAFETY_LIMITS['x_H2_max']}."
        )
    if hi_but > BO_SAFETY_LIMITS["x_but_max"]:
        raise RuntimeError(
            f"[BO] BO_BOUNDS x_but max={hi_but} exceeds "
            f"BO_SAFETY_LIMITS x_but_max={BO_SAFETY_LIMITS['x_but_max']}."
        )

    # Temperature rails
    T_lo, T_hi = BO_BOUNDS["T_C"]
    if T_lo < BO_SAFETY_LIMITS["T_C_min"] or T_hi > BO_SAFETY_LIMITS["T_C_max"]:
        raise RuntimeError(
            f"[BO] BO_BOUNDS T_C=({T_lo}, {T_hi}) outside "
            f"BO_SAFETY_LIMITS T_C=({BO_SAFETY_LIMITS['T_C_min']}, "
            f"{BO_SAFETY_LIMITS['T_C_max']})."
        )

    log(
        f"[BO] Bounds validated: T_C in ({T_lo:.1f},{T_hi:.1f}), "
        f"x_H2 in ({lo_H2:.3f},{hi_H2:.3f}), "
        f"x_but in ({lo_but:.3f},{hi_but:.3f}), "
        f"worst-case sum + min_x_N2 = {worst_case_sum:.3f} <= 1.0."
    )

def validate_fixed_init_points():
    """Startup check for BO_INIT_MODE == "fixed".
    Verifies that BO_FIXED_INIT_POINTS has exactly BO_N_INITIAL entries and
    that every point passes check_bo_safety. Called in main() alongside
    validate_bo_bounds(). No-ops when BO_INIT_MODE != "fixed"."""
    if BO_INIT_MODE != "fixed":
        return
    if len(BO_FIXED_INIT_POINTS) != BO_N_INITIAL:
        raise RuntimeError(
            f"[BO] BO_FIXED_INIT_POINTS has {len(BO_FIXED_INIT_POINTS)} entries "
            f"but BO_N_INITIAL={BO_N_INITIAL}. They must match exactly."
        )
    for i, pt in enumerate(BO_FIXED_INIT_POINTS):
        if len(pt) != 3:
            raise RuntimeError(
                f"[BO] BO_FIXED_INIT_POINTS[{i}] has {len(pt)} element(s); expected 3 "
                f"([T_C, x_H2, x_but])."
            )
        ok, reason = check_bo_safety(pt)
        if not ok:
            raise RuntimeError(
                f"[BO] BO_FIXED_INIT_POINTS[{i}] = {pt} fails safety check: {reason}"
            )
    log(f"[BO] Fixed init points validated: {BO_N_INITIAL} points, all pass safety check.")

def load_bo_ergun_fit():
    """Startup check for BO_SEARCH_SPACE. Returns None in "mole_fraction" mode, or
    (alpha, beta, P_atm_psia) in "partial_pressure" mode. Raises (before any hardware
    is opened) if the mode is unknown or the Ergun fit cannot be loaded or used:
    the campaign never falls back to a different search space without being told to."""
    if BO_SEARCH_SPACE == "mole_fraction":
        log("[BO] BO_SEARCH_SPACE = 'mole_fraction': GP inputs are (T_C, x_H2, x_but); "
            "the Ergun fit is not used.")
        return None
    if BO_SEARCH_SPACE != "partial_pressure":
        raise ValueError(
            f"[BO] Unknown BO_SEARCH_SPACE={BO_SEARCH_SPACE!r}. "
            f"Use 'partial_pressure' or 'mole_fraction'."
        )
    if not Path(ERGUN_FIT_PATH).exists():
        raise RuntimeError(
            f"[BO] BO_SEARCH_SPACE = 'partial_pressure' but {ERGUN_FIT_PATH} does not exist. "
            f"Run ergun_pressure_calibration.py, or set BO_SEARCH_SPACE = 'mole_fraction'."
        )
    try:
        alpha, beta, P_atm = load_ergun_fit(ERGUN_FIT_PATH)
    except Exception as e:
        raise RuntimeError(f"[BO] Could not load the Ergun fit {ERGUN_FIT_PATH}: {e!r}") from e
    if not all(math.isfinite(v) for v in (alpha, beta, P_atm)) or P_atm <= 0.0:
        raise RuntimeError(
            f"[BO] Ergun fit {ERGUN_FIT_PATH} has unusable values: "
            f"alpha={alpha!r}, beta={beta!r}, P_atm_psia={P_atm!r}"
        )
    # Build the partial-pressure space once now, so a fit that gives an empty or
    # non-finite box fails here and not after the H2 pre-treatment.
    space = build_bo_space(alpha, beta, P_atm)
    for dim in space:
        lo, hi = dim.bounds
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise RuntimeError(f"[BO] Ergun fit gives an unusable bound for {dim.name}: ({lo}, {hi})")
    log(f"[Ergun] Loaded fit {ERGUN_FIT_PATH}: alpha={alpha:.4e}  beta={beta:.4e}  "
        f"P_atm={P_atm:.4f} psia  flow={ERGUN_FLOW_SCCM:.0f} SCCM")
    log("[BO] BO_SEARCH_SPACE = 'partial_pressure': GP inputs are (T_C, P_H2, P_but); bounds "
        + ", ".join(f"{d.name}=({d.bounds[0]:.4f}, {d.bounds[1]:.4f})" for d in space))
    return alpha, beta, P_atm


# -----------------------------------------------------------------------------
# Valve / MFC / furnace control helper functions
# -----------------------------------------------------------------------------

def open_valves(valves):
    """Equivalent of legacy OpenValves.vi."""
    valves.open_valves()

def close_valves_other_than_hydrogen(valves):
    """Equivalent of legacy Close-All-Valves-Other-Than-Hydrogen.vi."""
    valves.close_valves_other_than_hydrogen()

def n2_valve_close(valves):
    """Equivalent of legacy Nitrogen-close.vi."""
    valves.n2_valve_close()

def n2_valve_open_purge(valves):
    """Equivalent of legacy Nitrogen-open-purge.vi."""
    valves.n2_valve_open_purge()

def close_all_valves_other_than_n2(valves):
    """Equivalent of legacy Close-Valves-other-than-N2.vi."""
    valves.close_all_valves_other_than_n2()

def set_furnace_sv(furnace, T: float):
    """Set furnace SV directly through the Love 16B Modbus controller."""
    furnace.set_setpoint(T, verify=True)
    log(f"Furnace SV -> {T:.1f} degrees C")

def set_mfc_setpoints(mfc, H2: float, N2: float, but: float, CH4: float):
    """Set all four Aalborg MFC setpoints (% of full scale) through the SDPROC serial controller."""
    mfc.set_setpoints(H2=H2, N2=N2, but=but, CH4=CH4)
    log(f"MFCs -> H2={H2:.3f}, N2={N2:.3f}, But={but:.3f}, CH4={CH4:.3f} (%FS)")

def read_mfc_actual_flows(mfc):
    """Read all four Aalborg MFC actual flows (% of full scale) directly from the SDPROC."""
    return mfc.read()

def set_purge_flows(mfc, purge_N2: float = PURGE_N2):
    set_mfc_setpoints(mfc, H2=0.0, N2=purge_N2, but=0.0, CH4=0.0) # Turn off all MFCs except N2 to purge system
    log(f"[purge] N2-only purge set: N2 purge = {purge_N2:.3f} %FS ({pct_to_sccm(purge_N2):.1f} SCCM)")

def run_reference_condition(furnace, mfc, valves, pressure, reference_point: dict, stage_name: str,
                            hold_s: float | None = None, gc_delay_s: float | None = None):
    """Visit the fixed reference condition (logged with run_role='reference')."""
    cond = build_reference_condition(
        reference_point,
        hold_s=CONDITION_HOLD_S if hold_s is None else hold_s,
        gc_delay_s=CONDITION_GC_DELAY_S if gc_delay_s is None else gc_delay_s,
    )
    condition_id = f"reference_after_{stage_name}"
    run_condition(furnace, mfc, valves, pressure, condition=cond, condition_id=condition_id,
                  ofat_stage=f"{stage_name}_reference", ofat_variable="reference",
                  candidate_value="fixed_reference", run_role="reference",)


# -----------------------------------------------------------------------------
# Shutdown Mode Function
# -----------------------------------------------------------------------------

def shutdown_mode(furnace, mfc, valves, reason: str = ""):
    """Shutdown Mode: valves to the Close-Valves-other-than-N2 state, all MFCs to
    zero except N2 at SHUTDOWN_N2_SCCM, furnace SV to SHUTDOWN_FURNACE_C. Each
    step is attempted even if an earlier one fails; failures are raised together."""
    log(f"[SHUTDOWN] Entering shutdown mode. Reason: {reason}")
    send_telegram_alert(
        f"[Reactor] Entering SHUTDOWN mode.\n"
        f"Reason: {reason or '(none given)'}\n"
        f" Furnace SV -> {SHUTDOWN_FURNACE_C:.0f} C, N2 -> {SHUTDOWN_N2_SCCM:.0f} SCCM"
    )
    failures = []

    try:
        close_all_valves_other_than_n2(valves)
    except Exception as e:
        failures.append(f"Close non-N2 valves failed: {e!r}")
    try:
        set_mfc_setpoints(mfc, H2=0.0, N2=SHUTDOWN_N2_PERCENT, but=0.0, CH4=0.0)
    except Exception as e:
        failures.append(f"Failed to set MFCs: {e!r}")
    try:
        set_furnace_sv(furnace, SHUTDOWN_FURNACE_C)
    except Exception as e:
        failures.append(f"Failed to set furnace SV: {e!r}")

    if failures:
        raise RuntimeError("[SHUTDOWN] Commands did not complete cleanly: " + " | ".join(failures))

# -----------------------------------------------------------------------------
# Watcher / GC acknowledgement helper functions
# -----------------------------------------------------------------------------

def read_watcher_state(path: Path = WATCHER_STATE_PATH) -> dict:
    """Return the ReportWatcher state payload, or {} if unavailable"""
    try:
        with path.open("r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}

def watcher_last_seen_epoch() -> float:
    st = read_watcher_state()
    try:
        return float(st.get("last_seen_epoch",0.0))
    except Exception:
        return 0.0

def watcher_last_seen_run_id() -> str:
    st = read_watcher_state()
    try:
        return str(st.get("last_seen_run_id", ""))
    except Exception:
        return ""

def _ack_satisfies(st: dict, expected_run_id: str,
                   last_trigger_epoch: float, baseline_epoch: float) -> bool:
    """Single source of truth for 'has the watcher observed an ACK that
    corresponds to THIS controller's THIS trigger.' Used by every ACK gate
    in this file so they cannot drift apart.

    A valid ACK requires four things together:
      1. session_id match — rejects any leftover ACK from a prior controller
         run that may still be sitting in the watcher state file;
      2. run_id match     — pairs the ACK to this specific trigger;
      3. seen_epoch >= last_trigger_epoch — the ACK can't predate the trigger;
      4. seen_epoch >  baseline_epoch     — strictly newer than whatever the
         watcher had last seen at trigger-drop time, so the same prior ACK
         doesn't masquerade as a response to the new trigger.

    The strict > on baseline is deliberate: with >= we'd silently accept the
    pre-trigger baseline ACK whenever the watcher hadn't updated yet, which
    is the same class of bug the session check guards against."""
    try:
        seen = float(st.get("last_seen_epoch", 0.0))
    except (ValueError, TypeError):
        seen = 0.0
    return (
        str(st.get("last_seen_session_id", "")) == SESSION_ID
        and str(st.get("last_seen_run_id", ""))   == expected_run_id
        and seen >= last_trigger_epoch
        and seen >  baseline_epoch
    )

def _check_pretimeout_intervention(*, expected_run_id: str,
                                    condition_id: str, replicate: int) -> None:
    """Polled by wait_for_ack on every iteration so that retry.flag or
    shutdown.flag dropped during the NORMAL (pre-timeout) wait take effect
    within poll_s instead of being deferred to the GC_ACK_TIMEOUT_S boundary.
    extend.flag is intentionally NOT polled here — there's no deadline to
    extend until the initial timeout has actually fired.

    Returns normally if no actionable flag is present. Otherwise raises
    GCRetryRequested (retry) or RuntimeError (shutdown), matching the
    semantics of the equivalent branches in _wait_for_ack_extended. The
    log/Telegram messages identify this as the pre-timeout path so the
    audit trail records whether the intervention bypassed or rode the
    extended-wait machinery."""
    shutdown_flag = INTERVENTION_DIR / "shutdown.flag"
    retry_flag    = INTERVENTION_DIR / "retry.flag"

    # Shutdown takes priority — a shutdown request overrides any concurrent
    # retry request, same priority order as _wait_for_ack_extended.
    if shutdown_flag.exists():
        try: shutdown_flag.unlink()
        except Exception: pass
        send_telegram_alert(
            f"[Reactor] Operator-requested shutdown during normal ACK wait "
            f"(condition={condition_id}, rep={replicate}, "
            f"run_id={expected_run_id})."
        )
        log(f"[GC ACK] shutdown.flag detected during normal wait "
            f"(run_id={expected_run_id}). Raising for shutdown_mode.")
        raise RuntimeError(
            f"GC ACK Manual Shutdown: operator dropped shutdown.flag during "
            f"normal wait for run_id={expected_run_id}."
        )

    if retry_flag.exists():
        try: retry_flag.unlink()
        except Exception: pass
        send_telegram_alert(
            f"[Reactor] Operator-requested retry during normal ACK wait "
            f"(condition={condition_id}, rep={replicate}). Dropping new trigger."
        )
        log(
            f"[GC ACK] retry.flag detected during normal wait. Abandoning "
            f"run_id={expected_run_id}; caller will drop fresh trigger for "
            f"condition_id={condition_id}, rep={replicate}."
        )
        raise GCRetryRequested(
            f"Operator requested retry during normal wait for "
            f"run_id={expected_run_id}."
        )

def _wait_for_ack_extended(*, expected_run_id: str, last_trigger_epoch: float,
                           baseline_epoch: float, initial_timeout_s: float,
                           condition_id: str, replicate: int):
    """Called when GC_ACK_TIMEOUT_S elapses without an ACK. Sends a Telegram
    alert and blocks polling for resolution. Returns normally if the late ACK
    arrives during the wait; raises GCRetryRequested if the operator wants a
    new trigger; raises RuntimeError if the operator wants shutdown or if the
    hard deadline expires.

    This function does NOT touch reactor hardware. Furnace remains at SV,
    MFCs at commanded setpoints, valves at their last commanded state — the
    same conditions the reactor was already in. The extension is workflow
    only; no chemistry change."""
    if GC_ACK_EXTENDED_MAX_S <= 0.0:
        raise RuntimeError(
            f"GC ACK Timeout (extended wait disabled): no processed .json within "
            f"{initial_timeout_s:.0f}s for run_id={expected_run_id}."
        )

    extension_start = time.time()
    hard_deadline   = extension_start + GC_ACK_EXTENDED_MAX_S

    extend_flag   = INTERVENTION_DIR / "extend.flag"
    retry_flag    = INTERVENTION_DIR / "retry.flag"
    shutdown_flag = INTERVENTION_DIR / "shutdown.flag"

    # NOTE: flags are intentionally NOT cleared here. drop_gc_trigger() clears
    # them at trigger-drop time, so any flag present now was dropped AFTER the
    # current trigger went out and is a current operator request — even if it
    # was dropped during the normal pre-timeout wait. The polling loop below
    # honors it on its first pass. The previous block here deleted such flags
    # as "stale," which silently discarded operator retries.

    deadline_str = datetime.fromtimestamp(hard_deadline).isoformat(timespec="minutes")
    msg = (
        f"[Reactor] GC ACK >{initial_timeout_s/60:.0f}min late.\n"
        f"  condition: {condition_id}, rep: {replicate}\n"
        f"  run_id: {expected_run_id}\n"
        f"  Auto-shutdown: {deadline_str}\n"
        f"In {INTERVENTION_DIR} drop one of:\n"
        f"  retry.flag    -> new trigger, same condition\n"
        f"  extend.flag   -> add {GC_ACK_EXTENDED_MAX_S/60:.0f}min more\n"
        f"  shutdown.flag -> stop now"
    )
    log(f"[GC ACK] Initial timeout exceeded. Entering extended wait.\n{msg}")
    send_telegram_alert(msg)

    last_reminder = extension_start
    while True:
        now = time.time()

        # (a) Hard deadline
        if now > hard_deadline:
            send_telegram_alert(
                f"[Reactor] Hard deadline reached. Shutting down "
                f"(condition={condition_id}, rep={replicate})."
            )
            raise RuntimeError(
                f"GC ACK Extended Timeout: no ACK or operator intervention within "
                f"{GC_ACK_EXTENDED_MAX_S:.0f}s of extended wait for "
                f"run_id={expected_run_id}."
            )

        # (b) Late ACK arrived for the ORIGINAL trigger
        st = read_watcher_state()
        if _ack_satisfies(st, expected_run_id, last_trigger_epoch, baseline_epoch):
            send_telegram_alert(
                f"[Reactor] Late GC ACK received for run_id={expected_run_id}. "
                f"Campaign continuing."
            )
            log(f"[GC ACK] Late ACK observed during extended wait. Continuing.")
            for f in (extend_flag, retry_flag, shutdown_flag):
                try:
                    if f.exists(): f.unlink()
                except Exception:
                    pass
            return

        # (c) Operator-requested shutdown
        if shutdown_flag.exists():
            try: shutdown_flag.unlink()
            except Exception: pass
            send_telegram_alert(
                f"[Reactor] Operator-requested shutdown "
                f"(condition={condition_id}, rep={replicate})."
            )
            raise RuntimeError(
                f"GC ACK Manual Shutdown: operator dropped shutdown.flag during "
                f"extended wait for run_id={expected_run_id}."
            )

        # (d) Operator-requested retry — drop a NEW trigger, same condition meta
        if retry_flag.exists():
            try: retry_flag.unlink()
            except Exception: pass
            log(
                f"[GC ACK] retry.flag detected. Abandoning wait on "
                f"run_id={expected_run_id}; caller will drop a fresh trigger "
                f"for condition_id={condition_id}, rep={replicate}."
            )
            send_telegram_alert(
                f"[Reactor] Retry requested. Dropping new trigger for "
                f"condition={condition_id}, rep={replicate}."
            )
            raise GCRetryRequested(
                f"Operator requested retry for run_id={expected_run_id}."
            )

        # (e) Operator-requested extension
        if extend_flag.exists():
            try: extend_flag.unlink()
            except Exception: pass
            hard_deadline = now + GC_ACK_EXTENDED_MAX_S
            new_deadline_str = datetime.fromtimestamp(hard_deadline).isoformat(timespec="minutes")
            log(f"[GC ACK] extend.flag detected. New deadline {new_deadline_str}.")
            send_telegram_alert(
                f"[Reactor] Extension granted. New auto-shutdown {new_deadline_str}."
            )
            last_reminder = now

        # Periodic reminder if still waiting
        if now - last_reminder > GC_ACK_REMINDER_S:
            remaining_min = (hard_deadline - now) / 60.0
            send_telegram_alert(
                f"[Reactor] Still waiting on GC for condition={condition_id}, "
                f"rep={replicate}. ~{remaining_min:.0f}min until auto-shutdown."
            )
            last_reminder = now

        time.sleep(GC_ACK_EXTENDED_POLL_S)

def wait_if_paused(*, next_condition: int = None, total_conditions: int = None,
                   label: str = "") -> float:
    """If pause.flag is present, hold at this condition boundary until
    resume.flag appears (or PAUSE_MAX_S elapses). The reactor is left exactly
    where it is — furnace SV, MFC setpoints, valve states all unchanged — so it
    remains held at a condition while the GC sits idle and free for other users.
    No GC trigger is outstanding at a condition boundary, so there is no
    watchdog interaction. Touches no hardware. Returns seconds spent paused.

    Callers identify the pause point either by passing next_condition +
    total_conditions (BO mode -> "condition 7/30") or by passing a free-text
    label (OFAT mode -> "temperature candidate 2/5"). If label is given it
    takes precedence."""
    pause_flag  = INTERVENTION_DIR / "pause.flag"
    resume_flag = INTERVENTION_DIR / "resume.flag"

    if not pause_flag.exists():
        return 0.0

    pause_start = time.time()
    for f in (pause_flag, resume_flag):           # consume both on entry
        try:
            if f.exists(): f.unlink()
        except Exception:
            pass

    where = label or f"condition {next_condition}/{total_conditions}"

    msg = (
        f"[Reactor] Campaign PAUSED before {where}.\n"
        f"  Reactor holding at current setpoints; GC is now free for other users.\n"
        f"  Drop resume.flag in {INTERVENTION_DIR} to continue."
    )
    log(msg)
    send_telegram_alert(msg)

    last_reminder = pause_start
    while True:
        now = time.time()

        if resume_flag.exists():
            try: resume_flag.unlink()
            except Exception: pass
            paused_s = now - pause_start
            h, m = divmod(int(paused_s) // 60, 60)
            done = (f"[Reactor] Campaign RESUMED after {h}h{m:02d}m paused. "
                    f"Proceeding to {where}.")
            log(done)
            send_telegram_alert(done)
            return paused_s

        if PAUSE_MAX_S > 0 and (now - pause_start) > PAUSE_MAX_S:
            paused_s = now - pause_start
            cap = (f"[Reactor] Pause exceeded PAUSE_MAX_S ({PAUSE_MAX_S/3600:.1f} h). "
                   f"Auto-resuming to limit catalyst aging. Proceeding to "
                   f"{where}.")
            log(cap)
            send_telegram_alert(cap)
            return paused_s

        if now - last_reminder > PAUSE_REMINDER_S:
            mins = (now - pause_start) / 60.0
            send_telegram_alert(
                f"[Reactor] Still PAUSED ({mins:.0f} min). Reactor holding at "
                f"condition setpoints — reactive gases flowing, catalyst aging. "
                f"Drop resume.flag to continue."
            )
            last_reminder = now

        time.sleep(PAUSE_POLL_S)

def enforce_gc_ack_watcher(*, expected_run_id: str, last_trigger_epoch: float,
                           baseline_epoch: float, timeout_s: float = GC_ACK_TIMEOUT_S,
                           condition_id: str = "unknown", replicate: int = 0):
    """Ensure a processed GC acknowledgement arrives after the most recent trigger.
    Returns normally if the ACK has been observed or if the timeout hasn't elapsed.
    On timeout, hands off to _wait_for_ack_extended, which sends a Telegram alert
    and blocks for operator intervention or a late ACK. That handler may return
    normally (late ACK), raise GCRetryRequested (operator wants new trigger), or
    raise RuntimeError (shutdown)."""
    if last_trigger_epoch <= 0:
        return

    st = read_watcher_state()
    now = time.time()

    if _ack_satisfies(st, expected_run_id, last_trigger_epoch, baseline_epoch):
        return

    if (now - last_trigger_epoch) > timeout_s:
        # Hand off. _wait_for_ack_extended returns normally if a late ACK
        # arrives, raises GCRetryRequested if operator requests retry, or
        # raises RuntimeError if operator/deadline forces shutdown.
        _wait_for_ack_extended(
            expected_run_id=expected_run_id,
            last_trigger_epoch=last_trigger_epoch,
            baseline_epoch=baseline_epoch,
            initial_timeout_s=timeout_s,
            condition_id=condition_id,
            replicate=replicate,
        )

def write_current_session_id(path: Path = CURRENT_SESSION_ID_PATH):
    """Write the current controller session ID so the watcher can validate processed JSONs.
    Includes written_epoch so the watcher can tell a fresh session file from a stale one."""
    tmp = path.with_suffix(path.suffix + ".tmp")
    payload = {
        "session_id": SESSION_ID,
        "written_local": datetime.now().isoformat(timespec="seconds"),
        "written_epoch": time.time(),
    }
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    tmp.replace(path)

# -----------------------------------------------------------------------------
# GC trigger helper functions
# -----------------------------------------------------------------------------

#GC job macro trigger
def drop_gc_trigger(*, condition_id: str, replicate: int, method: str, meta: dict):
    """Create a GC trigger file for the Jobs-Watcher. The tempfile + replace pattern gaurantees that the watcher see the file only after it is
       fully written."""
    ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    run_id = f"{ts}_cond{condition_id}_rep{replicate:02d}"

    payload = {
        "command": "RUN_GC",
        "run_id": run_id,
        "condition_id": condition_id,
        "replicate": replicate,
        "method": method,
        "meta": meta,
        "created_local": datetime.now().isoformat(timespec="seconds"),
        }

    tmp_path = TRIGGER_DIR / f"{run_id}_RUNGC.json.tmp"
    final_path = TRIGGER_DIR / f"{run_id}_RUNGC.json"

    with tmp_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)

    #Atomic rename = "the trigger appears". This gaurantees that the Watcher script only sees the job file after it's fully written (because .tmp is replaced automatically)
    tmp_path.replace(final_path)
    trig_epoch = time.time()
    # A new trigger starts a fresh GC-ACK intervention cycle. Clear any GC-ACK
    # operator flags now, so any flag appearing AFTER this point is unambiguously
    # a current request for THIS trigger. _wait_for_ack_extended can then honor
    # whatever it finds without a cross-PC, clock-skew-prone timestamp compare.
    # pause/resume flags are a separate mechanism and are left untouched.
    for _flag_name in ("extend.flag", "retry.flag", "shutdown.flag"):
        _flag = INTERVENTION_DIR / _flag_name
        try:
            if _flag.exists():
                _flag.unlink()
                log(f"[GC Trigger] Cleared stale {_flag_name} at trigger drop "
                    f"(run_id={run_id}).")
        except Exception as e:
            log(f"[GC Trigger] WARNING: could not clear {_flag_name} "
                f"(run_id={run_id}): {e!r}")
    log(f"[GC Trigger] Dropped: {final_path.name}," f"run_id={run_id}, condition_id={condition_id}, replicate={replicate}, method={method}")
    return final_path, trig_epoch, run_id

#GC Standby macro trigger
_STANDBY_TRIGGER_SENT = False

def drop_gc_standby_trigger(*, reason: str, meta: dict | None = None):
    """Create a GC Standby trigger job file (.json) in STANDBY_TRIGGER_DIR for the Standby Watcher to consume and launch the Standy macro"""
    global _STANDBY_TRIGGER_SENT
    if _STANDBY_TRIGGER_SENT:
        log("[GC Standby Trigger] Already sent, skipping duplicate.")
        return None
    ts = datetime.now().strftime("%Y%m%d%H%M%S")
    run_id = f"{ts}_GCSTANDBY"

    payload = {
        "command": "GC_STANDBY",
        "run_id": run_id,
        "reason": reason,
        "meta": meta or {},
        "created_local": datetime.now().isoformat(timespec="seconds"),
    }

    STANDBY_TRIGGER_DIR.mkdir(parents=True, exist_ok=True)
    tmp_path = STANDBY_TRIGGER_DIR / f"{run_id}.json.tmp"
    final_path = STANDBY_TRIGGER_DIR / f"{run_id}.json"

    with tmp_path.open("w", encoding= "utf-8") as f:
        json.dump(payload, f, indent = 2)

    tmp_path.replace(final_path)
    _STANDBY_TRIGGER_SENT = True
    log(f"[GC Standby Trigger] Dropped: {final_path.name}")
    return final_path

# -----------------------------------------------------------------------------
# Furnace stabilization / pressure reader / MFC flow sanity helper functions
# -----------------------------------------------------------------------------


# -----------------------------------------------------------------------------
# Furnace stabilization / pressure reader / MFC reader helper functions
# -----------------------------------------------------------------------------

def wait_for_furnace_at_T(
        furnace,
        target_T: float,
        band_C: float = FURNACE_BAND_C, # Acceptable +/- degrees C temperature band around target SV
        stable_s: float = FURNACE_STABLE_S, # How long PV must stay within band before initiating hold
        timeout_s: float = FURNACE_TIMEOUT_S, # Safety timeout if stabilization is never reached
        poll_s: float = FURNACE_POLL_S,
        print_every_s: float = FURNACE_PRINT_EVERY_S,
):
    """Wait until furnace PV is within band_C of target_T for stable_s seconds. This avoids starting a hold while the furnace is still ramping/overshooting."""
    target_T = float(target_T)
    t_start = time.time()
    t_in_band_start = None
    last_print = 0.0

    log(f"[wait] start: target={target_T:.1f}C band=+-{band_C:.1f}C stable={stable_s:.1f}s timeout={timeout_s:.0f}s")

    while True:
        # Safety timeout if stabilization is never reached
        now = time.time()
        if now - t_start > timeout_s:
            raise RuntimeError(f"Timeout waiting for furnace to reach {target_T:.1f} degrees C")

        # Read PV directly from furnace over Modbus
        pv_T = furnace.read_temperature()
        error = pv_T - target_T
        within_band = abs(error) <= band_C

        if within_band:
            if t_in_band_start is None:
                t_in_band_start = now
            inband_for = now - t_in_band_start
            if inband_for >= stable_s:
                log(f"[wait] DONE: stabilized at PV={pv_T:.1f}C for {stable_s:.1f}s")
                return
        else:
            # If PV falls outside of the band, reset the timer
            t_in_band_start = None
            inband_for = 0.0
            if now - last_print >= print_every_s:
                log(f"[wait] PV={pv_T:.1f}C target={target_T:.1f}C "
                    f"error={error:+.1f}C within={within_band} inband_for={inband_for:.1f}s")
                last_print = now
        time.sleep(poll_s)

def read_system_pressure(pressure):
    """Read upstream pressure and convert psig to psia. Returns None on failure."""
    try:
        pressure_psig = pressure.read_psig()
        pressure_psia = pressure_psig + 14.7

        log(
            f"Upstream Pressure = "
            f"{pressure_psig:.2f} psig / "
            f"{pressure_psia:.2f} psia"
        )

        return pressure_psia

    except Exception as e:
        log(f"[Pressure] Read failed: {e!r}")
        return None


def enforce_actual_flow_sanity(commanded_flows_pct: dict, actual_flows_pct: dict, *, min_fraction_of_commanded: float = 0.5, channels_to_check=("H2", "N2", "but")):
    """Raise RuntimeError if any critical actual MFC flow is less than the allowed fraction of its commanded setpoint
       Example: Commanded H2 = 38.0, actual H2 = 15.0 --> fail. """
    eps = 1e-9

    for ch in channels_to_check:
        commanded = float(commanded_flows_pct.get(ch, 0.0))
        actual = float(actual_flows_pct.get(ch, 0.0))

        #Do not evluate channels that are intentionally off
        if commanded <= eps:
            continue

        threshold = min_fraction_of_commanded*commanded
        if actual < threshold:
            raise RuntimeError(
                f"MFC readback too low for {ch}:"
                f"commanded={commanded:.3f}%FS, actual={actual:.3f}%FS,"
                f"threshold={threshold:.3f}%FS"
            )


# -----------------------------------------------------------------------------
# GC scheduling during each hold
# -----------------------------------------------------------------------------

def schedule_gc_triggers_during_hold(
        *,
        pressure,
        mfc,
        condition_id: str,
        method: str,
        hold_s: float,
        n_triggers: int = 3,
        start_delay_s: float = 0.0,
        ack_to_next_trigger_delay_s = ACK_TO_NEXT_TRIGGER_DELAY_S,
        end_margin_s: float = 30.0,
        meta: dict,
        gc_ack_timeout_s: float = GC_ACK_TIMEOUT_S,
        poll_s: float=1.0,
        ):
    """Schedule GC triggers during a hold using acknowledgement-driven pacing. The logic is as follows:
        (1) Wait until the first trigger time.
        (2) Drop first trigger.
        (3) Wait until ReportWatcher script confirms the processed JSON for that run.
        (4) Wait ack_to_next_trigger_delay_s (time between acknoledgement receipt and trigger launch).
        (5) Drop the next GC trigger.
        (6) Repeat until n_triggers are sent or the hold window ends.
        """
    if n_triggers < 1:
        return []

    t_hold_start = time.time()
    t_hold_end = t_hold_start + hold_s - end_margin_s # The final portion of the hold is intentionally reserved so a GC trigger is not launched too close to the end.
    if t_hold_end <= t_hold_start:
        raise ValueError("Hold too short relative to end_margin_s.")

    created_paths = []

    # Nested helper: wait until a time, enforcing watchdog while waiting
    def wait_until(epoch_target: float, last_trigger_epoch: float, baseline_epoch: float = 0.0, expected_run_id: str = "",  rep_for_alert: int = 0):
        while True:
            now = time.time()
            if now >= epoch_target:
                return
            enforce_gc_ack_watcher(expected_run_id=expected_run_id, last_trigger_epoch=last_trigger_epoch, baseline_epoch=baseline_epoch, timeout_s=gc_ack_timeout_s, condition_id=condition_id, replicate=rep_for_alert,)
            time.sleep(min(poll_s, max(0.1, epoch_target - now)))

    # Nested helper: wait for ACK corresponding to last_trigger_epoch
    def wait_for_ack(last_trigger_epoch: float, baseline_epoch: float, expected_run_id: str, rep_for_alert: int):
        while True:
            enforce_gc_ack_watcher(expected_run_id=expected_run_id, last_trigger_epoch=last_trigger_epoch, baseline_epoch=baseline_epoch, timeout_s=gc_ack_timeout_s, condition_id=condition_id, replicate=rep_for_alert,)
            st = read_watcher_state()
            if _ack_satisfies(st, expected_run_id, last_trigger_epoch, baseline_epoch):
                log(
                    f"[GC ACK] Acked: run_id={expected_run_id}, "
                    f"condition_id={condition_id}, "
                    f"seen_epoch={float(st.get('last_seen_epoch', 0.0)):.1f}, "
                    f"trigger_epoch={last_trigger_epoch:.1f}, "
                    f"session_id={st.get('last_seen_session_id', '')}"
                )
                return
            #Honor an early operator intervention before sleeping. If the operator already knows the GC trigger failed,
            #retry.flag and shutdown.flag are acted on within poll_s rather than at the GC_ACK_TIMEOUT boundary. ACK arrival
            #above is checked first, so a flag dropped concurrently with a late ACK does not abandon a successful trigger.
            _check_pretimeout_intervention(expected_run_id=expected_run_id, condition_id=condition_id, replicate=rep_for_alert,)
            time.sleep(poll_s)

    # Optional initial delay before first trigger
    first_trigger_time = t_hold_start + start_delay_s
    if first_trigger_time > t_hold_end:
        raise ValueError("start_delay_s pushes first trigger beyond hold window.")

    # --- Trigger loop ---
    last_trigger_epoch = 0.0
    pre_ack_epoch = 0.0
    expected_run_id = ""

    for rep in range(1, n_triggers + 1):
        # If this is not the first trigger, we already waited ACK + delay in previous iteration.
        if rep == 1:
            wait_until(first_trigger_time, last_trigger_epoch)

        # Don’t start a new trigger if we’re past hold end
        if time.time() > t_hold_end:
            log(f"[GC] Hold window ending; skipping remaining triggers (dropped {rep-1}/{n_triggers}).")
            break

        # Drop trigger and read corresponding system pressure as well as actual MFC flows.
        pre_ack_epoch = watcher_last_seen_epoch() # Used as a baseline so the next ACK must be newer than the watcher state seen before this trigger.
        pressure_psi = read_system_pressure(pressure)
        meta_with_pressure = dict(meta)
        if pressure_psi is not None:
            log(
                f"[GC PRE-TRIGGER] condition_id={condition_id},"
                f"replicate={rep}, pressure_psia={pressure_psi:.2f}"
            )
            meta_with_pressure["pressure_psi"] = pressure_psi
        else:
            log(
                f"[GC PRE-TRIGGER] condition_id={condition_id},"
                f"replicate={rep}, pressure_psia=NA"
                )
            meta_with_pressure["pressure_psi"] = "NA"

        actual_flows_pct = read_mfc_actual_flows(mfc)
        meta_with_pressure["actual_flows"] = actual_flows_pct

        #Ensure actual flow rates read from Aalborg command module are not 50% less than commanded flow rates
        enforce_actual_flow_sanity(commanded_flows_pct=meta.get("flows", {}), actual_flows_pct=actual_flows_pct, min_fraction_of_commanded=0.5, channels_to_check=("H2", "N2", "but"))
        log(
            f"[MFC SANITY] commanded H2={meta.get('flows', {}).get('H2', 0.0):.3f}%, "
            f"actual H2={actual_flows_pct.get('H2', 0.0):.3f}%, "
            f"commanded N2={meta.get('flows', {}).get('N2', 0.0):.3f}%, "
            f"actual N2={actual_flows_pct.get('N2', 0.0):.3f}%"
            f"commanded but={meta.get('flows', {}).get('but', 0.0):.3f}%, "
            f"actual but={actual_flows_pct.get('but', 0.0):.3f}%"
            )

        path, trig_epoch, expected_run_id = drop_gc_trigger(
            condition_id=condition_id,
            replicate=rep,
            method=method,
            meta=meta_with_pressure,
        )
        created_paths.append(path)
        last_trigger_epoch = trig_epoch

        # Wait for ACK (processed json observed)
        attempt = 1
        while True:
            try:
                wait_for_ack(last_trigger_epoch, pre_ack_epoch, expected_run_id, rep_for_alert=rep)
                break # ACK received (immediately or via late-ACK extended wait)
            except GCRetryRequested:
                attempt += 1
                log(
                    f"[GC RETRY] attempt {attempt}: dropping fresh trigger for "
                    f"condition_id={condition_id}, rep={rep} (previous "
                    f"run_id={expected_run_id} abandoned)"
                )
                # Remove the abandoned trigger JSON so a GC-side Jobs-Watcher
                # (especially one restarted mid-incident) cannot later execute a
                # stale job for a run_id this controller no longer waits on. If
                # the watcher already consumed the file it is gone and this is a
                # harmless no-op. The trigger's identifying details remain in the
                # log above, so no audit data is lost.
                try:
                    if path.exists():
                        path.unlink()
                        log(f"[GC RETRY] Removed abandoned trigger file "
                            f"{path.name} (run_id={expected_run_id}).")
                    else:
                        log(f"[GC RETRY] Abandoned trigger file {path.name} "
                            f"already gone (run_id={expected_run_id}); "
                            f"likely consumed GC-side.")
                except Exception as e:
                    log(f"[GC RETRY] WARNING: could not remove abandoned "
                        f"trigger {path.name} (run_id={expected_run_id}): {e!r}")
                pre_ack_epoch = watcher_last_seen_epoch()
                pressure_psi = read_system_pressure(pressure)
                meta_with_pressure = dict(meta)
                meta_with_pressure["pressure_psi"] = pressure_psi if pressure_psi is not None else "NA"
                actual_flows_pct = read_mfc_actual_flows(mfc)
                meta_with_pressure["actual_flows"] = actual_flows_pct
                meta_with_pressure["retry_of"] = expected_run_id
                meta_with_pressure["retry_attempt"] = attempt
                enforce_actual_flow_sanity(
                    commanded_flows_pct=meta.get("flows", {}),
                    actual_flows_pct=actual_flows_pct,
                    min_fraction_of_commanded=0.5,
                    channels_to_check=("H2", "N2", "but"),
                )
                path, trig_epoch, expected_run_id = drop_gc_trigger(
                    condition_id=condition_id, replicate=rep, method=method, meta=meta_with_pressure,
                )
                created_paths.append(path)
                last_trigger_epoch = trig_epoch
                # Loop back to wait_for_ack with the new run_id

        # Wait ACK_TO_NEXT_TRIGGER_DELAY_S seconds after ACK before next trigger (unless last trigger)
        if rep < n_triggers:
            next_time = time.time() + ack_to_next_trigger_delay_s
            # If that delay pushes us beyond hold window, stop
            if next_time > t_hold_end:
                log(f"[GC] Next trigger would occur after hold window; stopping at {rep}/{n_triggers}.")
                break
            wait_until(next_time, last_trigger_epoch, pre_ack_epoch, expected_run_id, rep_for_alert=rep)

    # After last trigger (or early stop), keep enforcing watchdog until hold ends
    while time.time() < t_hold_end:
        if last_trigger_epoch > 0:
            enforce_gc_ack_watcher(expected_run_id=expected_run_id, last_trigger_epoch=last_trigger_epoch, baseline_epoch=pre_ack_epoch, timeout_s=gc_ack_timeout_s, condition_id=condition_id, replicate=rep,)
        time.sleep(poll_s)

    return created_paths

# -----------------------------------------------------------------------------
# Run Condition function
# -----------------------------------------------------------------------------

SESSION_ID = None #Populated in main()

def _init_session_id() -> str:
    """Generate a unique SESSION_ID for this controller run.
    Microsecond precision + PID prevents collisions across fast restarts."""
    global SESSION_ID
    SESSION_ID = datetime.now().strftime("%Y%m%d_%H%M%S_%f") + f"_pid{os.getpid()}"
    return SESSION_ID


def run_condition(
        furnace,
        mfc,
        valves,
        pressure,
        condition: dict,
        condition_id,
        ofat_stage=None,
        ofat_variable=None,
        candidate_value=None,
        run_role="screen",
        extra_meta: dict | None = None,
        ):
    """Execute one condition (flows in % of full scale). Each condition consists of the following steps:
        (1) Set the furnace SV; the previous condition's flows continue during the ramp
            (the optional inter-condition N2 purge below is commented out).
        (2) Wait for PV to fall within designated temperature band.
        (3) Switch MFC setpoints to condition flows and set the valves.
        (4) Wait gc_delay_s for composition settling before launching first trigger.
        (5) Schedule GC_REPLICATES GC triggers during the hold."""
    T = float(condition["T"])
    H2 = float(condition.get("H2",0.0))
    N2 = float(condition.get("N2",0.0))
    but = float(condition.get("but",0.0))
    CH4 = float(condition.get("CH4",0.0))
    hold = float(condition["hold_s"])
    gc_delay = float(condition.get("gc_delay_s",0.0))

    # Optional inter-condition purge while PV reaches SV
    #n2_valve_open_purge(valves)
    #set_purge_flows(mfc, purge_N2=PURGE_N2)

    # Set furnace SV
    set_furnace_sv(furnace, T)

    # Wait for furnace
    log(f"[condition {condition_id}] Waiting for furnace: target_T={T:.1f}C, band={FURNACE_BAND_C}C, stable={FURNACE_STABLE_S}s")
    wait_for_furnace_at_T(
        furnace,
        target_T = T,
        band_C = FURNACE_BAND_C,
        stable_s = FURNACE_STABLE_S,
        timeout_s = FURNACE_TIMEOUT_S,
        poll_s = FURNACE_POLL_S,
        print_every_s = FURNACE_PRINT_EVERY_S,
    )
    log(f"[condition {condition_id}] Furnace stable. Switching to condition flows: "
        f"H2={pct_to_sccm(H2):.1f}, N2={pct_to_sccm(N2):.1f}, but={pct_to_sccm(but):.1f}, "
        f"CH4={pct_to_sccm(CH4):.1f} SCCM")
    set_mfc_setpoints(mfc, H2, N2, but, CH4)

    # Close N2 valve if N2 MFC = 0
    if abs(N2) < N2_ZERO_EPS:
        n2_valve_close(valves) # N2 valve close only sets the N2 3-way to vent; the N2 2-way stays open
    else:
        open_valves(valves) # OpenValves state (methane 2-way stays shut)

    # Delay GC sampling to allow composition to settle
    if gc_delay > 0:
        log(f"[condition {condition_id}] GC delay: waiting {gc_delay:.0f}s before starting condition hold and GC triggers")
        time.sleep(gc_delay)

    log(f"Starting hold at {T:.1f} degrees C for {hold:.1f} seconds")

    # Build meta dict, then merge in any caller-supplied extras (e.g. bo_iter, bo_point).
    # Flows in meta stay in % of full scale: the ReportWatcher converts them to SCCM.
    meta_dict = {
        "session_id": SESSION_ID,
        "T_C": T,
        "flows": {"H2": H2, "N2": N2, "but": but, "CH4": CH4},
        "ofat_stage": ofat_stage,
        "ofat_variable": ofat_variable,
        "candidate_value": candidate_value,
        "run_role": run_role,
    }

    if extra_meta:
        meta_dict.update(extra_meta)

    schedule_gc_triggers_during_hold(
        pressure=pressure,
        mfc=mfc,
        condition_id=str(condition_id),
        method="MyMethod",
        hold_s=hold,
        n_triggers=GC_REPLICATES,
        start_delay_s=0.0,
        ack_to_next_trigger_delay_s=ACK_TO_NEXT_TRIGGER_DELAY_S,
        end_margin_s=30.0,
        meta=meta_dict
    )

# -----------------------------------------------------------------------------
# Run Hydrogen Pre-treatment function
# -----------------------------------------------------------------------------

def hydrogen_pretreatment(furnace, mfc, valves, pressure):
    """Run the hydrogen pretreatment step before launching the campaign. The steps proceed as follows:
        (1) Purge under N2 (Nitrogen-open-purge valve state) while the furnace ramps to SV.
        (2) Wait for PV to fall within designated temperature band.
        (3) Switch to the Close-All-Valves-Other-Than-Hydrogen state and the pre-treatment H2 flow.
        (4) Wait HYDROGEN_PRETREATMENT_GC_DELAY_S for composition settling before launching first trigger.
        (5) Schedule GC triggers during the hold."""
    # Purge while PV reaches SV
    n2_valve_open_purge(valves)
    set_purge_flows(mfc, purge_N2=PURGE_N2)
    # Set furnace SV to Hydrogen Pretreatment Temp
    set_furnace_sv(furnace, HYDROGEN_PRETREATMENT_TEMP)
    # Wait for furnace
    log(f"Waiting for furnace: target_T={HYDROGEN_PRETREATMENT_TEMP}C, band={FURNACE_BAND_C}C, stable={FURNACE_STABLE_S}s")
    wait_for_furnace_at_T(
        furnace,
        target_T = HYDROGEN_PRETREATMENT_TEMP,
        band_C = FURNACE_BAND_C,
        stable_s = FURNACE_STABLE_S,
        timeout_s = FURNACE_TIMEOUT_S,
        poll_s = FURNACE_POLL_S,
        print_every_s = FURNACE_PRINT_EVERY_S,
    )
    # Once furnace PV has stabilized, stop N2 purge and open hydrogen valves
    log(f"Furnace stable. Switching from purge to hydrogen pre-treatment")
    close_valves_other_than_hydrogen(valves)
    set_mfc_setpoints(mfc, HYDROGEN_PRETREATMENT_FLOW, 0.0, 0.0, 0.0)

    # Delay GC sampling to allow composition to settle
    log(f"Hydrogen Pre-treatment GC delay: waiting {HYDROGEN_PRETREATMENT_GC_DELAY_S} seconds before starting condition hold and GC triggers")
    time.sleep(HYDROGEN_PRETREATMENT_GC_DELAY_S)

    log(f"Starting hold at {HYDROGEN_PRETREATMENT_TEMP} degrees C for {HYDROGEN_PRETREATMENT_HOLD_S} seconds")

    schedule_gc_triggers_during_hold(
        pressure=pressure,
        mfc=mfc,
        condition_id="Hydrogen Pretreatment",
        method="MyMethod",
        hold_s=HYDROGEN_PRETREATMENT_HOLD_S,
        n_triggers=GC_REPLICATES,
        start_delay_s=0.0,
        ack_to_next_trigger_delay_s=ACK_TO_NEXT_TRIGGER_DELAY_S,
        end_margin_s=30.0,
        meta={"session_id": SESSION_ID, "T_C": HYDROGEN_PRETREATMENT_TEMP,
              "flows": {"H2": HYDROGEN_PRETREATMENT_FLOW, "N2": 0.0, "but": 0.0, "CH4": 0.0}}
    )

# -----------------------------------------------------------------------------
# Bayesian Optimization Experiment Driver
# -----------------------------------------------------------------------------

def run_bo(furnace, mfc, valves, pressure, ergun_fit=None):
    """Run the BO campaign. ergun_fit is the (alpha, beta, P_atm_psia) tuple from
    load_bo_ergun_fit() in "partial_pressure" mode, or None in "mole_fraction" mode."""
    import numpy as np

    def _gp_predicted_optimum(opt):
        """Grid-search the current GP's posterior mean over the search space
        and return the argmin-mean point with mean and std at that point.

        Ergun mode: grid points whose inverse-Ergun composition fails
        check_bo_safety (per-axis bounds + simplex constraint) are MASKED
        before argmin. This is the symmetric reporting-side fix to the
        proposal-side penalty-tell / projection mechanism — the GP itself
        is free to predict in the infeasible region (the kernel doesn't
        know about the simplex), but the predicted-optimum row should
        report a point that is physically realizable. Without this mask
        the box's over-covering of the simplex causes argmin-mean to
        routinely land on corners with x_N2 < 0 even when the acquisition
        path is steering correctly.

        Returns None if no GP model has been fit yet (init phase) or if
        no feasible grid points remain after masking."""
        if not opt.models:
            return None
        model = opt.models[-1]
        dim_grids = []
        for dim in opt.space.dimensions:
            lo, hi = dim.bounds
            dim_grids.append(np.linspace(lo, hi, BO_PREDICTION_GRID_N))
        mesh = np.meshgrid(*dim_grids, indexing="ij")
        G    = np.stack([m.ravel() for m in mesh], axis=1)   # shape (N, D)
        # skopt's models predict in the *transformed* (normalized) space.
        G_t  = opt.space.transform(G.tolist())
        mean, std = model.predict(G_t, return_std=True)

        if ergun_mode:
            # For each grid point in (T, P_H2, P_but), inverse-Ergun to its
            # composition and run check_bo_safety. Infeasible points get
            # +inf mean so argmin ignores them.
            feasible = np.zeros(len(G), dtype=bool)
            for i in range(len(G)):
                T_C   = float(G[i, 0])
                P_H2_ = float(G[i, 1])
                P_but_ = float(G[i, 2])
                try:
                    xH2, _, xb = ergun_pp_to_molfrac(
                        T_C, P_H2_, P_but_, ergun_alpha, ergun_beta,
                        ERGUN_FLOW_SCCM, ergun_P_atm)
                    ok, _ = check_bo_safety([T_C, xH2, xb])
                    feasible[i] = ok
                except Exception:
                    feasible[i] = False
            n_feasible = int(feasible.sum())
            if n_feasible == 0:
                log("[BO] WARNING: no feasible points in GP-prediction grid; "
                    "cannot report a predicted optimum.")
                return None
            mean_eff = np.where(feasible, mean, np.inf)
            idx = int(np.argmin(mean_eff))
            log(f"[BO] GP-prediction grid: {n_feasible}/{len(G)} "
                f"({100.0*n_feasible/len(G):.1f}%) points feasible.")
        else:
            idx = int(np.argmin(mean))

        return {
            "x":      [float(v) for v in G[idx]],   # original-space point
            "y_pred": -float(mean[idx]),             # negate: tell stored -yield
            "y_std":  float(std[idx]),
        }

    # ── Search space (fixed at startup by BO_SEARCH_SPACE; see load_bo_ergun_fit) ──
    if BO_SEARCH_SPACE == "partial_pressure":
        if ergun_fit is None:
            raise RuntimeError("[BO] BO_SEARCH_SPACE = 'partial_pressure' but no Ergun fit "
                               "was passed to run_bo().")
        ergun_alpha, ergun_beta, ergun_P_atm = ergun_fit
        log("[Ergun] GP will operate in partial-pressure space (P_H2, P_but).")
    else:
        ergun_alpha = ergun_beta = ergun_P_atm = None
        log("[BO] GP will operate in mole-fraction space (x_H2, x_but).")

    ergun_mode = (ergun_alpha is not None)

    space = build_bo_space(ergun_alpha, ergun_beta,
                           ergun_P_atm if ergun_P_atm else 14.696)
    opt = Optimizer(
        dimensions=space, base_estimator="GP",
        acq_func=BO_ACQ_FUNC, n_initial_points=BO_N_INITIAL,
        initial_point_generator="sobol",
        random_state=BO_RANDOM_STATE,
    )

    t_start = time.time()

    for iteration in range(1, BO_MAX_ITERATIONS + 1):
        wait_if_paused(next_condition=iteration, total_conditions=BO_MAX_ITERATIONS)
        if (time.time() - t_start) > BO_WALL_CLOCK_MAX_S:
            log(f"[BO] Wall-clock budget exhausted after {iteration-1} points.")
            break

        # ── Point Proposal ─────────────────────────────────────────────────
        # During initialization (iteration <= BO_N_INITIAL):
        #   "sobol" mode: skopt returns points via opt.ask() as normal.
        #   "fixed" mode: use BO_FIXED_INIT_POINTS directly, bypass opt.ask().
        # Post-init: always use GP-guided opt.ask().
        # In all modes opt.tell() is called after the condition runs, so the GP
        # trains on the same data regardless of how the init point was proposed.

        is_init_phase = (iteration <= BO_N_INITIAL)

        if is_init_phase and BO_INIT_MODE == "fixed":
            _ = opt.ask()  # advance skopt's internal _n_initial_points counter
            molfrac_point = list(BO_FIXED_INIT_POINTS[iteration - 1])
            ok, reason = check_bo_safety(molfrac_point)
            if not ok:
                raise RuntimeError(
                    f"[BO] Fixed init point {iteration} failed safety check: {reason} "
                    f"(point={molfrac_point})"
                )
            log(
                f"[BO] Initialization iteration {iteration}/{BO_N_INITIAL}: "
                f"using fixed point T={molfrac_point[0]:.3f}C, "
                f"x_H2={molfrac_point[1]:.5f}, x_but={molfrac_point[2]:.6f}"
            )
            # pp_point not available for fixed init; will be computed from
            # actual measurements at tell() time below.
            pp_point = None
        else:
            pp_point, molfrac_point = bo_propose_next(
                opt,
                alpha=ergun_alpha, beta=ergun_beta,
                P_atm_psia=ergun_P_atm if ergun_P_atm else 14.696,
            )

        T_C, x_H2, x_but = (float(molfrac_point[0]),
                             float(molfrac_point[1]),
                             float(molfrac_point[2]))
        x_N2 = max(0.0, 1.0 - x_H2 - x_but)

        # ── Ergun-predicted partial pressures (for logging + trigger meta) ─
        if ergun_mode:
            P_up_pred, P_H2_pred, P_but_pred = ergun_molfrac_to_pp(
                T_C, x_H2, x_but, ergun_alpha, ergun_beta,
                ERGUN_FLOW_SCCM, ergun_P_atm)
            log(f"[Ergun] iter {iteration}: Predicted P_up={P_up_pred:.3f} psia  "
                f"P_H2={P_H2_pred:.3f} psia  P_but={P_but_pred:.3f} psia")
        else:
            P_up_pred = P_H2_pred = P_but_pred = None

        cond = bo_point_to_condition(molfrac_point, hold_s=CONDITION_HOLD_S, gc_delay_s=CONDITION_GC_DELAY_S)
        condition_id = f"bo_iter_{iteration:03d}"

        # ── Run the condition (with GC-outage auto-retry) ──────────────────
        # A BO iteration needs all BO_REPLICATES replicates before opt.tell().
        # If a GC outage leaves it short, re-run the SAME point; the de-dup
        # logic below keeps the latest attempt per replicate.
        iter_yields = None
        for attempt in range(1, BO_MAX_ITERATION_ATTEMPTS + 1):
            if attempt > 1:
                log(f"[BO] iter {iteration}: re-running point "
                    f"(attempt {attempt}/{BO_MAX_ITERATION_ATTEMPTS}).")

            extra = {
                "bo_iter":    iteration,
                "bo_point":   molfrac_point,
                "bo_attempt": attempt,
            }
            if ergun_mode:
                extra["ergun_P_up_pred_psia"]  = P_up_pred
                extra["ergun_P_H2_pred_psia"]  = P_H2_pred
                extra["ergun_P_but_pred_psia"] = P_but_pred

            run_condition(
                furnace, mfc, valves, pressure,
                condition=cond, condition_id=condition_id,
                ofat_stage="bayes_opt", ofat_variable="bo",
                candidate_value=f"iter_{iteration:03d}",
                run_role="screen",
                extra_meta=extra,
            )

            # ── Collect results, de-duplicated by replicate ─────────────
            latest_by_rep = {}   # replicate:int -> (run_id:str, yield:float)
            iter_pressures = {}  # pressure_psi readings for this iteration, same run_id-wins dedup as latest_by_rep below
            matched_rows = 0
            for row in load_results_rows():
                if row.get("session_id", "") != SESSION_ID: continue
                if row.get("ofat_stage", "") != "bayes_opt": continue
                if row.get("run_role", "screen") != "screen": continue
                try:
                    if int(row.get("bo_iter", "") or -1) != iteration:
                        continue
                except (KeyError, ValueError):
                    continue
                matched_rows += 1

                run_id = str(row.get("run_id", "")).strip()
                rep_num = None
                if "_rep" in run_id:
                    tail = run_id.rsplit("_rep", 1)[1]
                    if tail.isdigit():
                        rep_num = int(tail)
                if rep_num is None:
                    log(f"[BO] WARNING: iter {iteration} row has unusable "
                        f"run_id={run_id!r}; cannot determine replicate, skipping.")
                    continue

                try:
                    y = float(row["ethane_yield"])
                except (KeyError, ValueError):
                    log(f"[BO] WARNING: iter {iteration} rep {rep_num} "
                        f"(run_id={run_id}) has unparseable ethane_yield; skipping.")
                    continue

                prev = latest_by_rep.get(rep_num)
                if prev is None or run_id > prev[0]:
                    if prev is not None:
                        log(f"[BO] iter {iteration} rep {rep_num}: superseding "
                            f"run_id={prev[0]} (yield={prev[1]:.4f}) with later "
                            f"run_id={run_id} (yield={y:.4f}) -- retried replicate.")
                    latest_by_rep[rep_num] = (run_id, y)

                # Capture per-replicate pressure with run_id-wins dedup so the
                # latest retry's reading is kept. An empty/NA cell just means
                # this replicate won't contribute to the tell-point average.
                try:
                    p_raw = row.get("pressure_psi", "")
                    if p_raw not in ("", None, "NA"):
                        p_val = float(p_raw)
                        prev_p = iter_pressures.get(rep_num)
                        if prev_p is None or run_id > prev_p[0]:
                            iter_pressures[rep_num] = (run_id, p_val)
                except (ValueError, TypeError):
                    pass

            if matched_rows > 0 and not latest_by_rep:
                raise RuntimeError(
                    f"[BO] iter {iteration}: {matched_rows} matching results row(s) "
                    f"but none carry a usable 'run_id'. Replicate de-duplication "
                    f"needs a 'run_id' column in the results CSV -- verify the "
                    f"watcher output schema before relying on this."
                )

            expected_reps = set(range(1, BO_REPLICATES + 1))
            seen_reps     = set(latest_by_rep)

            if seen_reps == expected_reps:
                iter_yields = [latest_by_rep[r][1] for r in sorted(expected_reps)]
                rep_summary = ", ".join(
                    f"rep{r}={latest_by_rep[r][1]:.4f}({latest_by_rep[r][0]})"
                    for r in sorted(expected_reps)
                )
                log(f"[BO] iter {iteration}: complete on attempt "
                    f"{attempt}/{BO_MAX_ITERATION_ATTEMPTS} [{rep_summary}]")
                break

            missing    = sorted(expected_reps - seen_reps)
            unexpected = sorted(seen_reps - expected_reps)
            if attempt < BO_MAX_ITERATION_ATTEMPTS:
                log(f"[BO] iter {iteration} incomplete on attempt {attempt} "
                    f"(have {sorted(seen_reps)}, missing={missing}, "
                    f"unexpected={unexpected}); will re-run the same point.")
                send_telegram_alert(
                    f"[Reactor] BO iter {iteration} incomplete on attempt "
                    f"{attempt}/{BO_MAX_ITERATION_ATTEMPTS} "
                    f"(missing replicates {missing}). Re-running the same point."
                )
            else:
                raise RuntimeError(
                    f"[BO] Incomplete data for iter {iteration} after "
                    f"{BO_MAX_ITERATION_ATTEMPTS} attempts: have replicates "
                    f"{sorted(seen_reps)}, expected {sorted(expected_reps)} "
                    f"(missing={missing}, unexpected={unexpected})"
                )

        mean_y = float(np.mean(iter_yields))
        log(f"[BO] iter {iteration}: mean ethane yield = {mean_y:.4f} "
            f"over {BO_REPLICATES} replicates")

        # Exclude rep 1 from the pressure average: the first-replicate reading
        # is consistently offset from the steady-state value (composition not
        # yet equilibrated through the bed), so we average only rep >= 2. With
        # BO_REPLICATES=3 this is equivalent to "average the last two."
        settled_pressures = [p for r, (_, p) in iter_pressures.items() if r != 1]
        if ergun_mode and settled_pressures:
            P_avg        = sum(settled_pressures) / len(settled_pressures)
            P_H2_actual  = x_H2  * P_avg
            P_but_actual = x_but * P_avg
            tell_point   = [T_C, P_H2_actual, P_but_actual]
            log(f"[Ergun] iter {iteration}: actual P_up avg={P_avg:.3f} psia "
                f"({len(settled_pressures)} readings, rep1 excluded) -> "
                f"P_H2={P_H2_actual:.3f}  P_but={P_but_actual:.3f} psia  "
                f"[pred: P_H2={P_H2_pred:.3f}  P_but={P_but_pred:.3f}]")
        elif ergun_mode:
            # Fallback: no rep>=2 pressure readings — use Ergun prediction.
            # We do NOT fall back to rep 1 even if it logged a value, because
            # the whole reason for this filter is that rep 1 is unreliable.
            n_rep1 = sum(1 for r in iter_pressures if r == 1)
            log(f"[BO] iter {iteration}: WARNING — no rep>=2 pressure readings "
                f"({n_rep1} rep1 reading(s) found but excluded by policy); "
                f"using Ergun-predicted partial pressures for opt.tell().")
            tell_point = [T_C, P_H2_pred, P_but_pred]
        else:
            tell_point = molfrac_point  # legacy mole-fraction mode

        # ── Clip tell_point to skopt's search box ────────────────────────
        # The actual measured P_avg can exceed the Ergun-predicted P_up that
        # built the search box. MFCs in this lab routinely deliver 200–205
        # SCCM against a 200 SCCM commanded total (≈2–3 % overshoot), which
        # gives roughly 5–8 % extra dP through the Forchheimer term and pushes
        # P_up above the value the box was sized for. Without this clip,
        # x_i * P_avg can land slightly outside opt.space's bounds and
        # opt.tell raises ValueError. We clip per-axis to the dimension's
        # bounds; only the X coordinate the GP sees is affected — mean_y
        # and the raw measurements in GC_results.csv are unchanged.
        try:
            T_lo,  T_hi  = opt.space.dimensions[0].bounds
            d1_lo, d1_hi = opt.space.dimensions[1].bounds
            d2_lo, d2_hi = opt.space.dimensions[2].bounds
            tp_T  = max(T_lo,  min(T_hi,  float(tell_point[0])))
            tp_d1 = max(d1_lo, min(d1_hi, float(tell_point[1])))
            tp_d2 = max(d2_lo, min(d2_hi, float(tell_point[2])))
            if (tp_T != tell_point[0]) or (tp_d1 != tell_point[1]) or (tp_d2 != tell_point[2]):
                log(f"[BO] iter {iteration}: tell point clipped to search box. "
                    f"Original {tell_point} -> clipped [{tp_T:.4f}, {tp_d1:.4f}, {tp_d2:.4f}].")
                tell_point = [tp_T, tp_d1, tp_d2]
        except Exception as e:
            log(f"[BO] iter {iteration}: WARNING — tell-point clipping failed: "
                f"{e!r}. Proceeding with original tell_point.")

        # Belt-and-suspenders: the clip above should keep us in-box, but if
        # skopt ever raises for any other reason (NaN in mean_y, schema drift,
        # version mismatch) we'd rather lose this iteration's GP update than
        # escalate the unhandled exception into a reactor shutdown.
        try:
            opt.tell(tell_point, -mean_y)   # MINIMIZE -yield == MAXIMIZE yield
        except ValueError as e:
            log(f"[BO] iter {iteration}: WARNING — opt.tell raised ValueError "
                f"({e!r}). Skipping GP update for this iteration; campaign "
                f"continues with len(opt.yi)={len(opt.yi)} observations.")

        # ── Record the GP's current best-guess optimum for crash-resilience ──
        try:
            best_obs = -min(opt.yi) if opt.yi else None
        except Exception:
            best_obs = None

        try:
            pred = _gp_predicted_optimum(opt)
        except Exception as e:
            pred = None
            log(f"[BO] iter {iteration}: GP-prediction grid search failed: {e!r}. "
                f"Row will be logged as gp_fitted=no.")

        row = {
            "session_id":          SESSION_ID,
            "timestamp_local":     datetime.now().isoformat(timespec="seconds"),
            "bo_iter":             iteration,
            "n_observations":      len(opt.yi),
            "best_observed_yield": f"{best_obs:.6f}" if best_obs is not None else "",
        }

        if pred is None:
            row["gp_fitted"] = "no"
            row["notes"]     = "no GP model yet (init phase) or prediction failed"
        else:
            row["gp_fitted"]            = "yes"
            row["predicted_yield"]      = f"{pred['y_pred']:.6f}"
            row["predicted_yield_std"]  = f"{pred['y_std']:.6f}"
            if ergun_mode:
                T_opt, P_H2_opt, P_but_opt = pred["x"]
                row["search_space"]     = "ergun(T,P_H2,P_but)"
                row["T_C_opt"]          = f"{T_opt:.4f}"
                row["P_H2_opt_psia"]    = f"{P_H2_opt:.4f}"
                row["P_but_opt_psia"]   = f"{P_but_opt:.4f}"
                try:
                    xH2, _, xb = ergun_pp_to_molfrac(
                        T_opt, P_H2_opt, P_but_opt,
                        ergun_alpha, ergun_beta, ERGUN_FLOW_SCCM, ergun_P_atm)
                    P_up_opt, _, _ = ergun_molfrac_to_pp(
                        T_opt, xH2, xb,
                        ergun_alpha, ergun_beta, ERGUN_FLOW_SCCM, ergun_P_atm)
                    row["x_H2_opt"]       = f"{xH2:.6f}"
                    row["x_but_opt"]      = f"{xb:.6f}"
                    row["P_up_opt_psia"]  = f"{P_up_opt:.4f}"
                except Exception as e:
                    row["notes"] = f"Ergun back-conversion failed: {e!r}"
            else:
                T_opt, xH2, xb = pred["x"]
                row["search_space"] = "molfrac(T,x_H2,x_but)"
                row["T_C_opt"]      = f"{T_opt:.4f}"
                row["x_H2_opt"]     = f"{xH2:.6f}"
                row["x_but_opt"]    = f"{xb:.6f}"

        try:
            ensure_bo_predictions_csv(BO_PREDICTIONS_CSV)
            append_bo_prediction_row(BO_PREDICTIONS_CSV, row)
            log(f"[BO] iter {iteration}: predicted optimum logged "
                f"(gp_fitted={row['gp_fitted']}.)"
                )
        except Exception as e:
            log(f"[BO] iter {iteration}: WARNING — could not write predicted-"
                f"optimum row: {e!r}. Campaign continues; row is lost for "
                f"this iteration only.")

        if BO_REFERENCE_EVERY_N and (iteration % BO_REFERENCE_EVERY_N == 0):
            run_reference_condition(
                furnace, mfc, valves, pressure,
                reference_point=REFERENCE_CONDITION,
                stage_name=f"bo_iter_{iteration:03d}",
            )

    # ── End-of-campaign summary ────────────────────────────────────────────
    # Build a JSON-serializable summary so main()'s standby-trigger meta and
    # any caller can record what the campaign concluded. We return BOTH the
    # best directly-observed point (from opt.Xi/yi) and the GP's current
    # posterior-mean optimum with uncertainty. Either field may be None if
    # the campaign exited before any data was collected (best_observed) or
    # before a GP was fit (gp_predicted_optimum, i.e. init-phase-only runs).
    try:
        final_pred = _gp_predicted_optimum(opt)
    except Exception as e:
        log(f"[BO] WARNING: final GP-prediction grid search failed: {e!r}")
        final_pred = None

    if opt.yi:
        best_idx = int(np.argmin(opt.yi))
        best_observed = {
            "x":     [float(v) for v in opt.Xi[best_idx]],
            "yield": -float(opt.yi[best_idx]),   # tell stored -yield
        }
    else:
        best_observed = None

    summary = {
        "session_id":           SESSION_ID,
        "n_observations":       len(opt.yi),
        "search_space":         "ergun(T,P_H2,P_but)" if ergun_mode else "molfrac(T,x_H2,x_but)",
        "best_observed":        best_observed,
        "gp_predicted_optimum": (
            {
                "x":                   final_pred["x"],
                "predicted_yield":     final_pred["y_pred"],
                "predicted_yield_std": final_pred["y_std"],
            } if final_pred else None
        ),
    }

    best_y_str = f"{best_observed['yield']:.6f}" if best_observed else "N/A"
    pred_str   = (
        f"{final_pred['y_pred']:.6f} ± {final_pred['y_std']:.6f}"
        if final_pred else "N/A (no GP model)"
    )
    log(f"[BO] Campaign complete: {len(opt.yi)} observation(s); "
        f"best observed yield = {best_y_str}; gp predicted yield = {pred_str}")
    return summary

# -----------------------------------------------------------------------------
# Main Execution Function
# -----------------------------------------------------------------------------

def main() -> None:
    # Configuration checks first: a configuration error stops here, before the
    # lock, the hardware, or the GC are touched.
    build_reference_condition(REFERENCE_CONDITION, hold_s=CONDITION_HOLD_S, gc_delay_s=CONDITION_GC_DELAY_S)
    validate_bo_bounds()
    validate_fixed_init_points()
    ergun_fit = load_bo_ergun_fit()

    lock_f = acquire_process_lock(LOCK_PATH)
    furnace = FurnaceController(logger=log)
    mfc = MFCController(logger=log, verify=False)
    valves = ValveController(logger=log)
    pressure = PressureController(logger=log)

    try:
        _init_session_id()
        write_current_session_id()
        log(f"[Startup] Session ID = {SESSION_ID}")
        log(f"[Startup] Telegram alerts: "
            f"{'configured' if (TELEGRAM_BOT_TOKEN and TELEGRAM_CHAT_ID) else 'NOT CONFIGURED - operator will not be alerted'}")
        pressure.open()
        log("[Startup] Direct NI-9203 pressure acquisition established")
        valves.open()
        log("[Startup] Direct NI-DAQmx valve control established")
        furnace.open()
        log("[Startup] Direct furnace Modbus connection established")
        mfc.open()
        log("[Startup] Direct MFC serial connection established")
        initial_pressure = read_system_pressure(pressure)
        log(f"[Startup] Initial pressure read = {initial_pressure!r}")

        hydrogen_pretreatment(furnace, mfc, valves, pressure)

        # Pre-campaign equilibration at the reference condition. Establishes steady-state
        # butane inventory before the first BO point so early injections don't bias
        # the first observation. Logged as run_role="reference".
        run_reference_condition(furnace, mfc, valves, pressure,
                                reference_point=REFERENCE_CONDITION,
                                stage_name="pre_optimization_campaign")

        best_conditions = run_bo(furnace, mfc, valves, pressure, ergun_fit=ergun_fit)

        drop_gc_standby_trigger(
            reason="Completed bayes_opt run",
            meta={"source": "bayes_opt", "best_conditions": best_conditions},
        )
        shutdown_mode(furnace, mfc, valves, reason="Completed bayes_opt")

    except Exception as e:
        drop_gc_standby_trigger(
            reason=f"Exception: {e!r}",
            meta={"source": "bayes_opt"},
        )
        try:
            shutdown_mode(furnace, mfc, valves, reason=f"Exception: {e!r}")
        except Exception as shutdown_e:
            log(f"[SHUTDOWN] WARNING: shutdown_mode encountered errors: {shutdown_e!r}")
        raise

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
    time.sleep(0.3)

# -----------------------------------------------------------------------------
# Execution Block
# -----------------------------------------------------------------------------

if __name__ == "__main__":
    main()
