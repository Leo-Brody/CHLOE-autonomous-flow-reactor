"""
controller_ofat.py
==================

Closed-loop Heterogeneous Learning and Optimization Experimentation (CHLOE):
One-Factor-At-a-Time (OFAT) screening controller.

--------
OVERVIEW
--------
This controller script performs the following functionalities:
(1) Controls the reactor hardware directly from Python through four driver modules (furnace_control.py, mfc_control.py,
    valve_control.py, pressure_control.py), exactly as controller_fixed_conditions.py does.
(2) Reads system pressure upstream of the reactor bed (psig + 14.7 = psia) and the actual MFC flows before each GC trigger. If the
    actual H2, N2, or butane flow is less than 50% of its commanded setpoint, the controller raises an error and enters Shutdown Mode.
(3) Schedules GC measurement "triggers" by writing .json files to the shared "Job Files" directory, with the current condition
    (T, commanded and actual flows, pressure), condition ID, replicate number, run_id, session_id, and OFAT stage/candidate. It sends
    one GC Standby trigger when the experiment has ended or if an error has occurred.
(4) Works with the ReportWatcher, which turns processed GC .json files into rows of GC_results.csv and writes the acknowledgement state
    file. An acknowledgement counts only if its session_id and run_id match this run and its timestamp is newer than the trigger.
(5) Runs an adaptive OFAT sweep over temperature, H2 flow, and n-butane flow. Each stage sweeps one variable while the others are
    held at the running best; the candidate with the highest mean ethane yield (GC_results.csv rows from this session only) carries
    forward. N2 is back-calculated so that H2 + n-butane + N2 = TOTAL_FLOW_SCCM.
(6) Sends itself into Shutdown Mode when the sweep is complete, or when any part of the workflow raises an exception. In Shutdown
    Mode the furnace SV is set to SHUTDOWN_FURNACE_C, all MFCs are set to zero except N2 at SHUTDOWN_N2_SCCM, and the valves are set
    to the Close-Valves-other-than-N2 state.

--------------------------------
HIGH-LEVEL EXPERIMENTAL WORKFLOW
--------------------------------
(1) Check the OFAT plan and the reference condition before anything is opened. Plan combinations that would need negative N2 are
    logged here and skipped at run time.
(2) Acquire the process lock (shared with the other CHLOE controllers), write this run's session ID to _current_session.json, and
    open the pressure transmitter, the valves (all relays de-energized at startup), the furnace, and the MFCs. Take an initial
    pressure reading.
(3) Ramp the furnace under flowing N2 (PURGE_N2_SCCM, Nitrogen-open-purge valve state) to HYDROGEN_PRETREATMENT_TEMP, then run the
    H2 pre-treatment (Close-All-Valves-Other-Than-Hydrogen state) with up to GC_REPLICATES GC measurements.
(4) Visit the reference condition once before the first stage.
(5) For each stage in OFAT_PLAN_SCCM: run every feasible candidate (CONDITION_HOLD_S hold, up to GC_REPLICATES GC measurements
    each), read GC_results.csv, require exactly GC_REPLICATES results for every candidate, keep the best candidate, and revisit
    the reference condition.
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
Dropping "pause.flag" into the Intervention folder halts the controller at the next condition boundary (before the next candidate,
or before a reference visit), leaving the reactor holding at its current setpoints so the GC is free for other users. "resume.flag"
continues the campaign; the OFAT state is unchanged. PAUSE_MAX_S auto-resumes the campaign to bound catalyst aging.

---------------------
IMPORTANT CONVENTIONS
---------------------
- User-entered flows (OFAT_START_SCCM, the H2 and n-butane candidates in OFAT_PLAN_SCCM, REFERENCE_CONDITION_SCCM, and the *_SCCM
  constants) are in SCCM and are converted at startup to % of 500 SCCM full scale. The trigger metadata and the candidate_value
  column of GC_results.csv stay in % of full scale, as in earlier OFAT data.
- Stage selection uses only GC_results.csv rows with this run's session_id and the stage's ofat_stage name. Reference visits are
  logged with ofat_stage "<stage>_reference" and are therefore excluded.
- Valve helper functions are named after the legacy LabVIEW VIs they replace (e.g., OpenValves.vi -> open_valves()).

------------------------------------------------------
POSSIBLE TRIP-UPS THAT CAN OCCUR AND HOW TO AVOID THEM
------------------------------------------------------
- Make sure the PC has internet access for Telegram alerts, and that the direct LAN link to the GC-TCD PC is up for the shared folders.
- Make sure COM4 (furnace) and COM7 (MFCs) are not held by another process (SDPROC Control software, a serial terminal, or a
  standalone run of a driver module).
- Make sure no LabVIEW VI is running and no NI MAX test panel is ON for the valve lines or the pressure channel.
- Make sure both cDAQ chassis (cDAQ1 and cDAQ2) are connected and powered; ValveController requires both.
- Make sure a Windows Update is not scheduled during the experiment.
"""

import os, time, json, msvcrt, csv
from datetime import datetime
from pathlib import Path
from collections import defaultdict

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
# OFAT Experimental Design
# -----------------------------------------------------------------------------

# Starting point of the first stage (flows in SCCM; N2 makes up TOTAL_FLOW_SCCM).
OFAT_START_SCCM = {"T_C": 200.0, "H2_sccm": 190.0, "but_sccm": 10.0, "CH4_sccm": 0.0}

# Each stage sweeps one variable while the others are held at the running best.
# Candidates are in degrees C for "T_C" and in SCCM for "H2" and "but".
OFAT_PLAN_SCCM = [
    {
        "stage_name": "temperature",
        "variable": "T_C",
        "candidates": [200, 205, 210, 215, 220, 225],  # degrees C
    },
    {
        "stage_name": "hydrogen",
        "variable": "H2",
        "candidates": [100.0, 122.5, 145.0, 167.5, 190.0],  # SCCM
    },
    {
        "stage_name": "butane",
        "variable": "but",
        "candidates": [10.0, 20.0, 30.0, 40.0],  # SCCM
    },
]

def _convert_ofat_plan(plan_sccm):
    """Convert OFAT_PLAN_SCCM to the internal plan: T_C candidates unchanged,
    H2 / but candidates converted from SCCM to % of full scale."""
    plan = []
    for stage in plan_sccm:
        name, var = stage["stage_name"], stage["variable"]
        if var == "T_C":
            cands = [float(c) for c in stage["candidates"]]
        elif var in ("H2", "but"):
            cands = [sccm_to_mfc_percent(c, f"OFAT stage {name!r} candidate") for c in stage["candidates"]]
        else:
            raise ValueError(f"Unknown OFAT variable {var!r} in stage {name!r} (use T_C, H2, or but)")
        plan.append({"stage_name": name, "variable": var, "candidates": cands})
    return plan

OFAT_START = point_sccm_to_percent(OFAT_START_SCCM, "OFAT_START_SCCM")
OFAT_PLAN = _convert_ofat_plan(OFAT_PLAN_SCCM)

def _fmt_ofat_value(variable: str, value: float) -> str:
    """Human-readable OFAT value for logs."""
    if variable == "T_C":
        return f"{value:.1f} C"
    return f"{value:.3f} %FS ({pct_to_sccm(value):.1f} SCCM)"

# -----------------------------------------------------------------------------
# OFAT Condition-building helper functions
# -----------------------------------------------------------------------------

def build_ofat_condition(current_best: dict, variable: str, candidate_value: float, hold_s: float, gc_delay_s: float) -> dict:
    """Build one OFAT condition such that only the active variable changes. N2 is back-calculated so that total flow stays fixed at TOTAL_PERCENT"""
    cond = {
        "T": current_best["T_C"],
        "H2": current_best["H2"],
        "but": current_best["but"],
        "CH4": 0.0,
        "hold_s": hold_s,
        "gc_delay_s": gc_delay_s,
    }
    if variable == "T_C":
        cond["T"] = candidate_value
    elif variable == "H2":
        cond["H2"] = candidate_value
    elif variable == "but":
        cond["but"] = candidate_value
    else:
        raise ValueError(f"Unknown OFAT variable: {variable}")

    cond["N2"] = TOTAL_PERCENT - cond["H2"] - cond["but"]

    if cond["N2"] < 0:
        raise ValueError(f"Invalid condition: H2={cond['H2']}, but={cond['but']} gives negative N2={cond['N2']}")
    return cond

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

def validate_ofat_plan(plan, initial_best, total_percent):
    """Walk every reachable (stage, candidate) combination from initial_best.
    Returns (infeasible, total_checked):
      - infeasible: list of unique (stage, variable, candidate, H2, but) points where N2 < 0.
      - total_checked: count of unique (stage, variable, candidate, H2, but) tuples evaluated.
    T doesn't affect feasibility, so combos are deduped on (stage, variable, candidate, H2, but).
    Does not raise — caller decides."""
    infeasible = []
    seen_infeasible = set()
    seen_all = set()

    def walk(idx, current_best):
        if idx == len(plan):
            return
        stage = plan[idx]
        var = stage["variable"]
        for c in stage["candidates"]:
            trial = dict(current_best)
            if var in ("T_C", "H2", "but"):
                trial[var] = float(c)
            key = (stage["stage_name"], var, float(c),
                   round(float(trial["H2"]), 6), round(float(trial["but"]), 6))
            seen_all.add(key)
            n2 = total_percent - trial["H2"] - trial["but"]
            if n2 < 0:
                if key not in seen_infeasible:
                    seen_infeasible.add(key)
                    infeasible.append({
                        "stage": stage["stage_name"],
                        "variable": var,
                        "candidate": c,
                        "H2_at_point": trial["H2"],
                        "but_at_point": trial["but"],
                        "implied_N2": n2,
                    })
            else:
                walk(idx + 1, trial)

    walk(0, initial_best)
    return infeasible, len(seen_all)

def filter_feasible_candidates(current_best, variable, candidates, total_percent):
    """Return (feasible, skipped) lists for candidates given the current_best."""
    feasible, skipped = [], []
    for c in candidates:
        trial_H2  = float(c) if variable == "H2"  else float(current_best["H2"])
        trial_but = float(c) if variable == "but" else float(current_best["but"])
        if total_percent - trial_H2 - trial_but >= 0:
            feasible.append(c)
        else:
            skipped.append(c)
    return feasible, skipped

# -----------------------------------------------------------------------------
# Results Loading / OFAT summarization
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

def summarize_stage_results(rows, stage_name, session_id):
    """Group screen runs for one stage by candidate value and average the ethane yield. Reference runs are ignored by requiring that run_role == 'screen'"""
    grouped = defaultdict(list)

    #Includes only rows from the current ofat_stage with the appropriate session ID. run_role == 'screen' excludes inter-stages refernces.
    for row in rows:
        if row.get("session_id", "") != session_id:
            continue
        if row.get("ofat_stage") != stage_name:
            continue
        if row.get("run_role", "screen") != "screen":
            continue

        candidate = round(float(row["candidate_value"]), 6) # rounded so it matches the plan value exactly
        y = float(row["ethane_yield"])
        grouped[candidate].append(y)

    summary = {}
    for candidate, ys in grouped.items():
        summary[candidate] = {
            "n": len(ys),
            "mean_ethane_yield": sum(ys) / len(ys),
            "all_yields": ys,
        }
    return summary

def choose_best_candidate(summary: dict) -> float:
    """Return the candidate value with the highest mean ethane yield"""
    if not summary:
        raise RuntimeError("No OFAT results found for this stage.")
    return max(summary.items(), key=lambda kv: kv[1]["mean_ethane_yield"])[0]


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
# OFAT Experiment Driver
# -----------------------------------------------------------------------------

def run_ofat(furnace, mfc, valves, pressure):
    """Run the full OFAT experimental sequence. Each stage proceeds in the following steps:
    (1) Sweep all feasible candidates in the current stage.
    (2) Read GC results from RESULTS_CSV in the Processed-Files folder.
    (3) Select the candidate with the highest mean ethane yield (this session only, reference visits excluded).
    (4) Fix that candidate's value in current_best.
    (5) Revisit the reference condition before proceeding to the next stage."""

    current_best = dict(OFAT_START)

    for stage in OFAT_PLAN:
        stage_name = stage["stage_name"]
        variable = stage["variable"]
        candidates = stage["candidates"]

        log(f"[OFAT] Starting stage: {stage_name}")

        feasible, skipped = filter_feasible_candidates(current_best, variable, candidates, TOTAL_PERCENT)

        if skipped:
            log(f"[OFAT] Stage {stage_name}: skipping infeasible candidates "
                f"(would give N2 < 0 with current_best={current_best}): {skipped}")
        if not feasible:
            raise RuntimeError(
                f"Stage {stage_name}: no feasible candidates remain with current_best={current_best}"
            )

        for idx, candidate in enumerate(feasible, start=1):
            wait_if_paused(label=f"{stage_name} candidate {idx}/{len(feasible)}")
            cond = build_ofat_condition(
                current_best=current_best,
                variable=variable,
                candidate_value=candidate,
                hold_s=CONDITION_HOLD_S,
                gc_delay_s=CONDITION_GC_DELAY_S,
                )

            condition_id = f"{stage_name}_{idx}"

            run_condition(
                furnace, mfc, valves, pressure,
                condition=cond,
                condition_id=condition_id,
                ofat_stage=stage_name,
                ofat_variable=variable,
                candidate_value=candidate,
                run_role="screen",
                )

        rows = load_results_rows()
        summary = summarize_stage_results(rows, stage_name=stage_name, session_id=SESSION_ID,)

        # (1) every candidate must have results and (2) each must have the expected number of replicates before the handoff.
        observed = set(summary.keys())
        expected = set(round(float(c), 6) for c in feasible)
        if observed != expected:
            missing = expected - observed
            extra = observed - expected
            raise RuntimeError(f"Stage {stage_name} result mismatch. Missing={sorted(missing)}, Extra={sorted(extra)}")

        for candidate, stats in summary.items():
            if stats["n"] != GC_REPLICATES:
                raise RuntimeError(f"Incomplete data for stage {stage_name}: candidate {candidate} has n={stats['n']}, expected {GC_REPLICATES}")
        best_value = choose_best_candidate(summary)
        current_best[variable] = best_value
        log(f"[OFAT] Best {variable} for stage {stage_name} = {_fmt_ofat_value(variable, best_value)}")
        wait_if_paused(label=f"reference visit after the {stage_name} stage")
        run_reference_condition(furnace, mfc, valves, pressure, reference_point=REFERENCE_CONDITION, stage_name=stage_name,)

    current_best["N2"] = TOTAL_PERCENT - current_best["H2"] - current_best["but"]
    log("[OFAT] Final best: T={:.1f} C, H2={:.1f}, but={:.1f}, N2={:.1f} SCCM".format(
        current_best["T_C"], pct_to_sccm(current_best["H2"]),
        pct_to_sccm(current_best["but"]), pct_to_sccm(current_best["N2"])))
    return current_best

# -----------------------------------------------------------------------------
# Main Execution Function
# -----------------------------------------------------------------------------

def main() -> None:
    # Configuration checks first: a plan error stops here, before the lock,
    # the hardware, or the GC are touched.
    build_reference_condition(REFERENCE_CONDITION, hold_s=CONDITION_HOLD_S, gc_delay_s=CONDITION_GC_DELAY_S)
    problems, total_checked = validate_ofat_plan(OFAT_PLAN, initial_best=OFAT_START, total_percent=TOTAL_PERCENT)
    if problems:
        log(f"[OFAT] Plan has {len(problems)} unique infeasible combinations out of {total_checked} total unique conditions")
        for p in problems:
            log(
                f"[OFAT]   stage={p['stage']} var={p['variable']} "
                f"candidate={p['candidate']} at H2={p['H2_at_point']} "
                f"but={p['but_at_point']} -> N2={p['implied_N2']}"
                )
        log("[OFAT] Runtime filter will skip these with logs.")
    else:
        log(f"[OFAT] Plan validated: all {total_checked} unique combinations feasible")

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
        # butane inventory before the first screen point so early injections don't bias
        # the first stage. Logged as run_role="reference" (excluded from stage selection).
        run_reference_condition(furnace, mfc, valves, pressure,
                                reference_point=REFERENCE_CONDITION,
                                stage_name="pre_optimization_campaign")

        best_conditions = run_ofat(furnace, mfc, valves, pressure)

        drop_gc_standby_trigger(
            reason="Completed ofat run",
            meta={"source": "ofat", "best_conditions": best_conditions},
        )
        shutdown_mode(furnace, mfc, valves, reason="Completed ofat")

    except Exception as e:
        drop_gc_standby_trigger(
            reason=f"Exception: {e!r}",
            meta={"source": "ofat"},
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
