r"""
report_watcher.py
=================

Closed-loop Heterogeneous Learning and Optimization Experimentation (CHLOE): ReportWatcher.

--------
OVERVIEW
--------
This watcher runs on the reactor PC next to the controller (controller_fixed_conditions.py, controller_ofat.py, or controller_bo.py;
main_launcher.py starts both). It is the downstream quantification and GC "handshake" component:
(1) It monitors the shared Processed-Files folder (on the GC-TCD PC) for new processed JSON files written by gc_data_processing.py.
(2) It converts the integrated GC-TCD areas in each processed JSON to volumetric fractions with the response factors below, and
    calculates the carbon-basis results (carbon %, conversion, ethane yield) and the molar/carbon balances.
(3) It appends one row per processed JSON to GC_results.csv (the durable results log) and to GC_results.xlsx (a convenience mirror).
    The controllers read GC_results.csv to choose the next OFAT point or to give the BO optimizer its result.
(4) It writes the acknowledgement ("ACK") to _watcher_state.json: last_seen_run_id, last_seen_session_id, and last_seen_epoch.
    The controller accepts an ACK only if the run_id and session_id match its trigger and the epoch is newer than the trigger.
(5) It archives each processed JSON to "processed file\YYYY-MM-DD" only AFTER its row is in the CSV.

---------------------------------
SESSION AND ACKNOWLEDGEMENT RULES
---------------------------------
- At startup the watcher waits up to STARTUP_SESSION_WAIT_S for the controller to write a fresh _current_session.json. Processed JSONs
  that are older than the watcher start and do not belong to that session are moved to "processed file\stale_before_session"
  without being logged.
- The ACK carries the session_id written in the processed JSON itself (job_meta.session_id). If the watcher restarts in the middle
  of a run, ACKs for the running controller are therefore still accepted.
- The ACK is written only for JSONs of the active session, and never moves back to an older run_id of the same session. A late
  result from an abandoned (retried) trigger, or from a previous session, is logged to the CSV with its own session_id but cannot
  overwrite the ACK the controller is waiting for.
- A processed JSON whose content cannot be processed (bad JSON, no "areas") for BAD_FILE_GRACE_S is moved to
  "processed file\failed" and is NOT acknowledged, so it cannot block the files behind it. The controller then sees a missing ACK
  (Telegram alert, extended wait, retry.flag). File-access errors (for example, GC_results.csv locked by Excel) are retried
  without a time limit.
- Control files (_watcher_state.json, _current_session.json, ergun_fit.json) are never treated as processed JSONs.

----------------------
NOTES ON DATA LOGGING
----------------------
- The CSV is treated as the primary durable results log, the Excel sheet is only a convenience mirror. If the Excel sheet is open/locked,
  CSV writing still proceeds and the Excel mirror is disabled for the rest of the watcher run.
- JSON files are archived only after results have been logged.
- Duplicate protection: a JSON whose file name is already in the CSV is not appended again (for example, if the watcher restarted
  after logging a file but before archiving it).
- Flows in job_meta are in % of MFC full scale (FULL_SCALE_SCCM, imported from mfc_control.py so that the controllers and the
  watcher use one value). They are converted to SCCM for the CSV.

------------------------------------------------------
POSSIBLE TRIP-UPS THAT CAN OCCUR AND HOW TO AVOID THEM
------------------------------------------------------
- The quality of the data is only as good as the autointegration performed by ChemStation. Therefore, check the calibration table of the
  PlasticGasAuto-B method (or whatever method is being used for the GC data acquisition) and ensure that all relevant peaks can be properly
  identified and integrated.
- This script hinges upon the direct LAN cable connection to the GC-TCD PC. The shared folders live on 192.168.253.2.
- Do not keep GC_results.csv open in Excel during a run: Excel locks the file, and no new results (or ACKs) are written until it is closed.
"""

import json, os, shutil, time, msvcrt, csv
from datetime import datetime
from pathlib import Path
from openpyxl import Workbook, load_workbook

from mfc_control import FULL_SCALE_SCCM   # 100 %FS in SCCM; same value the controllers use

# -----------------------------------------------------------------------------
# Logging / process lock to prevent duplicate processes and track output
# -----------------------------------------------------------------------------

PID = os.getpid()

def log(msg):
    ts = datetime.now().isoformat(sep=' ', timespec='seconds')
    text = f"[pid={PID}],{ts}: {msg}"
    try:
        print(text, flush=True)
    except UnicodeEncodeError:
        print(text.encode("ascii", errors="replace").decode("ascii"), flush=True)

LOCK_PATH = Path(r"C:\Scripts\LabVIEW control\.ReportWatcher.lock") # Separate from the controller lock (.Controller.lock)
LOCK_PATH.parent.mkdir(parents = True, exist_ok=True)
_lock_f = open(LOCK_PATH, "w")

try:
    msvcrt.locking(_lock_f.fileno(), msvcrt.LK_NBLCK,1)
except OSError:
    raise RuntimeError("Another reactor ReportWatcher script instance is already running")

# -----------------------------------------------------------------------------
# User-Configurable Paths
# -----------------------------------------------------------------------------

PROCESSED_DIR = Path(r"\\192.168.253.2\Processed-Files") 
ARCHIVE_DIR = PROCESSED_DIR / "processed file"      # Folder where already-handled JSON files are archived.
STATE_PATH = PROCESSED_DIR / "_watcher_state.json"  # heartbeat/state file for main script
RESULTS_CSV = PROCESSED_DIR / "GC_results.csv"      # Durable tabular results log.
RESULTS_XLSX = PROCESSED_DIR / "GC_results.xlsx"    # Convenience Excel mirror of the CSV results. CSV remains the source of the true results.
STALE_DIR = ARCHIVE_DIR / "stale_before_session"    #For checking whether stale/unarchived JSONS are present before logging into CSV/Exce results. 
FAILED_DIR = ARCHIVE_DIR / "failed"                 # Processed JSONs whose content could not be processed (not logged, not acknowledged).
SESSION_TIME_TOL_S = 5.0
CURRENT_SESSION_ID_PATH = PROCESSED_DIR / "_current_session.json"
ERGUN_FIT_PATH = PROCESSED_DIR / "ergun_fit.json"   # Written by ergun_pressure_calibration.py, read by controller_bo.py. Never processed here.

# -----------------------------------------------------------------------------
# Watcher Timing and File Movement Settings
# -----------------------------------------------------------------------------

POLL_S = 2.0 # Scan interval.
SETTLE_S = 0.5 # Brief settle time after detection.
MAX_MOVE_RETRIES = 30 # Number of retries for archiving across network/shared folders.
MOVE_RETRY_SLEEP_S = 0.5 # Time delay between archive retries.
EXCEL_MIRROR_ENABLED = True 
SESSION_FRESHNESS_TOL_S = 10.0  # How far before watcher start a _current_session.json may have been written and still count as the active session.
STARTUP_SESSION_WAIT_S = 60.0   # At startup, wait this long for the controller to write a fresh _current_session.json before processing any file.
BAD_FILE_GRACE_S = 120.0        # A processed JSON whose content fails processing for this long is moved to FAILED_DIR.

# -----------------------------------------------------------------------------
# GC Data Quantification Constants and Conversion Factors
# -----------------------------------------------------------------------------

MOLAR_FLOW_CONVERSION = 1.0 / (22.4*1000.00) # Conversion of SCCM to moles/min

#MFC Calibrations Points (be sure to provide date of most recent calibration): commanded SCCM --> flow-meter measured SCCM.
BUTANE_CAL_POINTS = [(10.0, 12.20), (20.0, 22.73), (30.0, 31.27), (40.0, 43.97), (50.0, 54.00)] #Obtained from Updated_MFC_Calibrations.xlsx 04-20-2026

#Defined as (Volumetric Fraction)/Area
TCD_RESPONSE_FACTORS = {
    "H2": 0.000139848,
    "ethane": 0.00000216102000164824,
    "propane": 0.00000252961547315193,
    "n-butane": 0.00000290929403071051,
    "methane": 0.00000648786,
}

#Species order is consistently used for raw area columns, volumetric fraction columns, and result-row assembly.
SPECIES_ORDER = [
    "H2", "ethane", "propane", "n-butane", "methane"
]

# -----------------------------------------------------------------------------
# Utility Helper Functions
# -----------------------------------------------------------------------------

def now_iso():
    """Return local timestamp in ISO format with second precision"""
    return datetime.now().isoformat(timespec="seconds")

def safe_write_json(path: Path, payload: dict):
    """Atomically write a JSON file by writing to a temporary file first and then replacing the target. This is used for the watcher heartbeat/state file so the
    controller never sees a partially written JSON."""
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    tmp.replace(path)

def is_ready_file(path: Path) -> bool:
    """Return True if file looks 'stable' enough to move. Current readiness check: (1) the file exists and (2) the file can be opened for reading. This mainly guards
    against trying to handle a JSON while another process is still writing it.""" 
    if not path.exists():
        return False
    try:
        with path.open("rb") as f:
            f.read(1)
        return True
    except OSError:
        return False

# -----------------------------------------------------------------------------
# Archival Helper Function
# -----------------------------------------------------------------------------

def archive_one(src: Path) -> Path:
    """Move a processed JSON file into the archive directory using collision-safe naming and retry logic.
       Archive layout: ARCHIVE_DIR / YYYY-MM-DD / filename.json.
       If a same-name file already exists in that day's folder, a time suffix is appended to preserve both files."""
    ARCHIVE_DIR.mkdir(parents=True, exist_ok=True)

    # Date-based archive subfolders keep the folder from becoming messy.
    day_dir = ARCHIVE_DIR / datetime.now().strftime("%Y-%m-%d")
    day_dir.mkdir(parents=True, exist_ok=True)

    dst = day_dir / src.name
    if dst.exists():
        stem = src.stem
        suffix = src.suffix
        dst = day_dir / f"{stem}_{datetime.now().strftime('%H%M%S')}{suffix}"

    # Retry loop helps with brief network / file-lock hiccups.
    for _ in range(MAX_MOVE_RETRIES):
        try:
            shutil.move(str(src), str(dst))
            return dst
        except Exception:
            time.sleep(MOVE_RETRY_SLEEP_S)

    raise RuntimeError(f"Failed to move {src} to archive after retries.")

# -----------------------------------------------------------------------------
# Quarantine Stale JSON Helper Function
# -----------------------------------------------------------------------------

def quarantine_stale_json(src: Path) -> Path:
    """Move stale pre-session JSONs out of the live Processed-Files folder without logging them."""
    STALE_DIR.mkdir(parents=True, exist_ok=True)

    day_dir = STALE_DIR / datetime.now().strftime("%Y-%m-%d")
    day_dir.mkdir(parents=True, exist_ok=True)

    dst = day_dir / src.name
    if dst.exists():
        stem = src.stem
        suffix = src.suffix
        dst = day_dir / f"{stem}_{datetime.now().strftime('%H%M%S')}{suffix}"

    for _ in range(MAX_MOVE_RETRIES):
        try:
            shutil.move(str(src), str(dst))
            return dst
        except Exception:
            time.sleep(MOVE_RETRY_SLEEP_S)

    raise RuntimeError(f"Failed to quarantine stale JSON {src} after retries.")

def quarantine_failed_json(src: Path) -> Path:
    """Move a processed JSON whose content could not be processed out of the live Processed-Files folder (not logged, not acknowledged)."""
    day_dir = FAILED_DIR / datetime.now().strftime("%Y-%m-%d")
    day_dir.mkdir(parents=True, exist_ok=True)

    dst = day_dir / src.name
    if dst.exists():
        dst = day_dir / f"{src.stem}_{datetime.now().strftime('%H%M%S')}{src.suffix}"

    for _ in range(MAX_MOVE_RETRIES):
        try:
            shutil.move(str(src), str(dst))
            return dst
        except Exception:
            time.sleep(MOVE_RETRY_SLEEP_S)

    raise RuntimeError(f"Failed to quarantine unprocessable JSON {src} after retries.")

# -----------------------------------------------------------------------------
# Watcher State and Acknowledgement Heatbeat Generator
# -----------------------------------------------------------------------------

# The controllers (controller_*.py) use the file generated by these helper functions as its processed-JSON acknowledgement heartbeat.
# Every successful processed + archived JSON updates the last_seen_epoch and run_id.
def update_state(*, last_seen_file: str, last_seen_epoch: float, total_seen: int,
                 last_seen_run_id: str = "", last_seen_session_id: str = ""):
    safe_write_json(
        STATE_PATH,
        {
            "watcher": "processed_files_watcher",
            "updated_local": now_iso(),
            "last_seen_file": last_seen_file,
            "last_seen_epoch": last_seen_epoch,
            "last_seen_run_id": last_seen_run_id,
            "last_seen_session_id": last_seen_session_id,
            "total_seen": total_seen,
            "error": "",
        },
    )

def read_watcher_state(path: Path = STATE_PATH) -> dict:
    """Return the current watcher state payload, or {} if unavailable/corrupt."""
    try:
        with path.open("r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}

def write_error_state(err: Exception):
    """Record an error in the state file without changing the last ACK."""
    prev = read_watcher_state()
    safe_write_json(
        STATE_PATH,
        {
            "watcher": "processed_files_watcher",
            "updated_local": now_iso(),
            "last_seen_file": prev.get("last_seen_file", ""),
            "last_seen_epoch": (prev.get("last_seen_epoch", 0.0)),
            "last_seen_run_id": prev.get("last_seen_run_id", ""),
            "last_seen_session_id": prev.get("last_seen_session_id", ""),
            "total_seen": prev.get("total_seen", 0),
            "error": repr(err),
        },
    )

def should_ack(run_id: str, json_session_id: str, expected_session_id: str) -> tuple[bool, str]:
    """Decide whether a logged JSON may update the ACK in the state file. Returns (ok, reason).
    (1) If the active session is known, only JSONs of that session are acknowledged.
    (2) Within a session the ACK never moves back to an older run_id. run_ids start with the trigger
        timestamp (YYYYMMDD_HHMMSS_ffffff), so string order is time order. A late result from an
        abandoned (retried) trigger therefore cannot overwrite the ACK of the newer trigger."""
    if expected_session_id and json_session_id != expected_session_id:
        return False, f"session_id {json_session_id!r} is not the active session {expected_session_id!r}"
    prev = read_watcher_state()
    prev_run_id = str(prev.get("last_seen_run_id", ""))
    if (str(prev.get("last_seen_session_id", "")) == json_session_id
            and prev_run_id and run_id < prev_run_id):
        return False, f"run_id is older than the last acknowledged run_id {prev_run_id!r}"
    return True, ""

def load_processed_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)

def read_current_session_info(path: Path = CURRENT_SESSION_ID_PATH) -> dict:
    """Return {'session_id': str, 'written_epoch': float}. Empty on failure."""
    try:
        with path.open("r", encoding="utf-8") as f:
            payload = json.load(f)
        return {
            "session_id": str(payload.get("session_id", "")),
            "written_epoch": float(payload.get("written_epoch", 0.0)),
        }
    except Exception:
        return {"session_id": "", "written_epoch": 0.0}

def payload_session_id(payload: dict) -> str:
    """Extract session_id from a processed JSON payload."""
    job_meta = payload.get("job_meta", {}) or {}
    return str(job_meta.get("session_id", ""))

# -----------------------------------------------------------------------------
# GC Data Quantification Helper Functions
# -----------------------------------------------------------------------------

def areas_to_vol_fractions(areas:dict) -> dict:
    """Convert raw integrated TCD areas into volumetric fractions. 
       Convention used here: vol_frac = area*RF
       These volumetric fractions are NOT normalized after RF correction since other gases contribute that are not directly processed (e.g., N2)
       Missing species are treated as 0.0"""
    vol_fracs ={}

    for sp in SPECIES_ORDER:
        area = float(areas.get(sp, 0.0))
        rf = TCD_RESPONSE_FACTORS.get(sp)
        if rf is None:
            raise KeyError(f"No response factor provided for species '{sp}'")
        vol_fracs[sp] = area*rf
    return vol_fracs

def percent_of_500_to_sccm(value_percent: float) -> float:
    """Convert a percentage of the full-scale 500 SCCM flow basis into SCCM."""
    return (float(value_percent) / 100.0)*FULL_SCALE_SCCM

def calibrated_butane_sccm(commanded_sccm: float) -> float:
    """Return the flow-meter-calibrated butane flow for a given commanded SCCM.
       Uses piecewise linear interpolation between BUTANE_CAL_POINTS. For commanded
       values outside the calibrated range, clamps to the nearest endpoint's slope
       (i.e., flat extrapolation of the local ratio)."""
    x = float(commanded_sccm)
    pts = BUTANE_CAL_POINTS

    if x <= pts[0][0]:
        # Below smallest calibration point: use the first point's ratio
        return x * (pts[0][1] / pts[0][0]) if pts[0][0] > 0 else 0.0
    if x >= pts[-1][0]:
        # Above largest: use the last point's ratio
        return x * (pts[-1][1] / pts[-1][0])

    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        if x0 <= x <= x1:
            frac = (x - x0) / (x1 - x0)
            return y0 + frac * (y1 - y0)

    return x  # should be unreachable

def extract_condition_metadata(payload: dict) -> dict:
    """Extract controller metadata from the processed JSON and convert flow % values into SCCM.
       Expected metadata source: payload["job_meta"]
       Returns: temperature, pressure, reactant setpoint flows (H2, butane, N2) in SCCM, actual flow rates in SCCM, P_H2_over_P_but proxy (implemented as H2_sccm / but_sccm)"""
    job_meta = payload.get("job_meta", {}) or {}
    flows_pct = job_meta.get("flows", {}) or {}
    actual_flows_pct = job_meta.get("actual_flows", {}) or {}

    T_C = float(job_meta.get("T_C", 0.0))
    raw_pressure = job_meta.get("pressure_psi", "")
    if raw_pressure in ("", None, "NA"):
        pressure_psi = ""
    else:
        pressure_psi = float(raw_pressure)

    #Commanded flows (%FS -> SCCM)
    H2_pct = float(flows_pct.get("H2", 0.0))
    but_pct = float(flows_pct.get("but", 0.0))
    N2_pct = float(flows_pct.get("N2", 0.0))

    H2_sccm = percent_of_500_to_sccm(H2_pct)
    but_sccm = percent_of_500_to_sccm(but_pct)
    N2_sccm = percent_of_500_to_sccm(N2_pct)

    # Actual flows (%FS -> SCCM)
    actual_H2_pct = float(actual_flows_pct.get("H2", 0.0))
    actual_but_pct = float(actual_flows_pct.get("but", 0.0))
    actual_N2_pct = float(actual_flows_pct.get("N2", 0.0))

    actual_H2_sccm = percent_of_500_to_sccm(actual_H2_pct)
    actual_but_sccm = percent_of_500_to_sccm(actual_but_pct)
    actual_N2_sccm = percent_of_500_to_sccm(actual_N2_pct)

    if abs(but_sccm) > 1e-12:
        p_h2_p_but = H2_sccm / but_sccm
    else:
        p_h2_p_but = ""
    
    if abs(actual_but_sccm) > 1e-12:
        actual_p_h2_p_but = actual_H2_sccm / actual_but_sccm
    else:
        actual_p_h2_p_but = ""
    
    return {
        "T_C": T_C,
        "pressure_psi": pressure_psi,
        "flow_H2_sccm": H2_sccm,
        "flow_but_sccm": but_sccm,
        "flow_N2_sccm": N2_sccm,
        "P_H2_over_P_but": p_h2_p_but,
        "actual_flow_H2_sccm": actual_H2_sccm,
        "actual_flow_but_sccm": actual_but_sccm,
        "actual_flow_N2_sccm": actual_N2_sccm,
        "actual_P_H2_over_P_but": actual_p_h2_p_but,
    }

def vol_fracs_to_c_fracs(vol_fracs: dict) -> dict:
    """Convert hydrocarbon volumetric fractions into carbon-weighted quantities on a butane-carbon basis and generate normalized carbon percentages.

       Carbon weighting used:
       - n-butane: 1.00
       - propane: 0.75
       - ethane: 0.50
       - methane: 0.25
       
       Returns both unnormalized carbon-weighted fractions (cfrac_*) and normalized carbon percentages (cpercent_*)
       Also computes:
       - butane conversion = 1 - cpercent_n-butane
       - ethane yield = cpercent_ethane"""
    cfrac_butane = float(vol_fracs.get("n-butane", 0.0))
    cfrac_propane = 0.75*float(vol_fracs.get("propane", 0.0))
    cfrac_ethane = 0.5*float(vol_fracs.get("ethane", 0.0))
    cfrac_methane = 0.25*float(vol_fracs.get("methane", 0.0))

    total_cfrac = cfrac_butane + cfrac_propane + cfrac_ethane + cfrac_methane

    if total_cfrac > 0:
        cpercent_butane = cfrac_butane / total_cfrac
        cpercent_propane = cfrac_propane / total_cfrac
        cpercent_ethane = cfrac_ethane / total_cfrac
        cpercent_methane = cfrac_methane / total_cfrac
    else:
        cpercent_butane = 0.0
        cpercent_propane = 0.0
        cpercent_ethane = 0.0
        cpercent_methane = 0.0
    
    butane_conversion = 1.0 - cpercent_butane
    ethane_yield = cpercent_ethane

    return {
        "cfrac_n-butane": cfrac_butane,
        "cfrac_propane": cfrac_propane,
        "cfrac_ethane": cfrac_ethane,
        "cfrac_methane": cfrac_methane,
        "cfrac_total": total_cfrac,
        "cpercent_n-butane": cpercent_butane,
        "cpercent_propane": cpercent_propane,
        "cpercent_ethane": cpercent_ethane,
        "cpercent_methane": cpercent_methane,
        "butane_conversion": butane_conversion,
        "ethane_yield": ethane_yield,
    }

def compute_molar_balance_data(meta: dict, vol_fracs: dict) -> dict:
    """Compute inlet/outlet molar flow quantities and carbon balance (c_balance).
       Basis:
       - Feed flows come from controller metadata (SCCM -> mol/min)
       - Outlet species moles are estimated from: species_vol_frac * total_flow * SCCM_to_mol/min
       - Carbon balance compares total outlet carbon flow against inlet carbon from butane feed
       
       Returns:
       - molar inlet/outlet terms
       - total outlet carbon flow
       - c_balance (commanded flow basis)
       - actual_c_balance (actual MFC readback basis)"""
    
    #Command Basis
    h2_flow = float(meta.get("flow_H2_sccm", 0.0))
    but_flow = float(meta.get("flow_but_sccm", 0.0))
    n2_flow = float(meta.get("flow_N2_sccm", 0.0))
    total_flow = h2_flow + but_flow + n2_flow

    # Actual basis
    actual_h2_flow = float(meta.get("actual_flow_H2_sccm", 0.0))
    actual_but_flow = float(meta.get("actual_flow_but_sccm", 0.0))
    actual_n2_flow = float(meta.get("actual_flow_N2_sccm", 0.0))
    actual_total_flow = actual_h2_flow + actual_but_flow + actual_n2_flow

    butane_volfrac = float(vol_fracs.get("n-butane", 0.0))
    propane_volfrac = float(vol_fracs.get("propane", 0.0))
    ethane_volfrac = float(vol_fracs.get("ethane", 0.0))
    methane_volfrac = float(vol_fracs.get("methane", 0.0))

    #Command-basis Inlet
    mole_butane_in_per_min = but_flow*MOLAR_FLOW_CONVERSION

    #Command-basis Outlet
    mol_butane_out_per_min = MOLAR_FLOW_CONVERSION*butane_volfrac*total_flow
    mol_propane_out_per_min = MOLAR_FLOW_CONVERSION*propane_volfrac*total_flow
    mol_ethane_out_per_min = MOLAR_FLOW_CONVERSION*ethane_volfrac*total_flow
    mol_methane_out_per_min = MOLAR_FLOW_CONVERSION*methane_volfrac*total_flow

    total_moles_C_out_per_min = (
        4.0*mol_butane_out_per_min
        + 3.0*mol_propane_out_per_min
        + 2.0*mol_ethane_out_per_min
        + 1.0*mol_methane_out_per_min
    )

    denom = 4.0*mole_butane_in_per_min
    if denom > 1e-12:
        c_balance = (total_moles_C_out_per_min / denom)
    else:
        c_balance = ""
    
    # Actual-basis inlet
    actual_mole_butane_in_per_min = actual_but_flow * MOLAR_FLOW_CONVERSION

    # Actual-basis outlet
    actual_mol_butane_out_per_min = MOLAR_FLOW_CONVERSION * butane_volfrac * actual_total_flow
    actual_mol_propane_out_per_min = MOLAR_FLOW_CONVERSION * propane_volfrac * actual_total_flow
    actual_mol_ethane_out_per_min = MOLAR_FLOW_CONVERSION * ethane_volfrac * actual_total_flow
    actual_mol_methane_out_per_min = MOLAR_FLOW_CONVERSION * methane_volfrac * actual_total_flow

    actual_total_moles_C_out_per_min = (
        4.0 * actual_mol_butane_out_per_min
        + 3.0 * actual_mol_propane_out_per_min
        + 2.0 * actual_mol_ethane_out_per_min
        + 1.0 * actual_mol_methane_out_per_min
    )

    # Calibration-corrected basis (commanded butane flow corrected via bubble-meter calibration curve)
    cal_but_flow = calibrated_butane_sccm(but_flow)
    cal_total_flow = h2_flow + cal_but_flow + n2_flow

    cal_mole_butane_in_per_min = cal_but_flow * MOLAR_FLOW_CONVERSION

    cal_mol_butane_out_per_min  = MOLAR_FLOW_CONVERSION * butane_volfrac  * cal_total_flow
    cal_mol_propane_out_per_min = MOLAR_FLOW_CONVERSION * propane_volfrac * cal_total_flow
    cal_mol_ethane_out_per_min  = MOLAR_FLOW_CONVERSION * ethane_volfrac  * cal_total_flow
    cal_mol_methane_out_per_min = MOLAR_FLOW_CONVERSION * methane_volfrac * cal_total_flow

    cal_total_moles_C_out_per_min = (
        4.0 * cal_mol_butane_out_per_min
        + 3.0 * cal_mol_propane_out_per_min
        + 2.0 * cal_mol_ethane_out_per_min
        + 1.0 * cal_mol_methane_out_per_min
    )

    cal_denom = 4.0 * cal_mole_butane_in_per_min
    if cal_denom > 1e-12:
        c_balance_cal_corrected = cal_total_moles_C_out_per_min / cal_denom
    else:
        c_balance_cal_corrected = ""

    actual_denom = 4.0 * actual_mole_butane_in_per_min
    if actual_denom > 1e-12:
        actual_c_balance = actual_total_moles_C_out_per_min / actual_denom
    else:
        actual_c_balance = ""
    
    return {
        "mol_butane_in_per_min": mole_butane_in_per_min,
        "mol_butane_out_per_min": mol_butane_out_per_min,
        "mol_propane_out_per_min": mol_propane_out_per_min,
        "mol_ethane_out_per_min": mol_ethane_out_per_min,
        "mol_methane_out_per_min": mol_methane_out_per_min,
        "total_moles_C_out_per_min": total_moles_C_out_per_min,
        "c_balance": c_balance,
        "actual_flow_H2_sccm": actual_h2_flow,
        "actual_flow_but_sccm": actual_but_flow,
        "actual_flow_N2_sccm": actual_n2_flow,
        "actual_mole_butane_in_per_min": actual_mole_butane_in_per_min,
        "actual_mol_butane_out_per_min": actual_mol_butane_out_per_min,
        "actual_mol_propane_out_per_min": actual_mol_propane_out_per_min,
        "actual_mol_ethane_out_per_min": actual_mol_ethane_out_per_min,
        "actual_mol_methane_out_per_min": actual_mol_methane_out_per_min,
        "actual_total_moles_C_out_per_min": actual_total_moles_C_out_per_min,
        "actual_c_balance": actual_c_balance,
        "cal_flow_but_sccm": cal_but_flow,
        "cal_mole_butane_in_per_min": cal_mole_butane_in_per_min,
        "cal_mol_butane_out_per_min": cal_mol_butane_out_per_min,
        "cal_mol_propane_out_per_min": cal_mol_propane_out_per_min,
        "cal_mol_ethane_out_per_min": cal_mol_ethane_out_per_min,
        "cal_mol_methane_out_per_min": cal_mol_methane_out_per_min,
        "cal_total_moles_C_out_per_min": cal_total_moles_C_out_per_min,
        "c_balance_cal_corrected": c_balance_cal_corrected,
    }

# -----------------------------------------------------------------------------
# Results Row and Schema Helper Functions
# -----------------------------------------------------------------------------

def build_result_row(source_json_name: str, payload: dict, areas: dict, vol_fracs: dict) -> list:
    """Assemble one flat results row for CSV/Excel output containing:
       - bookkeeping/condition identifiers
       - OFAT metadata
       - condition values
       - raw GC areas
       - volumetric fractions
       - carbon-basis quantities
       - molar-balance quantities
       
       Column order must remain consistent with CSV header()"""
    meta = extract_condition_metadata(payload)
    cdata = vol_fracs_to_c_fracs(vol_fracs)
    mdata = compute_molar_balance_data(meta, vol_fracs)
    job_meta = payload.get("job_meta", {}) or {}

    row = [
        now_iso(),
        source_json_name,
        str(job_meta.get("session_id", "")),
        str(payload.get("condition_id", "")),
        str(payload.get("run_id", "")),
        str(payload.get("replicate", 0)),
        str(job_meta.get("ofat_stage", "")),
        str(job_meta.get("ofat_variable", "")),
        job_meta.get("candidate_value", ""),
        job_meta.get("bo_iter", ""),
        meta["T_C"],
        meta["pressure_psi"],
        meta["flow_H2_sccm"],
        meta["flow_but_sccm"],
        meta["flow_N2_sccm"],
        meta["P_H2_over_P_but"],
        meta["actual_flow_H2_sccm"],
        meta["actual_flow_but_sccm"],
        meta["actual_flow_N2_sccm"],
        meta["actual_P_H2_over_P_but"],
    ]
    row += [float(areas.get(sp, 0.0)) for sp in SPECIES_ORDER]
    row += [vol_fracs[sp] for sp in SPECIES_ORDER]
    row += [
        cdata["cfrac_n-butane"],
        cdata["cfrac_propane"],
        cdata["cfrac_ethane"],
        cdata["cfrac_methane"],
        cdata["cfrac_total"],
        cdata["cpercent_n-butane"],
        cdata["cpercent_propane"],
        cdata["cpercent_ethane"],
        cdata["cpercent_methane"],
        cdata["butane_conversion"],
        cdata["ethane_yield"]
            ]
    row += [
        mdata["mol_butane_in_per_min"],
        mdata["mol_butane_out_per_min"],
        mdata["mol_propane_out_per_min"],
        mdata["mol_ethane_out_per_min"],
        mdata["mol_methane_out_per_min"],
        mdata["total_moles_C_out_per_min"],
        mdata["c_balance"],
        mdata["actual_mole_butane_in_per_min"],
        mdata["actual_mol_butane_out_per_min"],
        mdata["actual_mol_propane_out_per_min"],
        mdata["actual_mol_ethane_out_per_min"],
        mdata["actual_mol_methane_out_per_min"],
        mdata["actual_total_moles_C_out_per_min"],
        mdata["actual_c_balance"],
        mdata["cal_flow_but_sccm"],
        mdata["cal_mole_butane_in_per_min"],
        mdata["cal_mol_butane_out_per_min"],
        mdata["cal_mol_propane_out_per_min"],
        mdata["cal_mol_ethane_out_per_min"],
        mdata["cal_mol_methane_out_per_min"],
        mdata["cal_total_moles_C_out_per_min"],
        mdata["c_balance_cal_corrected"],
    ]
    return row

def csv_header() -> list:
    header = [
        "logged_at",
        "source_json",
        "session_id",
        "condition_id",
        "run_id",
        "replicate",
        "ofat_stage",
        "ofat_variable",
        "candidate_value",
        "bo_iter",
        "T_C",
        "pressure_psi",
        "flow_H2_sccm",
        "flow_but_sccm",
        "flow_N2_sccm",
        "P_H2_over_P_but",
        "actual_flow_H2_sccm",
        "actual_flow_but_sccm",
        "actual_flow_N2_sccm",
        "actual_P_H2_over_P_but",
    ]
    header += [f"area_{sp}" for sp in SPECIES_ORDER]
    header += [f"volfrac_{sp}" for sp in SPECIES_ORDER]
    header += [
        "cfrac_n-butane",
        "cfrac_propane",
        "cfrac_ethane",
        "cfrac_methane",
        "cfrac_total",
        "cpercent_n-butane",
        "cpercent_propane",
        "cpercent_ethane",
        "cpercent_methane",
        "butane_conversion",
        "ethane_yield",
    ]
    header += [
        "mol_butane_in_per_min",
        "mol_butane_out_per_min",
        "mol_propane_out_per_min",
        "mol_ethane_out_per_min",
        "mol_methane_out_per_min",
        "total_moles_C_out_per_min",
        "c_balance",
        "actual_mole_butane_in_per_min",
        "actual_mol_butane_out_per_min",
        "actual_mol_propane_out_per_min",
        "actual_mol_ethane_out_per_min",
        "actual_mol_methane_out_per_min",
        "actual_total_moles_C_out_per_min",
        "actual_c_balance",
        "cal_flow_but_sccm",
        "cal_mole_butane_in_per_min",
        "cal_mol_butane_out_per_min",
        "cal_mol_propane_out_per_min",
        "cal_mol_ethane_out_per_min",
        "cal_mol_methane_out_per_min",
        "cal_total_moles_C_out_per_min",
        "c_balance_cal_corrected",
    ]
    return header

# -----------------------------------------------------------------------------
# CSV / Excel Output Helper Functions
# -----------------------------------------------------------------------------

def ensure_results_csv(path: Path):
    """Create the CSV and header if it does not already exist."""
    if path.exists():
        return
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(csv_header())

def append_result_row_csv(results_path: Path, row: list):
    """Append one row to the durable CSV results log."""
    ensure_results_csv(results_path)
    with results_path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(row)

def csv_already_logged(results_path: Path, source_json_name: str) -> bool:
    """ Return True if source_json_name already exists in the CSV log.
        This is the duplicate-row safeguard. It protects against the case where:
        - a JSON is processed
        - CSV is written
        - something fails before archival/state update
        - watcher restarts and sees the same JSON again"""
    if not results_path.exists():
        return False

    with results_path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.reader(f)
        next(reader, None)  # skip header
        for row in reader:
            if len(row) > 1 and row[1] == source_json_name:
                return True
    return False

def ensure_results_workbook(path: Path):
    """Create the Excel workbook and header row if it does not yet exist."""
    if path.exists():
        return

    wb = Workbook()
    ws = wb.active
    ws.title = "Results"
    ws.append(csv_header())
    wb.save(path)

def append_result_row_excel(results_path: Path, row: list):
    """Append one row to the Excel mirror workbow. This is for convenience-only; the CSV remains the durable data log."""
    ensure_results_workbook(results_path)

    wb = load_workbook(results_path)
    ws = wb["Results"]
    ws.append(row)
    wb.save(results_path)

# -----------------------------------------------------------------------------
# Per-file JSON Processing
# -----------------------------------------------------------------------------

def process_json_to_results(json_path: Path):
    """Process one JSON file into the results logs.
       Steps:
       (1) Load JSON payload
       (2) Confirm it contains a valid 'areas' object
       (3) Convert areas -> volumetric fractions
       (4) Skip if already logged
       (5) Append to CSV
       (6) Append the best-effort to Excel
       
       Note that archival is intentionally NOT done here; Main() archives only after results writing succeeds."""
    global EXCEL_MIRROR_ENABLED
    payload = load_processed_json(json_path)

    if "areas" not in payload or not isinstance(payload["areas"], dict):
        raise ValueError(f"{json_path.name} does not contain a valid 'areas' object")

    areas = payload["areas"]
    vol_fracs = areas_to_vol_fractions(areas)
    row = build_result_row(json_path.name, payload, areas, vol_fracs)

    # Skip if this JSON was already logged previously
    already_logged = csv_already_logged(RESULTS_CSV, json_path.name)
    if already_logged:
        log(f"[watcher] CSV already contains {json_path.name}; skipping CSV/Excel append")
        return

    append_result_row_csv(RESULTS_CSV, row)

    if EXCEL_MIRROR_ENABLED:
        try:
            append_result_row_excel(RESULTS_XLSX, row)
        except Exception as e:
            EXCEL_MIRROR_ENABLED = False
            log(f"[watcher] Disabling Excel mirror after failure for {json_path.name}: {e!r}")

# -----------------------------------------------------------------------------
# Main Watcher Loop
# -----------------------------------------------------------------------------

def main():
    PROCESSED_DIR.mkdir(parents=True, exist_ok=True)
    ARCHIVE_DIR.mkdir(parents=True, exist_ok=True)

    session_start_epoch = time.time()

    # Determine whether the controller's current_session file is actually current. When the controller
    # and the watcher start together, the controller may not have written its session file yet: wait
    # for it, so that stale JSONs from a previous session are always recognized (and quarantined).
    sess = read_current_session_info()
    session_is_active = sess["written_epoch"] >= (session_start_epoch - SESSION_FRESHNESS_TOL_S)
    if not session_is_active:
        log(f"[watcher] Waiting up to {STARTUP_SESSION_WAIT_S:.0f}s for the controller to write a fresh "
            f"{CURRENT_SESSION_ID_PATH.name} before processing files.")
        wait_deadline = time.time() + STARTUP_SESSION_WAIT_S
        while time.time() < wait_deadline:
            time.sleep(POLL_S)
            sess = read_current_session_info()
            if sess["written_epoch"] >= (session_start_epoch - SESSION_FRESHNESS_TOL_S):
                session_is_active = True
                log(f"[watcher] Fresh session file found: session_id={sess['session_id']!r}")
                break
    active_session_id = sess["session_id"] if session_is_active else ""

    # Preserve prior heartbeat only if it belongs to the currently active session.
    prior = read_watcher_state()
    preserve = (
        session_is_active
        and active_session_id
        and prior.get("last_seen_session_id", "") == active_session_id
    )
    if preserve:
        total_seen = int(prior.get("total_seen", 0))
        update_state(
            last_seen_file=str(prior.get("last_seen_file", "")),
            last_seen_epoch=float(prior.get("last_seen_epoch", 0.0)),
            total_seen=total_seen,
            last_seen_run_id=str(prior.get("last_seen_run_id", "")),
            last_seen_session_id=active_session_id,
        )
        log(f"[watcher] Restart detected; preserving heartbeat for session {active_session_id!r} "
            f"(last_seen_file={prior.get('last_seen_file','')}, "
            f"last_seen_epoch={prior.get('last_seen_epoch',0.0)})")
    else:
        total_seen = 0
        update_state(
            last_seen_file="", last_seen_epoch=0.0, total_seen=0,
            last_seen_run_id="", last_seen_session_id=active_session_id,
        )
        if not session_is_active:
            log(f"[watcher] _current_session.json is stale or absent "
                f"(written_epoch={sess['written_epoch']:.1f}, "
                f"watcher_start={session_start_epoch:.1f}). Treating as no active session.")

    log(f"[watcher] Watching: {PROCESSED_DIR}")
    log(f"[watcher] Archiving to: {ARCHIVE_DIR}")
    log(f"[watcher] State file: {STATE_PATH}")
    log(f"[watcher] Results workbook: {RESULTS_XLSX}")

    bad_file_first_seen = {}   # file name -> epoch of the first content error

    while True:
        try:
            # Re-read session info each poll so a late-starting controller is picked up.
            sess_now = read_current_session_info()
            if sess_now["written_epoch"] >= (session_start_epoch - SESSION_FRESHNESS_TOL_S):
                expected_session_id = sess_now["session_id"]
            else:
                expected_session_id = ""
            # Only JSON files directly under Processed-Files (the archive folders are not scanned). Control files are
            # excluded: they are not processed GC results and have no "areas" dict.
            CONTROL_JSON_NAMES = {
                STATE_PATH.name,
                CURRENT_SESSION_ID_PATH.name,
                ERGUN_FIT_PATH.name,
            }

            candidates = [
                p for p in PROCESSED_DIR.glob("*.json")
                if p.is_file() and p.name not in CONTROL_JSON_NAMES
            ]

            # oldest-first is usually nicest
            candidates.sort(key=lambda p: p.stat().st_mtime)

            for p in candidates:
                # Each file is handled on its own, so one unprocessable file cannot block the files behind it.
                try:
                    # give the writer a moment, then confirm readable
                    time.sleep(SETTLE_S)
                    if not is_ready_file(p):
                        continue

                    # First process it into persistent results files
                    payload = load_processed_json(p)
                    run_id = str(payload.get("run_id", ""))
                    file_mtime = p.stat().st_mtime

                    json_session_id = payload_session_id(payload)

                    is_old_file = file_mtime < (session_start_epoch - SESSION_TIME_TOL_S)
                    session_mismatch = bool(expected_session_id) and (json_session_id != expected_session_id)
                    missing_session = (json_session_id == "")

                    if is_old_file and (session_mismatch or missing_session):
                        quarantined = quarantine_stale_json(p)
                        log(
                            f"[watcher] stale pre-session JSON quarantined: "
                            f"{p.name} -> {quarantined} (mtime={file_mtime:.1f}, session_start={session_start_epoch:.1f}, "
                            f"json_session_id={json_session_id!r}, expected_session_id={expected_session_id!r})"
                        )
                        continue

                    process_json_to_results(p)

                    # ACK only after the CSV row exists, then archive.
                    total_seen += 1
                    t = time.time()
                    ack_ok, ack_reason = should_ack(run_id, json_session_id, expected_session_id)

                    if ack_ok:
                        # The ACK carries the session_id of the JSON itself (= the controller session that dropped the trigger).
                        update_state(
                            last_seen_file=p.name,
                            last_seen_epoch=t,
                            total_seen=total_seen,
                            last_seen_run_id=run_id,
                            last_seen_session_id=json_session_id,
                        )
                    else:
                        log(f"[watcher] Logged {p.name} (run_id={run_id}) but NOT acknowledged: {ack_reason}")

                    #Then archive
                    archived_path = archive_one(p)

                    if ack_ok:
                        #Optional second update so state reflects archive filename
                        update_state(
                            last_seen_file=archived_path.name,
                            last_seen_epoch=t,
                            total_seen=total_seen,
                            last_seen_run_id=run_id,
                            last_seen_session_id=json_session_id,
                        )
                    log(f"[watcher] archived: {archived_path.name} (run_id={run_id}, acknowledged={ack_ok})")
                    bad_file_first_seen.pop(p.name, None)

                except (ValueError, KeyError, TypeError) as e:
                    # Content error (bad JSON, missing "areas", unparseable value). A partially written file
                    # becomes readable within a few seconds; anything still failing after BAD_FILE_GRACE_S
                    # is moved out of the way so it cannot block the files behind it.
                    first_seen = bad_file_first_seen.setdefault(p.name, time.time())
                    write_error_state(e)
                    log(f"[watcher] ERROR processing {p.name}: {e!r}")
                    if time.time() - first_seen >= BAD_FILE_GRACE_S:
                        try:
                            failed_path = quarantine_failed_json(p)
                            bad_file_first_seen.pop(p.name, None)
                            log(f"[watcher] {p.name} still unprocessable after {BAD_FILE_GRACE_S:.0f}s; moved to "
                                f"{failed_path}. It was NOT logged or acknowledged.")
                        except Exception as move_e:
                            log(f"[watcher] ERROR: could not move unprocessable {p.name}: {move_e!r}")
                except Exception as e:
                    # File-access error (for example GC_results.csv locked by Excel, or a network hiccup): retried next poll.
                    write_error_state(e)
                    log(f"[watcher] ERROR processing {p.name} (will retry): {e!r}")

        except Exception as e:
            write_error_state(e)
            log(f"[watcher] ERROR: {e!r}")

        time.sleep(POLL_S)

# -----------------------------------------------------------------------------
# Execution Block
# -----------------------------------------------------------------------------

if __name__ == "__main__":
    main()
