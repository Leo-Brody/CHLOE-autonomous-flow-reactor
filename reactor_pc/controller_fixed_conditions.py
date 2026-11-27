import os, time, json, msvcrt
from datetime import datetime
from pathlib import Path
from furnace_control import FurnaceController
from mfc_control import MFCController, FULL_SCALE_SCCM
from valve_control import ValveController
from pressure_control import PressureController

"""
---------------------------------------------------------------------------------------------------------------------
Closed-loop Heterogeneous-catalytic Learning and Optimization Experimenter (CHLOE): Fixed Conditions (Non-Sequential)
---------------------------------------------------------------------------------------------------------------------
--------
OVERVIEW
--------
This controller script performs the following functionalities:
(1) Controls the reactor hardware directly from Python through four driver modules:
      - furnace_control.py  (FurnaceController)  : Mellen furnace, Love Controls Series 16B PID controller, Modbus RTU over RS-485 (COM4).
                                                   Writes the setpoint (SV) with read-back verification and reads the process value (PV).
      - mfc_control.py      (MFCController)      : Aalborg SDPROC command module, ASCII command protocol over RS-232 (COM7). Writes all four
                                                   MFC setpoints (H2, N2, butane, CH4) as one set and reads actual flows.
      - valve_control.py    (ValveController)    : Solenoid valves via NI-DAQmx digital output to NI 9482 relay modules on two cDAQ chassis
                                                   (cDAQ1 and cDAQ2). Each named valve state reproduces the boolean array of the legacy
                                                   valve VI it replaces.
      - pressure_control.py (PressureController) : Upstream 4-20 mA pressure transmitter via NI-DAQmx and the NI-9203 current-input module
                                                   (cDAQ1Mod4/ai0), converted to psig with the calibration from the legacy VI.
(2) Reads system pressure upstream of the reactor bed (psig + 14.7 = psia) and the actual MFC flows before each GC trigger. If the actual H2,
    N2, or butane flow is less than 50% of its commanded setpoint, the controller raises an error and enters Shutdown Mode.
(3) Schedules GC measurement "triggers" at specified intervals during designated portions of the experiment by populating a shared "Job Files"
    directory with .json files that contain meta information: the current condition (T, commanded and actual flows, pressure), condition ID,
    replicate number, and run_id. It sends GC Standby triggers through the same infrastructure when the experiment has ended or if an error
    has occurred.
(4) Works in concert with the ReportWatcher.py script, which processes the .json files populated in the shared "Processed Files" directory, to
    receive GC "acknowledgements" that act as a check-in with the GC PC.
(5) Runs through a conditions table pre-defined by the experimenter: (T in °C, flows in SCCM, hold times, GC delays).
(6) Sends itself into Shutdown Mode when all conditions are complete, or when any part of the workflow raises an exception. This includes a GC
    acknowledgement failure that is not resolved during the extended wait (see GC ACK FAILURE HANDLING). In Shutdown Mode, the furnace SV is
    set to SHUTDOWN_FURNACE_C (20 C), all MFCs are set to zero except N2 at SHUTDOWN_N2_SCCM (100 SCCM), and the valves are set to the
    Close-Valves-other-than-N2 state.

--------------------------------
HIGH-LEVEL EXPERIMENTAL WORKFLOW
--------------------------------
(1) Acquire the process lock, then open direct connections to the pressure transmitter (NI-9203), the valves (NI-DAQmx; all relays are
    de-energized at startup), the furnace (Modbus RTU), and the MFCs (RS-232). Take an initial pressure reading.
(2) Ramp the furnace under flowing nitrogen (PURGE_N2) with the valves in the Nitrogen-open-purge state to HYDROGEN_PRETREATMENT_TEMP, and wait
    until the PV stays within FURNACE_BAND_C of the SV for FURNACE_STABLE_S.
(3) Execute a 2-hour hydrogen pre-treatment under the H2 flow set by HYDROGEN_PRETREATMENT_FLOW, with the valves in the
    Close-All-Valves-Other-Than-Hydrogen state. After HYDROGEN_PRETREATMENT_GC_DELAY_S, up to three GC measurements are taken during the hold,
    paced by GC acknowledgements. Pressure and actual MFC flows are read before each trigger.
(4) Run through the conditions table. For each condition: set the furnace SV and wait for stabilization (the previous condition's flows
    continue during the ramp), then set the condition's MFC setpoints and valve state (Nitrogen-close state if N2 = 0, otherwise the
    OpenValves state), wait gc_delay_s, and take up to three GC measurements during the hold.
(5) When the experiment completes, or if any part of the workflow raises an exception, a GC Standby trigger is sent and the reactor enters
    Shutdown Mode.

On script exit, ValveController.close() applies the Close-Valves-other-than-N2 state again. If a valve write failed during the run, it instead
attempts to de-energize all relays (all 2-way valves shut, all 3-way valves to vent, N2 included). Closing the MFC and furnace connections does
NOT change their setpoints; they hold at the last commanded values.

-----------------------
GC ACK FAILURE HANDLING
-----------------------
- "retry.flag" (drop a fresh trigger for the same condition/replicate with a new run_id) and "shutdown.flag" (Shutdown Mode now) dropped
  into the shared "Intervention" folder are acted on within about a second, both while waiting normally for an acknowledgement and during
  the extended wait.
- When a GC acknowledgement is not received within GC_ACK_TIMEOUT_S of a trigger (e.g., ChemStation has frozen), a Telegram alert is sent
  and the controller enters an extended wait of up to GC_ACK_EXTENDED_MAX_S. "extend.flag" pushes that deadline back.
- These three flags are cleared whenever a new trigger is dropped, so a flag always refers to the current trigger.
- If a late acknowledgement arrives on its own, the campaign continues with no data loss.
- If nothing resolves the failure before the hard deadline, the controller enters Shutdown Mode.

--------------
PAUSE / RESUME
--------------
Dropping "pause.flag" into the Intervention folder makes the controller halt at the next condition boundary (before the next condition in the
conditions table), leaving the reactor holding at its current setpoints so the GC is free for other users. "resume.flag" continues the campaign.
A hard cap (PAUSE_MAX_S) auto-resumes the campaign to bound catalyst aging if a pause is forgotten.

---------------------
IMPORTANT CONVENTIONS
---------------------
- User-entered flows (conditions table and *_SCCM constants) are in SCCM and are converted at startup to % of 500 SCCM full scale, which the MFC driver and the trigger metadata use.
- GC trigger acknowledgements are detected via the watcher state file written by the ReportWatcher.py script, matched by exact run_id.
- Valve helper functions are named after the legacy LabVIEW VIs they replace (e.g., OpenValves.vi -> open_valves()). The boolean valve states
  live in valve_control.py.

------------------------------------------------------
POSSIBLE TRIP-UPS THAT CAN OCCUR AND HOW TO AVOID THEM
------------------------------------------------------
- Make sure the PC has internet access (e.g., eduroam) for Telegram alerts, and that the direct LAN link to the GC-TCD PC is up for the shared
  folders.
- Make sure the Python environment has nidaqmx, minimalmodbus, and pyserial installed, and that the NI-DAQmx driver is installed.
- Make sure COM4 (furnace) and COM7 (MFCs) are not held by another process: a LabVIEW VI, the SDPROC Control software, a serial terminal, or a
  standalone run of furnace_control.py or mfc_control.py.
- Make sure that no LabVIEW VIs are running and that no NI MAX test panels are ON for the solenoid valve lines or the pressure channel. NI-DAQmx
  allows only one task to reserve a line, so the controller will fail at startup if another task holds them.
- Make sure both cDAQ chassis (cDAQ1 and cDAQ2) are connected, powered, and named as in NI MAX. ValveController requires both chassis, and the
  run stops at startup if either is missing.
- Make sure the SDPROC Control software is not open/synchronized (this will compete with mfc_control.py for COM7).
- Make sure a Windows Update is not scheduled to occur during the duration of the experiment.
- All other trip-ups are linked to the GC TCD PC scripts and should be reviewed there (failure for a handshake to complete will result in a
  shutdown).
"""

# -----------------------------------------------------------------------------
# Logging and Alert Notifications
# -----------------------------------------------------------------------------

PID = os.getpid() # Obtain the process ID of the current, actively running process.

def log(msg):
    """Emit a timestamped, flushed log message"""
    print(f"[pid={PID}],{datetime.now()}: {msg}", flush=True)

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
    """Raised inside the GC scheduling loop when the operator drops retry.flag
    during an extended-wait period. Caught by the per-replicate loop, which
    then drops a NEW trigger with the same condition_id/replicate but a fresh
    run_id. Never propagates to main() — caught locally."""
    pass

# -----------------------------------------------------------------------------
# Lock Path Helper Functions
# -----------------------------------------------------------------------------

LOCK_PATH = Path(r"C:\Scripts\LabVIEW control\.Controller.lock")

def acquire_process_lock(lock_path: Path):
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    lock_f = open(lock_path, "w")
    try:
        msvcrt.locking(lock_f.fileno(), msvcrt.LK_NBLCK, 1)
    except OSError:
        lock_f.close()
        raise RuntimeError("Another LabVIEW controller instance is already running")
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
WATCHER_STATE_PATH = PROCESSED_DIR / "_watcher_state.json" # Path to the Watcher State .json file lives.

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

_FLOW_KEYS  = {"H2_sccm": "H2", "N2_sccm": "N2", "but_sccm": "but", "CH4_sccm": "CH4"}
_OTHER_KEYS = {"T", "hold_s", "gc_delay_s"}

def condition_sccm_to_percent(row: dict, index: int) -> dict:
    """Convert one conditions-table row (flows in SCCM) to the % keys that
    run_condition() expects. Rejects missing or unknown keys."""
    unknown = set(row) - set(_FLOW_KEYS) - _OTHER_KEYS
    missing = (set(_FLOW_KEYS) | {"T", "hold_s"}) - set(row)
    if unknown or missing:
        raise KeyError(
            f"Condition {index}: unknown keys {sorted(unknown)}, missing keys "
            f"{sorted(missing)}. Flows must be given as H2_sccm, N2_sccm, "
            f"but_sccm, CH4_sccm."
        )
    out = {k: row[k] for k in _OTHER_KEYS if k in row}
    for key_sccm, key_pct in _FLOW_KEYS.items():
        out[key_pct] = sccm_to_mfc_percent(row[key_sccm], f"condition {index} {key_sccm}")
    return out

# -----------------------------------------------------------------------------
# Adjustable Experimental Settings and Constants
# -----------------------------------------------------------------------------

#General Parameters
GC_ACK_TIMEOUT_S = 1800.00 # Time to enter into extended wait after last GC trigger sent if processed file is not returned.
ACK_TO_NEXT_TRIGGER_DELAY_S = 200.0 # Time between receipt of a GC acknowledgement and the next trigger.
PURGE_N2_SCCM = 200.0 # N2 purge flow during heat-up (SCCM)
PURGE_N2 = sccm_to_mfc_percent(PURGE_N2_SCCM, "PURGE_N2_SCCM")
N2_ZERO_EPS = 1e-6 # N2 MFC threshold needed to establish if N2 valves should be closed (risky to use 0.0).

# Furnace Parameters
FURNACE_BAND_C = 2.0 # Temperature band in degrees C around SV that PV must fall in for FURNACE_STABLE_S before FURNACE_TIMEOUT_S expires.
FURNACE_STABLE_S = 60.0 # Time requirement for stabilizaiton with FURNACE_BAND_C. 
FURNACE_TIMEOUT_S = 7200.0 # Time alloted for stabilization to be reached.
FURNACE_POLL_S = 2.0 # Frequency of polling the furnace.
FURNACE_PRINT_EVERY_S = 120.0 # Frequency of furnace PV reading printed to terminals.

# Hydrogen Pre-treartment Parameters
HYDROGEN_PRETREATMENT_TEMP = 200.0 # Adjustable hydrogen pre-treatment temperature
HYDROGEN_PRETREATMENT_FLOW_SCCM = 200.0 # H2 pre-treatment flow (SCCM)
HYDROGEN_PRETREATMENT_FLOW = sccm_to_mfc_percent(HYDROGEN_PRETREATMENT_FLOW_SCCM, "HYDROGEN_PRETREATMENT_FLOW_SCCM")
HYDROGEN_PRETREATMENT_HOLD_S = 7200.0 # Adjustable hydrogen pre-treatment hold time
HYDROGEN_PRETREATMENT_GC_DELAY_S = 300.0 # Adjustable GC trigger delay

# Shutdown Mode Parameters
SHUTDOWN_FURNACE_C = 20.0 # Shutdown mode furnace temperarature SV (degrees C)
SHUTDOWN_N2_SCCM = 100.0 # N2 flow in Shutdown Mode (SCCM)
SHUTDOWN_N2_PERCENT = sccm_to_mfc_percent(SHUTDOWN_N2_SCCM, "SHUTDOWN_N2_SCCM")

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

# Operator intervention files — drop in INTERVENTION_DIR during extended wait.
INTERVENTION_DIR = PROCESSED_DIR / "Intervention"
INTERVENTION_DIR.mkdir(parents=True, exist_ok=True)

# -----------------------------------------------------------------------------
# Telegram alert credentials (user-defined; NOT stored in this file)
# -----------------------------------------------------------------------------
# Each user must create their own Telegram bot and chat ID. Do not commit a
# token to this file or to the repository: anyone with the token can control
# the bot.
#
# One-time setup:
#   (1) In Telegram, message @BotFather, send /newbot, and follow the prompts.
#       BotFather returns a bot token.
#   (2) Send any message to your new bot from the account that should receive
#       alerts.
#   (3) In a browser, open https://api.telegram.org/bot<YOUR_TOKEN>/getUpdates
#       and copy the number at "chat": {"id": ...}. That is your chat ID.
#
# Before launching (PowerShell, applies to this terminal session only):
#   $env:CHLOE_TELEGRAM_BOT_TOKEN = "<your bot token>"
#   $env:CHLOE_TELEGRAM_CHAT_ID   = "<your chat id>"
# Or set them persistently (takes effect in NEW terminals only):
#   setx CHLOE_TELEGRAM_BOT_TOKEN "<your bot token>"
#   setx CHLOE_TELEGRAM_CHAT_ID   "<your chat id>"
#
# Optional: CHLOE_TELEGRAM_API_URL overrides the Telegram Bot API base URL
# (default https://api.telegram.org), e.g. for a self-hosted Bot API server.
#
# If the token or chat ID is not set, alerts are skipped and logged; the
# controller still runs. NOTE: the GC ACK extended wait and pause reminders
# then have no way to reach the operator.
TELEGRAM_BOT_TOKEN = os.environ.get("CHLOE_TELEGRAM_BOT_TOKEN", "").strip()
TELEGRAM_CHAT_ID   = os.environ.get("CHLOE_TELEGRAM_CHAT_ID", "").strip()
TELEGRAM_API_URL   = os.environ.get("CHLOE_TELEGRAM_API_URL", "https://api.telegram.org").strip()

# Pause/resume — suspend the campaign at a condition boundary so the GC is
# free for other users, then resume seamlessly. The reactor is left holding
# at its current setpoints during the pause.
PAUSE_POLL_S     = 30.0        # how often to check for resume.flag
PAUSE_REMINDER_S = 1800.0      # Telegram reminder cadence while paused
PAUSE_MAX_S      = 6 * 3600    # hard cap on pause length; set 0.0 for truly indefinite

# -----------------------------------------------------------------------------
# Experimental Conditions Table 
# -----------------------------------------------------------------------------
# Each row is one condition (up to three GC measurements). T in degrees C; flows in
# SCCM (converted below to % of the 500 SCCM MFC full scale); hold_s and gc_delay_s in s.
conditions_sccm = [
    {"T": 200.0, "H2_sccm": 190.0, "N2_sccm": 0.0, "but_sccm": 10.0, "CH4_sccm": 0.0, "hold_s": 4500, "gc_delay_s": 300},
]
conditions = [condition_sccm_to_percent(row, i) for i, row in enumerate(conditions_sccm, start=1)]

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
    """Set all four Aalborg MFC setpoints directly through the SDPROC serial controller."""
    mfc.set_setpoints(H2=H2, N2=N2, but=but, CH4=CH4)
    log(f"MFCs -> H2={H2:.3f}, N2={N2:.3f}, But={but:.3f}, CH4={CH4:.3f}")

def read_mfc_actual_flows(mfc):
    """Read all four Aalborg MFC actual flows directly from the SDPROC."""
    return mfc.read()

def set_purge_flows(mfc, purge_N2: float = PURGE_N2):
    set_mfc_setpoints(mfc, H2=0.0, N2=purge_N2, but=0.0, CH4=0.0) #Turn off all MFCs except N2 to purge system
    log(f"[purge] N2-only purge set: N2 purge ={purge_N2:.3f}")

# -----------------------------------------------------------------------------
# Shutdown Mode Function
# -----------------------------------------------------------------------------

def shutdown_mode(furnace, mfc, valves, reason: str = ""):
    """Safe shutdown: furnace SV = 20C, all MFCs set to zero except nitrogen (100 SCCM)"""
    log(f"[SHUTDOWN] Entering shutdown mode. Reason: {reason}")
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

    # Flags are cleared when each trigger is dropped (drop_gc_trigger), so any flag
    # present now was dropped for THIS trigger and is honored below.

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
        try:
            last_seen = float(st.get("last_seen_epoch", 0.0))
        except Exception:
            last_seen = 0.0
        seen_run_id = str(st.get("last_seen_run_id", ""))
        if (seen_run_id == expected_run_id
            and last_seen >= last_trigger_epoch
            and last_seen >= baseline_epoch):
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

def wait_if_paused(*, next_condition: int, total_conditions: int) -> float:
    """If pause.flag is present, hold at this condition boundary until
    resume.flag appears (or PAUSE_MAX_S elapses). The reactor is left exactly
    where it is — furnace SV, MFC setpoints, valve states all unchanged — so it
    remains held at a condition while the GC sits idle and free for other users.
    No GC trigger is outstanding at a condition boundary, so there is no
    watchdog interaction. Touches no hardware. Returns seconds spent paused."""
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

    msg = (
        f"[Reactor] Campaign PAUSED before condition "
        f"{next_condition}/{total_conditions}.\n"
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
                    f"Proceeding to condition {next_condition}/{total_conditions}.")
            log(done)
            send_telegram_alert(done)
            return paused_s

        if PAUSE_MAX_S > 0 and (now - pause_start) > PAUSE_MAX_S:
            paused_s = now - pause_start
            cap = (f"[Reactor] Pause exceeded PAUSE_MAX_S ({PAUSE_MAX_S/3600:.1f} h). "
                   f"Auto-resuming to limit catalyst aging. Proceeding to "
                   f"condition {next_condition}/{total_conditions}.")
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

    try:
        last_seen = float(st.get("last_seen_epoch", 0.0))
    except Exception:
        last_seen = 0.0
    seen_run_id = str(st.get("last_seen_run_id", ""))

    if (seen_run_id == expected_run_id) and (last_seen >= last_trigger_epoch) and (last_seen >= baseline_epoch):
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

# -----------------------------------------------------------------------------
# GC trigger helper functions
# -----------------------------------------------------------------------------

#GC job macro trigger
def drop_gc_trigger(*, condition_id: str, replicate: int, method: str, meta: dict):
    """Create a GC trigger file for the Jobs-Watcher. The tempfile + replace pattern gaurantees that the watcher see the file only after it is
       fully written."""
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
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

    log(f"[wait] start: target={target_T:.1f}C band =+-{band_C:.1f}C stable = {stable_s:.1f}s timeout={timeout_s:.0f}s")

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
            # If PV is within band for long enough, stabilization is complete
        else:
                # If PV falls outside of the band, reset the timer
            t_in_band_start = None
            inband_for = 0.0
            if now - last_print >= print_every_s:
                log(f"[wait] PV={pv_T:.1f}C target={target_T:.1f}C"
                      f"error={error:+.1f}C within={within_band} inband_for={inband_for:.1f}s",)
                last_print = now
        time.sleep(poll_s)

def read_system_pressure(pressure):
    """Read upstream pressure and convert psig to psia."""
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
    """Schedule GC triggers during a hold usinger acknowledgement-driven pacing. The logic is as follows:
        (1) Wait until the first trigger time;
        (2) Drop first trigger;
        (3) Wait until ReportWatcher script confirms the processed JSON for that run;
        (4) Wait ack_to_next_trigger_delay_s (time between acknoledgement receipt and trigger launch)
        (5) Drop the next GC trigger;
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
    def wait_until(epoch_target: float, last_trigger_epoch: float, baseline_epoch: float = 0.0, expected_run_id: str = "", rep_for_alert: int = 0):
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
            try:
                seen = float(st.get("last_seen_epoch", 0.0))
            except Exception:
                seen = 0.0
            seen_run_id = str(st.get("last_seen_run_id", ""))

            if (seen_run_id == expected_run_id) and (seen >= last_trigger_epoch) and (seen > baseline_epoch):
                log(
                    f"[GC ACK] Acked: run_id={expected_run_id},"
                    f"condition_id={condition_id}, seen_epoch={seen:.1f},"
                    f"trigger_epoch={last_trigger_epoch:.1f}"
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

        # Drop trigger and read corresponding system pressure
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
            f"actual N2={actual_flows_pct.get('N2', 0.0):.3f}% "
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

        # Wait for ACK (processed json observed); on operator retry request, drop a fresh trigger
        attempt = 1
        while True:
            try:
                wait_for_ack(last_trigger_epoch, pre_ack_epoch, expected_run_id, rep_for_alert=rep)
                break #ACK archived (immediately or via late-ACK extended wait)
            except GCRetryRequested:
                attempt +=1
                log(
                    f"[GC RETRY] attempt {attempt}: dropping fresh trigger for "
                    f"condition_id={condition_id}, rep={rep} (previous "
                    f"run_id={expected_run_id} abandoned)"
                )
                # Remove the abandoned trigger JSON so a GC-side Jobs-Watcher
                # (especially one restarted mid-incident) cannot later execute a
                # stale job for a run_id this controller no longer waits on. If
                # the watcher already consumed the file it is gone and this is a
                # no-op; we tolerate both that and any transient OS error rather
                # than abort the retry.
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
                # Re-read pressure and MFC actuals for the new trigger's meta. Reactor state should be unchanged but capturing the current readings preserves a faithful audit trail of the retry. 
                pre_ack_epoch = watcher_last_seen_epoch()  # rebaseline
                pressure_psi  = read_system_pressure(pressure)
                meta_with_pressure = dict(meta)
                meta_with_pressure["pressure_psi"] = pressure_psi if pressure_psi is not None else "NA"
                actual_flows_pct = read_mfc_actual_flows(mfc)
                meta_with_pressure["actual_flows"] = actual_flows_pct
                meta_with_pressure["retry_of"] = expected_run_id
                meta_with_pressure["retry_attempt"] = attempt
                enforce_actual_flow_sanity(
                    commanded_flows_pct=meta.get("flows", {}), actual_flows_pct=actual_flows_pct, min_fraction_of_commanded=0.5, channels_to_check=("H2", "N2", "but"),
                )
                path, trig_epoch, expected_run_id = drop_gc_trigger(condition_id=condition_id, replicate=rep, method=method, meta=meta_with_pressure,)
                created_paths.append(path)
                last_trigger_epoch = trig_epoch
                #Loop back to wait_for_ack with the new run_id
                
        # Wait ACK_TO_NEXT_TRIGGER_DELAY_S after ACK before next trigger (unless last trigger)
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

def run_condition(
        furnace, 
        mfc,
        valves,
        pressure, 
        condition: dict, 
        condition_id: int, 
        ):
    """Exectute one condition. Each condition consists of the following steps:
        (1) Optinal purge under N2 while furnace ramps/stabilizes to SV with all valves shut except for N2.
        (2) Wait for PV to fall within designated temperature band.
        (3) Switch MFC setpoints to condition flows and open appropriate valves.
        (4) Wait gc_delay_s for composition settling before launching first trigger.
        (5) Schedule GC triggers during the hold."""
    T = float(condition["T"])
    H2 = float(condition.get("H2",0.0))
    N2 = float(condition.get("N2",0.0))
    but = float(condition.get("but",0.0))
    CH4 = float(condition.get("CH4",0.0))
    hold = float(condition["hold_s"])
    gc_delay = float(condition.get("gc_delay_s",0.0))

    # Optinal Inter-condition purge while PV reaches SV
    #n2_valve_open_purge(valves)
    #set_purge_flows(mfc, purge_N2=PURGE_N2)

    # Set furnace SV
    set_furnace_sv(furnace, T)
    
    # Wait for furnace
    log(f"[condition {condition_id}] Waiting for furnace: target_T={T:.1f}C, band={2.0}C, stable={60.0}s")
    wait_for_furnace_at_T(
        furnace,
        target_T = T,
        band_C = FURNACE_BAND_C,
        stable_s = FURNACE_STABLE_S,
        timeout_s = FURNACE_TIMEOUT_S,
        poll_s = FURNACE_POLL_S,
        print_every_s = FURNACE_PRINT_EVERY_S,
    )
    # Once furnace PV has stabilized, stop N2 purge
    log(f"[condition {condition_id}] Furnace stable. Switching to new condition flows")
    set_mfc_setpoints(mfc, H2, N2, but, CH4)

    # Close N2 valve if N2 MFC = 0
    if abs(N2) < N2_ZERO_EPS:
        n2_valve_close(valves) # N2 valve close only sets the N2 3-way to vent pathway, it keeps N2 2-way open and all other valves open
    else:
        open_valves(valves) # Open all valves
    
    # Delay GC sampling to allow composition to settle
    if gc_delay > 0:
        log(f"[condition {condition_id}] GC delay: waiting {gc_delay:.0f}s before starting condition hold and GC triggers")
        time.sleep(gc_delay)

    log(f"Starting hold at {T:.1f} degrees C for {hold:.1f} seconds")

    # Drop 3 GC triggers during the hold at condition
    schedule_gc_triggers_during_hold(
        pressure=pressure,
        mfc=mfc,
        condition_id=str(condition_id),
        method="MyMethod",
        hold_s=hold,
        n_triggers= 3,
        start_delay_s= 0.0,
        ack_to_next_trigger_delay_s= ACK_TO_NEXT_TRIGGER_DELAY_S,
        end_margin_s= 30.0,
        meta={"T_C":T,"flows":{"H2":H2, "N2": N2, "but": but, "CH4": CH4},}
    )

# -----------------------------------------------------------------------------
# Run Hydrogen Pre-treatment function
# -----------------------------------------------------------------------------

def hydrogen_pretreatment(
        furnace, 
        mfc,
        valves,
        pressure
        ):
    """Run the hydrogen pretreatment step before launching the screening experiment. The steps proceed as follows:
        (1) Purge under N2 while furnace ramps/stabilizes to SV with all valves shut except for N2. 
        (2) Wait for PV to fall within designated temperature band.
        (3) Switch MFC setpoints to hydrogen pre-treatment condition flows and open appropriate valves
        (4) Wait gc_delay_s for composition settling before launching first trigger.
        (5) Schedule GC triggers during the hold."""
    # Inter-condition purge while PV reaches SV
    n2_valve_open_purge(valves)
    set_purge_flows(mfc, purge_N2=PURGE_N2)
    # Set furnace SV to Hydrogen Pretreatment Temp
    set_furnace_sv(furnace, HYDROGEN_PRETREATMENT_TEMP)
    # Wait for furnace
    log(f"Waiting for furnace: target_T={HYDROGEN_PRETREATMENT_TEMP}C, band={2.0}C, stable={60.0}s")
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

    #Delay GC sampling 300 s to allow composition to settle
    log(f"Hydrogen Pre-treatment GC delay: waiting {HYDROGEN_PRETREATMENT_GC_DELAY_S} seconds before starting condition hold and GC triggers")
    time.sleep(HYDROGEN_PRETREATMENT_GC_DELAY_S)

    log(f"Starting hold at {HYDROGEN_PRETREATMENT_TEMP} degrees C for {HYDROGEN_PRETREATMENT_HOLD_S} seconds")

    #Drop 3 GC triggers during the hold at condition
    schedule_gc_triggers_during_hold(
        pressure=pressure,
        mfc=mfc,
        condition_id="Hydrogen Pretreatment",
        method="MyMethod",
        hold_s= HYDROGEN_PRETREATMENT_HOLD_S,
        n_triggers= 3,
        start_delay_s= 0.0,
        ack_to_next_trigger_delay_s= ACK_TO_NEXT_TRIGGER_DELAY_S,
        end_margin_s= 30.0,
        meta={"T_C":HYDROGEN_PRETREATMENT_TEMP,"flows":{"H2":HYDROGEN_PRETREATMENT_FLOW, "N2": 0.0, "but": 0.0, "CH4": 0.0}}
    )

# -----------------------------------------------------------------------------
# Sweep Conditions Functions
# -----------------------------------------------------------------------------

def sweep_conditions(furnace, mfc, valves, pressure, conditions):
    """Sweeps through the conditions table set by the experimenter and enters into a Shutdown Mode once all conditions have been swept or if 
       the watcher does not identify a new processed json after the designated GC_ACK_TIMEOUT_S"""
    st = read_watcher_state()
    if not st:
        raise RuntimeError(f"Watcher state missing/unreadable at {WATCHER_STATE_PATH}")
    try:
        for i, condition in enumerate(conditions, start =1):
            wait_if_paused(next_condition=i, total_conditions=len(conditions))
            run_condition(furnace, mfc, valves, pressure, condition, condition_id=i)
        
        drop_gc_standby_trigger(reason="Completed All Conditions.", meta={"source": "sweep_conditions"})

        shutdown_mode(furnace, mfc, valves, reason="Completed All Conditions.")

    except Exception as e:
        #If Watcher script does not identify new .json after the designated time, go into shutdown mode
        drop_gc_standby_trigger(reason=f"Exception: {e!r}", meta={"source": "sweep_conditions"})
        shutdown_mode(furnace, mfc, valves, reason=f"Exception:{e!r}")
        raise

# -----------------------------------------------------------------------------
# Main Execution Block
# -----------------------------------------------------------------------------
def main() -> None:
    lock_f = acquire_process_lock(LOCK_PATH)
    furnace = FurnaceController(logger=log)
    mfc = MFCController(logger=log, verify=False)
    valves = ValveController(logger=log)
    pressure = PressureController(logger=log)

    try:
        # Open direct Modbus connection to furnace
        log(f"[Startup] Telegram alerts: "
            f"{'configured' if (TELEGRAM_BOT_TOKEN and TELEGRAM_CHAT_ID) else 'NOT CONFIGURED - operator will not be alerted'}")
        pressure.open()
        log("[Startup] Direct NI-9203 pressure acquisiton established")
        valves.open()
        log("[Startup] Direct NI-DAQmx valve control established")
        furnace.open()
        log("[Startup] Direct furnace Modbus connection established")
        mfc.open()
        log("[Startup] Direct MFC serial connection established")
        initial_pressure = read_system_pressure(pressure)
        log(f"[Startup] Initial pressure read = {initial_pressure!r}")

        hydrogen_pretreatment(
            furnace,
            mfc,
            valves,
            pressure,
        )

        sweep_conditions(
            furnace,
            mfc, 
            valves,
            pressure, 
            conditions
            )
        
    except Exception as e:
        drop_gc_standby_trigger(
            reason=f"Exception: {e!r}",
            meta={"source": "sweep_conditions"},
        )
        try:
            shutdown_mode(
                furnace,
                mfc,
                valves,
                reason=f"Exception: {e!r}",
            )
        except Exception as shutdown_e:
            log(
                f"[SHUTDOWN] WARNING: shutdown_mode encountered errors:"
                f"{shutdown_e!r}"
            )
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
