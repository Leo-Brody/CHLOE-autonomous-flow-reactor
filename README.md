# CHLOE: Autonomous Flow Reactor Control

**C**losed-loop **H**eterogeneous-catalytic **L**earning and **O**ptimization **E**xperimenter

Python software for an autonomous packed-bed continuous-flow reactor used for
heterogeneous catalysis experiments housed in Bloedel Hall at the University of Washington as part of the Rorrer Lab.
It was designed, constructed, and fully automated by postdoctoral fellow Dr. Leo Brody from 2025-2026 with the assistance of
Benjamin Hornberg (physical infrastructure) and James Joselyn (IT support).
It runs on two PCs:

- The **reactor PC** drives the furnace, mass flow controllers (MFCs), solenoid valves,
  and pressure transmitter directly from Python, runs the experiment (fixed conditions,
  one-factor-at-a-time, or Bayesian optimization), and turns GC results into conversion,
  yield, and carbon-balance data. A driver for the syringe pumps is included; no
  controller uses it yet.
- The **GC PC** runs an Agilent GC with ChemStation. It starts a GC analysis when the
  reactor PC asks for one and returns the integrated peak areas.

The two PCs communicate only through files in shared folders.

> **Safety notice.** This software commands flammable gases (H2, n-butane, CH4), liquid
> feeds, and a furnace on real laboratory hardware. It is published for transparency and
> reuse, not as a turnkey system. Read [Safety](#safety) before you run it on any
> equipment. It is provided without warranty (see [License](#license)).

---

## Contents

- [System overview](#system-overview)
- [Repository layout](#repository-layout)
- [Requirements](#requirements)
- [Configuration](#configuration)
- [Running an experiment](#running-an-experiment)
- [Operator intervention](#operator-intervention)
- [Data outputs](#data-outputs)
- [Data integrity safeguards](#data-integrity-safeguards)
- [Safety](#safety)
- [Troubleshooting](#troubleshooting)
- [Units and conventions](#units-and-conventions)
- [License](#license)
- [Documentation](#documentation)
- [Authors](#authors)
- [Acknowledgements](#acknowledgements)

---

## System overview

```mermaid
flowchart LR
    subgraph RPC["Reactor PC"]
        C["Controller"]
        RW["ReportWatcher"]
    end
    subgraph HW["Reactor hardware"]
        F["Furnace<br/>Love 16B"]
        M["MFCs<br/>Aalborg SDPROC"]
        V["Solenoid valves<br/>NI 9482 relays"]
        P["Pressure transmitter<br/>NI-9203"]
        S["Syringe pumps<br/>Legato 200"]
    end
    subgraph GCPC["GC PC"]
        JW["Jobs-Watcher"]
        CS["ChemStation"]
        DP["GC data processing"]
    end
    C -- "Modbus RTU" --> F
    C -- "RS-232" --> M
    C -- "NI-DAQmx" --> V
    C -- "NI-DAQmx" --> P
    C -.->|"USB (Type B)<br/>driver only, not yet used by a controller"| S
    C -- "trigger JSON<br/>(Job Files)" --> JW
    JW -- "macro" --> CS
    CS --> DP
    DP -- "processed JSON<br/>(Processed-Files)" --> RW
    RW -- "_watcher_state.json<br/>(acknowledgement)" --> C
```

### Gas flow

![CHLOE gas-flow schematic: MFCs, valve panels, pressure transmitter, syringe pumps, and furnace](docs/img/chloe-flow-diagram.svg)

Gas flows from the MFCs (right) through the valve panels to the reactor in the furnace
(left). Dashed grey parts are used only in dual-bed mode (separate branch). Valve numbers
match the channel map in [`docs/hardware.md`](docs/hardware.md#channel-map).

### GC trigger / acknowledgement handshake

Each GC measurement is one **trigger / acknowledgement pair**, identified by a unique
`run_id`.

1. **Trigger.** The controller reads the upstream pressure and the actual MFC flows, then
   writes `<run_id>_RUNGC.json` to the **Job Files** folder. The file is written as `.tmp`
   and then renamed, so the GC PC never sees a partly written file.
2. **Launch.** The **Jobs-Watcher** on the GC PC detects the trigger and runs the
   **macro runner**, which records the trigger's metadata in `last_gc_job.json` and sends
   the ChemStation macro (default `RunAutoGCSequence`). The trigger file is then moved to
   `Job Files\_archive` (or `Job Files\_error` if the launch failed).
3. **Process.** After the GC run, the **GC data-processing** script reads the ChemStation
   report and writes a **processed JSON** with the integrated peak areas and the
   trigger's metadata to the **Processed-Files** folder. The metadata comes from
   `last_gc_job.json`, i.e. the **most recent trigger sent** (see
   [Known limitations](#known-limitations)).
4. **Acknowledge.** The **ReportWatcher** on the reactor PC computes the results, appends
   them to `GC_results.csv`, updates `_watcher_state.json` with `last_seen_run_id`,
   `last_seen_session_id` (taken from the processed JSON), and `last_seen_epoch`, and
   archives the processed JSON.
5. **Accept.** The controller accepts the acknowledgement only if `last_seen_run_id`
   matches the trigger's `run_id` exactly **and** `last_seen_epoch` is newer than both the
   trigger and the watcher state recorded just before the trigger. The OFAT and BO
   controllers also require `last_seen_session_id` to match their own `session_id`. The
   controller then waits (180 s in the fixed-conditions controller,
   `ACK_TO_NEXT_TRIGGER_DELAY_S` = 200 s in the OFAT and BO controllers) and drops the
   next trigger, up to three per hold (`GC_REPLICATES` in the OFAT and BO controllers).

At the end of a run, or after an error, the controller writes one **GC Standby** trigger
to the Standby Triggers folder. The **Standby-Watcher** on the GC PC picks it up and puts
the GC into standby.

---

## Repository layout

```
chloe-autonomous-flow-reactor/
├── README.md
├── .gitignore
├── requirements-reactor-pc.txt
├── requirements-gc-pc.txt
├── docs/
│   ├── file-protocol.md               # every JSON / flag file, field by field
│   ├── hardware.md                    # flow diagram, ports, channel map, valve states, calibrations
│   ├── img/chloe-flow-diagram.svg     # gas-flow schematic used in hardware.md
│   ├── safety.md                      # failure modes and the resulting reactor state
│   └── operating-procedure.md         # step-by-step run procedure and checklists
├── reactor_pc/
│   ├── main_launcher.py               # starts one controller + the ReportWatcher
│   ├── controller_fixed_conditions.py # H2 pre-treatment, then a fixed conditions table
│   ├── controller_ofat.py             # one-factor-at-a-time screening
│   ├── controller_bo.py               # Bayesian optimization campaign
│   ├── report_watcher.py              # quantification, results log, GC acknowledgements
│   ├── ergun_pressure_calibration.py  # Ergun pressure-drop fit for BO partial-pressure mode
│   ├── furnace_control.py             # driver: Love Controls 16B (Modbus RTU)
│   ├── mfc_control.py                 # driver: Aalborg SDPROC (RS-232)
│   ├── valve_control.py               # driver: 11 solenoid valves (NI-DAQmx)
│   ├── pressure_control.py            # driver: pressure transmitter (NI-DAQmx)
│   └── legato_control.py              # driver: KD Scientific Legato 200 syringe pumps (USB)
└── gc_pc/
    ├── launch_gc_scripts.py           # starts the three GC-PC watchers
    ├── jobs_watcher.py                # detects trigger JSONs, runs the macro runner
    ├── macro_runner.py                # records job metadata, sends the ChemStation macro
    ├── gc_data_processing.py          # ChemStation report -> processed JSON
    ├── standby_watcher.py             # detects standby triggers, puts the GC in standby
    ├── standby_macro_runner.py        # sends RunStandby macro
    ├── chemstation_auto_ok.ahk        # AutoHotkey: confirms the "Load Sequence: 8890" dialog
    └── chemstation_macros/            # copy into ChemStation's CORE folder (see Requirements)
        ├── RunAutoSequence.mac        # defines macro RunAutoGCSequence, sent for each GC trigger
        ├── RunPlasticGas_Auto-B.mac   # defines macro RunPlasticGas_Auto-B (GC method, AutoSingleRun template)
        └── RunStandby.mac             # runs the standby GC method at the end of a run
```

### Controllers

All three controllers share the same hardware drivers, GC handshake, operator flags, and
Shutdown Mode. They differ in how they choose the next condition.

| Controller | How conditions are chosen |
|---|---|
| `controller_fixed_conditions.py` | A conditions table written in the script, run in order after the H2 pre-treatment. |
| `controller_ofat.py` | One factor at a time over temperature, H2 flow, and n-butane flow (`OFAT_PLAN_SCCM`). Each stage varies one variable; the candidate with the highest mean ethane yield (current-session rows only) is carried into the next stage. The reference condition is revisited after each stage. |
| `controller_bo.py` | Gaussian-process Bayesian optimization (scikit-optimize) of the mean ethane yield. Fixed or Sobol initialization points come first, then GP-proposed points. The GP works in partial pressures (T, P_H2, P_but) from an Ergun pressure-drop fit, or in mole fractions (T, x_H2, x_but); see `BO_SEARCH_SPACE`. The reference condition is revisited every `BO_REFERENCE_EVERY_N` points. |

The OFAT and BO controllers check their configuration (OFAT plan, BO bounds and
initialization points, reference condition, Ergun fit) **before** they take the process
lock or open any hardware, and visit the reference condition once after the H2
pre-treatment, before the first OFAT stage or BO point. All three controllers share one
process lock, so only one controller can run at a time.

### Ergun pressure-drop calibration

`ergun_pressure_calibration.py` measures the upstream pressure over a flow sweep at fixed
temperature and composition, fits the bed constants alpha and beta of a lumped Ergun
model by non-negative least squares, and then checks the fit at the eight BO
initialization points. It writes `ergun_fit.json` and `ergun_calibration_results.csv` to
Processed-Files. `controller_bo.py` reads `ergun_fit.json` in partial-pressure mode. Run
the calibration again after the bed is repacked or the catalyst is changed.

The script uses the same driver modules as the controllers and takes the same process
lock, so it cannot run while a controller is running. Run it from `reactor_pc/` with
`python ergun_pressure_calibration.py`. It starts with a zero-flow pressure baseline (all
MFCs at zero for `BASELINE_SETTLE_S`), and it ends in Shutdown Mode, also after an error.
The fit file is written atomically, so the BO controller never reads a partial file.

> **Note.** The n-butane viscosity constant (`_SUTH["C4H10"]`) in this script differs from
> the one in `controller_bo.py`. Reconcile the two before the next calibration.

### Hardware drivers

Each driver can be imported by a controller or run on its own for a bench check. Each has
an explicit `open()` / `close()` and can be used as a context manager. **Closing a driver
only releases the port; it never changes a setpoint** (the valve driver is the exception,
see [Safety](#safety)).

| Driver | Instrument | Key behaviour |
|---|---|---|
| `furnace_control.py` | Love Controls Series 16B PID controller (Mellen furnace) | Reads PV; writes SV with read-back verification; checks the "communication write enable" bit before writing; raises on the controller's sensor fault codes instead of reporting them as temperatures. |
| `mfc_control.py` | Aalborg SDPROC, 4 channels (1 H2, 2 N2, 3 n-butane, 4 CH4) | Writes all four setpoints together; rejects (does not clamp) values above 100 % full scale; reads actual flows. Optional `read_only=True` mode. |
| `valve_control.py` | 11 solenoid valves (2-way: normally closed; 3-way: vent when de-energized) on NI 9482 relay modules, two cDAQ chassis | Writes complete named valve states, never single lines, except through the diagnostic `set_valve()`. All relays de-energized at startup. |
| `pressure_control.py` | 4–20 mA upstream pressure transmitter on an NI-9203 | Returns psig using the calibration of the legacy LabVIEW VI: `psig = (I_A - 0.004) * 2142.8`. |
| `legato_control.py` | KD Scientific Legato 200 syringe pumps (one instance per pump) | **Not yet used by any controller** (bench use only). Continuous infusion or targeted-volume injection; `stop()` verifies the motor is idle; targeted injections stop the pump on any abnormal exit, including Ctrl+C. |

### Named valve states

Defined in `valve_control.py`. Run `python valve_control.py` to print the full truth table.

| State | Helper | Origin |
|---|---|---|
| `OPEN_VALVES` | `open_valves()` | Legacy `OpenValves.vi` |
| `CLOSE_VALVES_OTHER_THAN_N2` | `close_all_valves_other_than_n2()` | Legacy `Close-Valves-other-than-N2.vi`; also the shutdown state |
| `CLOSE_VALVES_OTHER_THAN_HYDROGEN` | `close_valves_other_than_hydrogen()` | Legacy `Close-All-Valves-Other-Than-Hydrogen.vi` |
| `NITROGEN_CLOSE` | `n2_valve_close()` | Legacy `Nitrogen-close.vi` |
| `NITROGEN_OPEN_PURGE` | `n2_valve_open_purge()` | Legacy `Nitrogen-open-purge.vi` |
| `DUAL_RED_PRE`, `DUAL_RED` | `dual_red_pre()`, `dual_red()` | Dual-reactor H2 reduction |
| `MODE1_PRE`, `MODE1`, `MODE2_PRE`, `MODE2` | `mode1_pre()` … `mode2()` | Dual-reactor operating modes |
| `ALL_DE_ENERGIZED` | `all_de_energized()` | All relays off; the startup state |

---

## Requirements

### Reactor PC

- **Windows** (process locks use `msvcrt`; instruments are on Windows COM ports).
- **Python 3.10 or newer.**
- **NI-DAQmx driver**, with the two cDAQ chassis named `cDAQ1` and `cDAQ2` in NI MAX.
- Python packages: `pip install -r requirements-reactor-pc.txt`
  (nidaqmx, minimalmodbus, pyserial, openpyxl; numpy, scipy, scikit-optimize, and
  scikit-learn for the BO controller and the Ergun fit).

| Instrument | Interface | Default settings |
|---|---|---|
| Furnace (Love 16B) | Modbus RTU, RS-485 via USB adapter | COM4, 9600 baud, 8-E-1, slave 1 |
| MFCs (Aalborg SDPROC) | RS-232, ASCII | COM7, 9600 baud, 8-N-2 |
| Solenoid valves (NI 9482) | NI-DAQmx digital output | `cDAQ1Mod1`, `cDAQ1Mod2` (reactor 1), `cDAQ2Mod7` (reactor 2) |
| Pressure (NI-9203) | NI-DAQmx current input | `cDAQ1Mod4/ai0` |
| Syringe pumps (Legato 200) | USB (Type B), ASCII | 115200 baud, 8-N-2; one COM port per pump. Defaults in `PUMP_PORTS`: COM5 = pump 1, COM3 = pump 2 (**not yet confirmed**; check in Device Manager) |

All experiments in this branch run on **one reactor (reactor 1)**, fed by the cDAQ1 valve
panel. A second reactor, fed by the cDAQ2 panel (valve names ending in `-2`, N2 and H2
only), is installed in the same furnace only for dual-bed operation, which is developed on
a separate branch. Syringe pump 1 joins the reactor-1 line; pump 2 joins the reactor-2
line. **The valve driver requires both cDAQ chassis even in single-reactor operation**; if
either is missing, the run stops at startup. See `docs/hardware.md` for the flow diagram.

### GC PC

- **Windows**, **Python 3.10 or newer**.
- **Agilent ChemStation** with the acquisition macro `RunAutoGCSequence` (defined in
  `RunAutoSequence.mac`) and the `RunStandby` macro (defined in `RunStandby.mac`)
  installed. The macro runners send the macro **name**, not the file name.
- Python packages: `pip install -r requirements-gc-pc.txt` (includes `pychemstation`).

- **ChemStation macros.** Copy the files in `gc_pc/chemstation_macros/` into ChemStation's
  `CORE` folder if they are not already there (default `C:\Program Files (x86)\Agilent Technologies\ChemStation\CORE`).
  The macro runner uses the same folder: if your ChemStation is installed elsewhere, also
  change `DEFAULT_COMMAND_PATH` in `macro_runner.py`. The `hplc_talk.mac` communication
  macro comes from pychemstation; install it as described in the
  [pychemstation documentation](https://pypi.org/project/pychemstation/). The `hplc_talk.mac` macro needs to be run in Agilent Online Mode before ChemStation can remotely accept macro executions.
- **ChemStation methods**: make sure the `AutoSingleRun.S`, `PlasticGas_Auto-B.M` and `Standby_2023_07_24.M` methods are on the GC PC.

- **AutoHotkey v2**, for `chemstation_auto_ok.ahk`, which confirms the ChemStation
  "Load Sequence" dialog that otherwise stops each automated run.

### Network and shared folders

The two PCs are connected by a direct Ethernet link.

| Folder | Physical location | Written by | Read by |
|---|---|---|---|
| Job Files | Reactor PC, `C:\Scripts\LabVIEW control\Job Files`, shared as `\\192.168.253.1\Job Files` | Controller | Jobs-Watcher |
| Standby Triggers | Reactor PC, `\\192.168.253.1\Standby Triggers` | Controller | Standby-Watcher |
| Processed-Files | GC PC, shared as `\\192.168.253.2\Processed-Files` | GC data processing, ReportWatcher | ReportWatcher, Controller |
| Processed-Files\Intervention | GC PC | Operator | Controller |

The folder name `LabVIEW control` is historical; LabVIEW is no longer used.

---

## Configuration

### 1. Telegram alerts (strongly recommended)

The controllers send Telegram messages when a GC acknowledgement is late and while a
campaign is paused. Credentials are read from environment variables and are **never**
stored in the code.

1. In Telegram, message `@BotFather`, send `/newbot`, and follow the prompts to get a bot
   token.
2. Send any message to your new bot from the account that should receive alerts.
3. Open `https://api.telegram.org/bot<YOUR_TOKEN>/getUpdates` in a browser and copy the
   number at `"chat": {"id": ...}`.
4. On the reactor PC, set the variables in the terminal you launch from (PowerShell):

   ```powershell
   $env:CHLOE_TELEGRAM_BOT_TOKEN = "<your bot token>"
   $env:CHLOE_TELEGRAM_CHAT_ID   = "<your chat id>"
   ```

   or persistently with `setx` (applies to **new** terminals only). Optional:
   `CHLOE_TELEGRAM_API_URL` overrides the Bot API base URL (default
   `https://api.telegram.org`).

The launcher passes its environment to the controller. If the variables are not set, the
controller still runs, but it logs `Telegram alerts: NOT CONFIGURED` at startup and
cannot reach the operator.

### 2. Paths

| Script | Constants |
|---|---|
| `main_launcher.py` | `CONTROLLER_SCRIPT` (which controller to run), `WATCHER_SCRIPT`, `LOG_DIR` |
| Controllers | `TRIGGER_DIR`, `STANDBY_TRIGGER_DIR`, `PROCESSED_DIR`, `LOCK_PATH` (the same lock file in all three) |
| `controller_bo.py` | Also `ERGUN_FIT_PATH` (default `Processed-Files\ergun_fit.json`) and `BO_PREDICTIONS_CSV` |
| `report_watcher.py` | `PROCESSED_DIR`, `LOCK_PATH`, `ERGUN_FIT_PATH` (never processed as a GC result; keep it equal to the BO controller's) |
| `ergun_pressure_calibration.py` | `PROCESSED_DIR`, `OUTPUT_JSON`, `OUTPUT_CSV` |
| `jobs_watcher.py` | `WATCH_DIR`, `MACRO_RUNNER` |
| `macro_runner.py` | `DEFAULT_COMMAND_PATH` (ChemStation `CORE` folder), `LAST_JOB_STATE` |

`main_launcher.py` and `jobs_watcher.py` find the scripts they start relative to their own
folder, so no path edit is needed for a new clone. `launch_gc_scripts.py` starts the GC-PC
scripts by file name only, so run it from `gc_pc/`.

### 3. Ports and channels

COM ports, serial settings, and DAQ channels are set at the top of each driver module.

### 4. Experiment settings (controllers)

Pre-treatment (`HYDROGEN_PRETREATMENT_*`), furnace stabilization (`FURNACE_*`), GC
acknowledgement timing (`GC_ACK_*`), pause limits (`PAUSE_*`), and shutdown setpoints
(`SHUTDOWN_*`) are set at the top of each controller. Flows are entered in **SCCM**
(`PURGE_N2_SCCM`, `HYDROGEN_PRETREATMENT_FLOW_SCCM`, `SHUTDOWN_N2_SCCM`). The
fixed-conditions controller also holds the conditions table:

```python
conditions_sccm = [
    {"T": 200.0, "H2_sccm": 190.0, "N2_sccm": 0.0, "but_sccm": 10.0, "CH4_sccm": 0.0, "hold_s": 4500, "gc_delay_s": 300},
]
```

| Key | Meaning | Units |
|---|---|---|
| `T` | Furnace setpoint | °C |
| `H2_sccm`, `N2_sccm`, `but_sccm`, `CH4_sccm` | MFC setpoints | SCCM (0–500) |
| `hold_s` | Hold time at the condition | s |
| `gc_delay_s` | Wait after the flow change before the hold and the first GC trigger (optional, default 0) | s |

All flows are converted to % of the 500 SCCM MFC full scale when the controller starts,
before any hardware is opened. A flow outside 0–500 SCCM, or a missing or misspelled key,
stops the controller at startup with an error that names the condition. If `N2_sccm` is 0
the valves go to `NITROGEN_CLOSE`; otherwise they go to `OPEN_VALVES`.

### 5. OFAT and BO settings (shared)

| Constant | Meaning | Default |
|---|---|---|
| `TOTAL_FLOW_SCCM` | Total flow. N2 is back-calculated so that H2 + n-butane + N2 = total. | 200 SCCM |
| `REFERENCE_CONDITION_SCCM` | Condition revisited to track catalyst drift (`T_C`, `H2_sccm`, `but_sccm`, `CH4_sccm`) | 200 °C, 190 / 10 / 0 SCCM |
| `CONDITION_HOLD_S`, `CONDITION_GC_DELAY_S` | Hold at each condition; wait after the flow change before the first trigger | 4500 s, 300 s |
| `GC_REPLICATES` | GC triggers per condition | 3 |
| `ACK_TO_NEXT_TRIGGER_DELAY_S` | Wait after an acknowledgement before the next trigger | 200 s |

### 6. OFAT plan (`controller_ofat.py`)

```python
OFAT_START_SCCM = {"T_C": 200.0, "H2_sccm": 190.0, "but_sccm": 10.0, "CH4_sccm": 0.0}

OFAT_PLAN_SCCM = [
    {"stage_name": "temperature", "variable": "T_C", "candidates": [200, 205, 210, 215, 220, 225]},     # °C
    {"stage_name": "hydrogen",    "variable": "H2",  "candidates": [100.0, 122.5, 145.0, 167.5, 190.0]}, # SCCM
    {"stage_name": "butane",      "variable": "but", "candidates": [10.0, 20.0, 30.0, 40.0]},           # SCCM
]
```

Stages run in order. At startup the controller lists every plan combination that would
need negative N2; at run time those candidates are skipped with a log line. Each stage
must return exactly `GC_REPLICATES` results for every candidate, or the controller stops
and enters Shutdown Mode. In the results, `candidate_value` is in °C for temperature and
in % of full scale for H2 and n-butane, as in earlier OFAT data.

### 7. BO settings (`controller_bo.py`)

| Constant | Meaning |
|---|---|
| `BO_SEARCH_SPACE` | `"partial_pressure"`: GP inputs (T_C, P_H2, P_but) in psia, converted to mole fractions with the Ergun fit. The controller stops at startup if `ergun_fit.json` is missing or unusable; it never falls back on its own. `"mole_fraction"`: GP inputs (T_C, x_H2, x_but); no Ergun fit is needed. |
| `BO_BOUNDS` | Search box: `T_C` in °C, `x_H2` and `x_but` as mole fractions. In partial-pressure mode the pressure box is derived from it. |
| `BO_SAFETY_LIMITS` | Hard limits checked immediately before every point runs and never relaxed by the optimizer. `min_x_N2` sets an N2 floor (e.g. 0.10 = 20 SCCM at 200 SCCM). |
| `BO_N_INITIAL`, `BO_INIT_MODE`, `BO_FIXED_INIT_POINTS` | Initialization. `"fixed"` runs the listed `[T_C, x_H2, x_but]` points (exactly `BO_N_INITIAL` of them, each safety-checked at startup); `"sobol"` lets scikit-optimize choose. |
| `BO_MAX_ITERATIONS`, `BO_WALL_CLOCK_MAX_S` | Budget: total points including initialization; wall-clock limit (time spent paused counts). |
| `BO_REFERENCE_EVERY_N` | Reference visit every N points. |
| `BO_MAX_ITERATION_ATTEMPTS` | Runs of the same point if replicates are missing, before Shutdown Mode. |
| `BO_ACQ_FUNC`, `BO_RANDOM_STATE` | Acquisition function and random seed for scikit-optimize. |

### 8. Quantification and watcher timing (`report_watcher.py`)

| Constant | Meaning |
|---|---|
| `TCD_RESPONSE_FACTORS` | Volume fraction per unit area for H2, ethane, propane, n-butane, methane |
| `BUTANE_CAL_POINTS` | Commanded vs. flow-meter-measured n-butane flow (SCCM), with the calibration date in the comment |
| `FULL_SCALE_SCCM` | MFC full scale, imported from `mfc_control.py` so that the controllers and the watcher use one value |
| `STARTUP_SESSION_WAIT_S` | How long the watcher waits at startup for a fresh `_current_session.json` (default 60 s) |
| `BAD_FILE_GRACE_S` | How long a processed JSON may fail on its content before it is moved to `processed file\failed` (default 120 s) |

Update both calibrations whenever the GC or the MFCs are recalibrated. Result quality also
depends on ChemStation's auto-integration: check the calibration table of the acquisition
method so every relevant peak is identified and integrated.

---

## Running an experiment

This section is the short version. The full procedure, with checklists, intervention
steps, end-of-run and recovery steps, and the Ergun calibration, is in
[`docs/operating-procedure.md`](docs/operating-procedure.md).

### Pre-run checklist

**Reactor PC**
- Both cDAQ chassis are connected and powered.
- No LabVIEW VI is running and no NI MAX test panel is open on the valve lines or the
  pressure channel.
- No other program holds the furnace, MFC, or pump COM ports (the SDPROC Control
  software, a serial terminal, or a standalone run of a driver module).
- Telegram variables are set; the PC has internet access.
- `GC_results.csv` is not open in Excel (Excel locks it, and no results or
  acknowledgements are written until it is closed).
- BO in partial-pressure mode: `ergun_fit.json` is from a calibration of the current bed.

**Both PCs**
- The direct Ethernet link is up and all shared folders are reachable.
- No Windows Update is scheduled during the run.
- `Job Files` contains no leftover `*_RUNGC.json` (see [Start the GC PC](#start-the-gc-pc)).

### Bench checks (no run started)

| Command (in `reactor_pc/`) | What it does |
|---|---|
| `python valve_control.py` | Prints the channel map and every valve state. Touches no hardware. |
| `python furnace_control.py` | Menu: offline check, single PV/SV read, live PV monitor. Read-only. |
| `python mfc_control.py` | Menu: offline check, single read, live monitor. **Option 4 writes live setpoints, and they stay after the tool exits.** |
| `python legato_control.py --pump 1` (or `--port COMx`) | Connects to one pump (port from `PUMP_PORTS`, or the port given) and prints its status. Never starts the motor. |
| `python -c "import controller_fixed_conditions as c; c.send_telegram_alert('CHLOE test')"` | Sends a test Telegram message. Opens no hardware. Needs the Processed-Files share, because the module creates its folders on import. |

### Start the GC PC

1. Open ChemStation online mode from the 8890 Control Panel. In its command line, run `macro hplc_talk.mac`, then `HPLCTalk_Run`.
   This enables the communication channel the macro runner uses. Load Sequence template `AutoSingleRun.S`.
2. Double-click `gc_pc\chemstation_auto_ok.ahk` to start it (a green "H" icon appears in
   the system tray). Leave it running for the whole campaign; without it, each GC run
   waits at the "Load Sequence: 8890" dialog until someone clicks OK. Be sure to click "pause script" when no longer using it.
3. Check that `Job Files` on the reactor PC (`C:\Scripts\LabVIEW control\Job Files`)
   contains no `*_RUNGC.json`. The Jobs-Watcher runs every trigger it finds when it starts,
   including triggers left over from an earlier run. Move any you find into a subfolder
   such as `Job Files\_stale`.
4. Open a terminal **in the `gc_pc/` folder** and run:

   ```
   python launch_gc_scripts.py
   ```

   This starts the Jobs-Watcher, the GC data-processing script, and the Standby-Watcher.
   It starts them by relative file name, so it must be run from `gc_pc/`.

### Start the reactor PC

1. Set `CONTROLLER_SCRIPT` in `main_launcher.py` to the controller you want to run, and
   edit that controller's settings.
2. In a terminal with the Telegram variables set, run:

   ```
   python main_launcher.py
   ```

   The launcher starts the controller and the ReportWatcher, prints both outputs with
   `[Controller]` / `[Watcher]` prefixes, and saves a combined log to
   `run_logs\run_history_<timestamp>.txt`.
3. Watch the startup lines: hardware connections, the initial pressure reading, and the
   Telegram status. The OFAT and BO controllers check their configuration first; an error
   there stops the controller before any hardware is opened. The ReportWatcher logs that it
   is waiting up to 60 s for the controller's session file; this is normal (with the
   fixed-conditions controller, which writes no session file, it continues after 60 s).

### End of a run

When the controller finishes, it sends the GC Standby trigger, enters Shutdown Mode, and
exits. **The launcher keeps running**, because the ReportWatcher does not exit on its own.
After a normal finish, every result is already logged. If the run ended early, wait until
any GC analysis in progress has been processed. Then press Ctrl+C in the launcher
terminal to stop the ReportWatcher.

---

## Operator intervention

Drop an empty file with one of these names into `Processed-Files\Intervention\`:

| File | When it is read | Effect |
|---|---|---|
| `pause.flag` | At a condition boundary: between conditions (fixed), before each candidate or reference visit (OFAT), or before each iteration (BO) | Holds the reactor at its current setpoints; the GC is free for other users. Auto-resumes after `PAUSE_MAX_S` (default 6 h) to limit catalyst aging. |
| `resume.flag` | While paused | Continues the campaign. Optimizer / OFAT state is unchanged. |
| `retry.flag` | While a GC acknowledgement is awaited (normal wait and extended wait) | Drops a new trigger for the same condition and replicate with a new `run_id`, and deletes the abandoned trigger file if it has not been consumed. **Use it only if the GC run for the abandoned trigger did not start** (see [Known limitations](#known-limitations)). |
| `extend.flag` | During the extended wait | Pushes the auto-shutdown deadline back by `GC_ACK_EXTENDED_MAX_S`. |
| `shutdown.flag` | While a GC acknowledgement is awaited (normal wait and extended wait) | Enters Shutdown Mode immediately. |

**Late acknowledgements.** If no acknowledgement arrives within `GC_ACK_TIMEOUT_S`
(default 30 min), the controller sends a Telegram alert and waits up to
`GC_ACK_EXTENDED_MAX_S` (default 90 min) for a late acknowledgement or an operator flag,
with a reminder every 30 min. Reactor conditions do not change during the wait. If a late
acknowledgement arrives, the campaign continues with no data loss. If nothing resolves
it, the controller enters Shutdown Mode.

In all three controllers, `retry.flag` and `shutdown.flag` take effect within about a
second at any point while a GC acknowledgement is awaited, so there is no need to wait
for the timeout when you already know a GC run failed. `extend.flag` is read only during
the extended wait. The controllers delete `retry.flag`, `extend.flag`, and
`shutdown.flag` whenever they drop a new trigger, so a flag always applies to the current
trigger; a flag dropped before a trigger is discarded.

No flag is read while the furnace ramps, during the GC delay, during a pause, or for the
rest of a hold after its last acknowledgement. **A `shutdown.flag` dropped in one of these
windows is deleted at the next trigger without being acted on.** After dropping it, check
the log for `shutdown.flag detected`; see `docs/safety.md` for the windows and the planned
fix.

---

## Data outputs

| Output | Location | Contents |
|---|---|---|
| `GC_results.csv` | Processed-Files | **Primary results log.** One row per processed GC run. |
| `GC_results.xlsx` | Processed-Files | Convenience mirror of the CSV. Disabled for the rest of the session after the first write failure (for example, if the file is open in Excel). |
| Run history log | `run_logs\run_history_<timestamp>.txt` (reactor PC) | Combined controller and watcher output, with process ID and timestamp on every controller line. |
| Archived processed JSONs | `Processed-Files\processed file\YYYY-MM-DD\` | Every processed JSON, after its row was logged. |
| Quarantined JSONs | `Processed-Files\processed file\stale_before_session\` | Processed JSONs older than the watcher start that do not belong to the active session. Not logged. |
| Failed JSONs | `Processed-Files\processed file\failed\` | Processed JSONs whose content could not be processed for `BAD_FILE_GRACE_S`. Not logged, not acknowledged. |
| `GP_predicted_optimum.csv` | Processed-Files | BO only: one row per iteration with the GP's predicted optimum, its predicted yield and standard deviation, and the best observed yield. |
| `ergun_fit.json`, `ergun_calibration_results.csv` | Processed-Files | Ergun fit coefficients and the calibration and verification data. |
| Archived triggers | `Job Files\_archive\`, `Job Files\_error\` | Every trigger the Jobs-Watcher handled, by outcome. |

Each results row contains:

- **Identifiers:** source file, `session_id`, `condition_id`, `run_id`, replicate, OFAT
  stage / variable / candidate value, BO iteration.
- **Conditions:** temperature, upstream pressure (psia), commanded and actual flows
  (SCCM), H2 : n-butane ratio.
- **GC data:** raw areas and volume fractions for H2, ethane, propane, n-butane, methane.
- **Carbon basis:** carbon-weighted fractions (n-butane basis: C4 = 1, C3 = 0.75,
  C2 = 0.5, C1 = 0.25), n-butane conversion, ethane yield.
- **Molar balance:** inlet and outlet molar flows and carbon balance, each on three bases:
  commanded flows, actual MFC readings, and the calibrated n-butane flow.

Volume fractions are `area × RF` and are **not** normalized, because the carrier and
diluent gases (e.g. N2) are not quantified.

---

## Data integrity safeguards

- **Atomic file writes.** Trigger, standby, state, and job-metadata JSONs are written to a
  temporary file and then renamed, so no reader sees a partial file.
- **Exact acknowledgement matching.** An acknowledgement counts only if its `run_id`
  matches exactly and its timestamp is newer than the trigger and the pre-trigger
  baseline; the OFAT and BO controllers also require their own `session_id`. A stale
  acknowledgement cannot advance the campaign.
- **Acknowledgements only move forward.** The ReportWatcher acknowledges only processed
  JSONs of the active session, and never moves the acknowledgement back to an older
  `run_id` of the same session. A late result from an abandoned (retried) trigger, or from
  another session, is logged with its own `session_id` but cannot overwrite the
  acknowledgement the controller is waiting for.
- **Stale-file quarantine.** At startup, the ReportWatcher waits up to
  `STARTUP_SESSION_WAIT_S` for the controller to write a fresh `_current_session.json`.
  It then moves processed JSONs that are older than its start time and do not belong to
  that session into `stale_before_session`, without logging them.
- **Sessions.** The OFAT and BO controllers write a new `session_id` to
  `_current_session.json` at startup and tag every trigger with it. OFAT stage selection
  and BO results use only `GC_results.csv` rows with the current `session_id`. The
  acknowledgement carries the `session_id` written in the processed JSON, so restarting
  the ReportWatcher in the middle of a run does not break acknowledgements. The watcher
  keeps its previous acknowledgement state after a restart only if it belongs to the
  active session. The fixed-conditions controller does not use a `session_id`; for it,
  stale files are identified by modification time.
- **One bad file cannot block the rest.** Each processed JSON is handled on its own. A
  file whose content cannot be processed (bad JSON, no `areas`) is moved to
  `processed file\failed` after `BAD_FILE_GRACE_S` and is not acknowledged, so the
  controller's late-acknowledgement handling takes over. Control files
  (`_watcher_state.json`, `_current_session.json`, `ergun_fit.json`) are never treated as
  GC results.
- **Configuration checked before hardware.** The OFAT and BO controllers validate their
  plan, bounds, initialization points, reference condition, and Ergun fit before they
  take the lock or open any instrument.
- **No duplicate rows.** Before appending, the ReportWatcher checks whether the source
  file is already in the CSV, so a file that was logged but not archived is not logged
  twice after a restart.
- **Log before acknowledge.** The acknowledgement is written only after the CSV row,
  and the JSON is archived only after the acknowledgement.
- **Single instance.** All controllers share one process lock (`.Controller.lock`), so
  only one controller of any type can run; the ReportWatcher has its own lock
  (`.ReportWatcher.lock`). A lock is released automatically if its process dies.
- **Retry hygiene.** On `retry.flag`, the abandoned trigger file is deleted if it has not
  been consumed, so a restarted Jobs-Watcher cannot run a job nobody is waiting for.

---

## Safety

### Shutdown Mode

Shutdown Mode runs when a campaign completes, and when the workflow raises an
`Exception`. That includes a furnace stabilization timeout, an unresolved GC
acknowledgement failure, `shutdown.flag`, and a low MFC flow reading. It commands:

- **Valves:** `CLOSE_VALVES_OTHER_THAN_N2`: the N2 2-way and 3-way valves of reactor 1
  energized; all other valves de-energized (2-way valves shut, 3-way valves to vent),
  reactor 2 included.
- **MFCs:** H2, n-butane, CH4 to 0; N2 to `SHUTDOWN_N2_SCCM` (default 100 SCCM).
- **Furnace:** SV to `SHUTDOWN_FURNACE_C` (default 20 °C).

On exit, the valve driver applies the same N2 state again. If a valve write failed during
the run, it instead tries to de-energize all relays (N2 included).

### Optimizer limits

Every BO point is checked against `BO_SAFETY_LIMITS` (temperature limits, maximum H2 and
n-butane mole fractions, optional N2 floor) immediately before it runs. A GP proposal
that fails is replaced by a safe projected point; a fixed initialization point that fails
stops the controller at startup. OFAT candidates that would need negative N2 are skipped.
These checks keep the optimizer inside the configured limits; they do not replace the
hardware protections listed below.

### Known limitations

Read these before running unattended.

- **Ctrl+C during a run does not run Shutdown Mode.** `KeyboardInterrupt` is not an
  `Exception`, so only the cleanup block runs: the valves go to the N2 state, but the MFCs
  keep their last setpoints and the furnace keeps its last SV. In addition, the launcher
  terminates the controller on Ctrl+C, which on Windows ends the process immediately and
  can cut the cleanup short. Use `shutdown.flag` or let the run finish whenever possible.
- **Closing a connection does not change MFC, furnace, or pump state.** If the PC
  crashes, loses power, or the process is killed, the MFCs and the furnace controller
  keep their last commanded values, and a syringe pump in continuous infusion keeps
  running.
- **Relay state after the Python process is killed has not been verified.** Do not assume
  the valves return to the de-energized state without testing it on your hardware.
- **GC results are matched to the most recent trigger.** The GC data-processing script
  labels each report with the metadata in `last_gc_job.json`, which is the last trigger
  sent. (It first looks for a `meta.data_file` match, but no controller writes that
  field.) This is correct only while every report belongs to the latest trigger. It
  fails if you drop `retry.flag` after the GC has already started the abandoned run: that
  late report is labeled with the new `run_id`, the controller accepts it, and the real
  result later adds a second row with the same `run_id`. OFAT then sees too many
  replicates and enters Shutdown Mode. It also fails if `gc_data_processing.py` is
  restarted while older, unprocessed reports remain in the ChemStation data folder.
- **The MFC flow check is limited.** It runs only before each GC trigger, only for H2,
  N2, and n-butane, and only detects flows **below** 50 % of the setpoint.
- **A failed pressure read does not stop the run.** It is logged and recorded as `NA`.
- **This software is not a safety interlock.** Over-temperature and over-pressure
  protection must come from the hardware (for example, the furnace controller's alarm
  settings and a pressure relief valve).

See `docs/safety.md` for the full failure-mode table.

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Startup fails with an NI-DAQmx resource-reservation error | LabVIEW or an NI MAX test panel holds the valve or pressure lines. |
| Startup fails opening a COM port | Another program holds the port (SDPROC Control software, a terminal, a driver run in another window). |
| "Furnace communication writes are disabled" | The Love 16B's communication-write enable bit is off; enable it on the controller. |
| "Another ... instance is already running" | A controller or ReportWatcher is already running on this PC. |
| Trigger file appears in `Job Files\_error` | The macro runner failed; see the Jobs-Watcher console on the GC PC. ChemStation may not be running or `HPLCTalk_Run` was not started. |
| Late-acknowledgement Telegram alert | ChemStation is stuck, or the GC data-processing script or the ReportWatcher stopped. Fix the cause, then drop `retry.flag` or `extend.flag`. |
| ReportWatcher logs `ERROR` and the state file shows an `error` field | A processed JSON could not be processed or logged. Content errors (bad JSON, no `areas`) move the file to `processed file\failed` after `BAD_FILE_GRACE_S`; file-access errors (for example `GC_results.csv` open in Excel) are retried until they clear. Other files keep being processed. |
| ReportWatcher logs `Logged ... but NOT acknowledged` | A late result from an abandoned (retried) trigger, or a result from another session. Expected after a `retry.flag`. |
| BO stops at startup: `ergun_fit.json does not exist` | `BO_SEARCH_SPACE = "partial_pressure"` but there is no fit at `ERGUN_FIT_PATH`. Run the Ergun calibration, or set `BO_SEARCH_SPACE = "mole_fraction"`. |
| OFAT stops with `result mismatch` or `Incomplete data` | A candidate has fewer than `GC_REPLICATES` current-session rows in `GC_results.csv` (a GC run was lost, or its JSON went to `failed`). |
| BO logs `incomplete ... will re-run the same point` | Replicates were missing; the point is re-run up to `BO_MAX_ITERATION_ATTEMPTS` times before Shutdown Mode. |
| `MFC readback too low` and Shutdown Mode | An actual flow was below 50 % of its setpoint: empty cylinder, closed hand valve, or MFC fault. |
| Trigger is archived in `Job Files\_archive` but the GC never starts, then a late-acknowledgement alert | The "Load Sequence" dialog is waiting for OK: `chemstation_auto_ok.ahk` is not running. Start it; the waiting dialog is confirmed within a second. Then drop `retry.flag` only if the GC run did not start. |

---

## Units and conventions

- Flows: entered in **SCCM**. The MFC driver and the trigger metadata (`meta.flows`,
  `meta.actual_flows`) use **% of 500 SCCM full scale**; the ReportWatcher converts them
  back to SCCM in the results.
- BO compositions: **mole fractions** of `TOTAL_FLOW_SCCM`; partial pressures in **psia**
  (mole fraction × upstream pressure).
- Temperatures: **°C**. The Love 16B stores tenths of a degree; the driver converts.
- Pressure: the driver returns **psig**; controllers log and record **psia**
  (psig + 14.7). The trigger-metadata key and the `GC_results.csv` column are named
  `pressure_psi` for continuity with earlier data, but hold **psia**.
- `run_id`: one per GC trigger, `YYYYMMDD_HHMMSS_ffffff_cond<condition_id>_rep<NN>` (OFAT,
  BO; microseconds) or `YYYYMMDD_HHMMSS_cond<condition_id>_rep<NN>` (fixed conditions).
  The timestamp prefix makes string order equal time order.
- `session_id`: one per OFAT or BO controller run, `YYYYMMDD_HHMMSS_ffffff_pid<PID>`.
- Valve helper functions are named after the legacy LabVIEW VIs they replace.

---

## License
To be determined

## Documentation

| Document | Contents |
|---|---|
| `docs/file-protocol.md` | Every JSON and flag file exchanged between the PCs, field by field |
| `docs/hardware.md` | Flow diagram, ports, serial settings, DAQ channel map, valve states, calibrations |
| `docs/safety.md` | Each failure mode and the resulting state of valves, MFCs, furnace, and pumps |
| `docs/operating-procedure.md` | Step-by-step run procedure and checklists |

---

## Authors

Leo Brody, Rorrer Lab, University of Washington, Seattle

## Acknowledgements

Parts of the documentation and code review for this repository were prepared with
assistance from Claude (Anthropic), an AI assistant. All code was written or reviewed,
and tested on the reactor hardware, by the authors, who are responsible for its content.
