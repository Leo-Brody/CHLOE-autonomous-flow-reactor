# File protocol

The reactor PC and the GC PC exchange information **only through files** in shared
folders. This document lists every file in that exchange: where it lives, which script
writes and reads it, every field, and when it is created, changed, moved, or deleted.

For the overall handshake, see [GC trigger / acknowledgement handshake](../README.md#gc-trigger--acknowledgement-handshake)
in the README.

---

## Contents

- [Conventions](#conventions)
- [Folder map](#folder-map)
- [One GC measurement, file by file](#one-gc-measurement-file-by-file)
- [1. GC trigger](#1-gc-trigger-run_id_rungcjson)
- [2. GC Standby trigger](#2-gc-standby-trigger-timestamp_gcstandbyjson)
- [3. last_gc_job.json](#3-last_gc_jobjson)
- [4. Processed JSON](#4-processed-json-areasjson)
- [5. processed_runs.json](#5-processed_runsjson)
- [6. _current_session.json](#6-_current_sessionjson)
- [7. _watcher_state.json (acknowledgement)](#7-_watcher_statejson-acknowledgement)
- [8. Results log: GC_results.csv / .xlsx](#8-results-log-gc_resultscsv--xlsx)
- [9. Operator flags](#9-operator-flags-intervention)
- [10. BO and Ergun files](#10-bo-and-ergun-files)
- [11. Lock files](#11-lock-files)
- [12. Archive and quarantine folders](#12-archive-and-quarantine-folders)
- [Identifiers](#identifiers)

---

## Conventions

- **Atomic writes.** Every JSON that another process reads is written to `<name>.tmp`
  and then renamed to its final name. The readers only look for the final name
  (`*_RUNGC.json`, `*.json`), so they never see a partly written file. This applies to
  triggers, standby triggers, `last_gc_job.json`, processed JSONs,
  `_current_session.json`, `_watcher_state.json`, and `ergun_fit.json`.
- **Encoding.** All JSON and CSV files are UTF-8.
- **Time stamps.** `*_local` fields are local time in ISO 8601 to the second
  (`2026-11-24T12:34:56`). `*_epoch` fields are Unix time in seconds (`time.time()`).
- **Clocks.** Every epoch comparison that decides an acknowledgement uses values from
  the **reactor PC clock** only (trigger time, watcher state, session file). One check
  uses the GC PC clock: the ReportWatcher compares a processed JSON's modification time
  (set by the GC PC) with its own start time, with a 5 s tolerance
  (`SESSION_TIME_TOL_S`), to find stale files. Keep the two PC clocks synchronized.
- **Units.** Flows in trigger metadata are **% of the 500 SCCM MFC full scale**; the
  results log converts them to SCCM. Temperatures are °C. The key `pressure_psi` holds
  **psia** (psig + 14.7) everywhere; the name is kept for continuity with older data.

---

## Folder map

| Folder | Physical location | Network path | Files |
|---|---|---|---|
| Job Files | Reactor PC, `C:\Scripts\LabVIEW control\Job Files` | `\\192.168.253.1\Job Files` | GC triggers |
| Job Files\\_archive, \\_error | Reactor PC | (same share) | Handled triggers |
| Standby Triggers | Reactor PC, `C:\Scripts\LabVIEW control\Standby Triggers` | `\\192.168.253.1\Standby Triggers` | Standby triggers, and their `_archive`, `_error` |
| Processed-Files | GC PC, `C:\Scripts\GC_Watcher\Processed-Files` | `\\192.168.253.2\Processed-Files` | Processed JSONs, `_watcher_state.json`, `_current_session.json`, results log, BO and Ergun files |
| Processed-Files\Intervention | GC PC | (same share) | Operator flags |
| Processed-Files\processed file | GC PC | (same share) | Archived, stale, and failed processed JSONs |
| `C:\Scripts\GC_Watcher` | GC PC (local) | — | `last_gc_job.json` |
| `gc_pc\` (working folder of `launch_gc_scripts.py`) | GC PC (local) | — | `processed_runs.json` |
| `C:\Scripts\LabVIEW control` | Reactor PC (local) | — | Lock files |
| ChemStation data, `C:\Users\Public\Documents\ChemStation\2\Data\AutoGC` | GC PC (local) | — | `*.D` run folders with `report.TXT` |

The folder name `LabVIEW control` is historical.

---

## One GC measurement, file by file

| Step | Script (PC) | Reads | Writes / moves |
|---|---|---|---|
| 1 | Controller (reactor) | `_watcher_state.json` (baseline) | `Job Files\<run_id>_RUNGC.json` |
| 2 | Jobs-Watcher → macro runner (GC) | `<run_id>_RUNGC.json` | `last_gc_job.json`; sends macro `RunAutoGCSequence` |
| 3 | Jobs-Watcher (GC) | — | moves the trigger to `Job Files\_archive` (or `_error`) |
| 4 | ChemStation (GC) | — | `Data\AutoGC\...\<run>.D\report.TXT` |
| 5 | GC data processing (GC) | `report.TXT`, `last_gc_job.json` | `Processed-Files\<seq>__<run>.areas.json`; `processed_runs.json` |
| 6 | ReportWatcher (reactor) | `*.areas.json`, `_current_session.json` | row in `GC_results.csv` / `.xlsx`; `_watcher_state.json`; moves the JSON to `processed file\YYYY-MM-DD` |
| 7 | Controller (reactor) | `_watcher_state.json` | accepts the acknowledgement, waits, then step 1 for the next replicate |

---

## 1. GC trigger: `<run_id>_RUNGC.json`

| | |
|---|---|
| Location | `Job Files` (reactor PC) |
| Written by | Controller, `drop_gc_trigger()` (all three controllers) |
| Read by | Jobs-Watcher (`*_RUNGC.json`), macro runner, GC data processing (from `_archive`) |
| Created | Once per replicate, just after the pressure and actual flows are read |
| Removed | Moved by the Jobs-Watcher to `_archive` after the macro was sent, or to `_error` if the macro runner failed. On `retry.flag` the controller deletes the abandoned trigger if it is still in `Job Files`. |

### Top-level fields

| Field | Type | Meaning |
|---|---|---|
| `command` | string | Always `"RUN_GC"` |
| `run_id` | string | Unique ID of this trigger (see [Identifiers](#identifiers)) |
| `condition_id` | string or int | Condition this replicate belongs to |
| `replicate` | int | Replicate number within the condition, from 1 |
| `method` | string | Always `"MyMethod"` (placeholder; the macro sets the actual GC method) |
| `meta` | object | Condition metadata, below |
| `created_local` | string | Local time the trigger was written |

### `meta` fields

| Field | Set by | Type | Meaning |
|---|---|---|---|
| `T_C` | all | float | Furnace setpoint, °C |
| `flows` | all | object | Commanded setpoints `{"H2", "N2", "but", "CH4"}`, % of full scale |
| `actual_flows` | all | object | MFC readback just before the trigger, same keys, % of full scale |
| `pressure_psi` | all | float or `"NA"` | Upstream pressure just before the trigger, **psia**; `"NA"` if the read failed |
| `session_id` | OFAT, BO | string | Controller session (see [Identifiers](#identifiers)) |
| `ofat_stage` | OFAT, BO | string or null | OFAT stage name; `"bayes_opt"` for BO points; `"<stage>_reference"` for reference visits; null for the H2 pre-treatment |
| `ofat_variable` | OFAT, BO | string or null | `"T_C"`, `"H2"`, `"but"` (OFAT); `"bo"` (BO); `"reference"` (reference visits) |
| `candidate_value` | OFAT, BO | float, string, or null | OFAT: the candidate, °C for `T_C` and **% of full scale** for `H2` / `but`. BO: `"iter_NNN"`. Reference: `"fixed_reference"` |
| `run_role` | OFAT, BO | string | `"screen"` or `"reference"` |
| `bo_iter` | BO | int | BO iteration, from 1 |
| `bo_point` | BO | list | `[T_C, x_H2, x_but]` that was run (mole fractions) |
| `bo_attempt` | BO | int | Attempt number for this point (re-run if replicates were missing) |
| `ergun_P_up_pred_psia`, `ergun_P_H2_pred_psia`, `ergun_P_but_pred_psia` | BO, partial-pressure mode | float | Ergun-predicted upstream, H2, and n-butane pressures, psia |
| `retry_of` | all, on retry | string | `run_id` of the abandoned trigger this one replaces |
| `retry_attempt` | all, on retry | int | 2 for the first retry, then 3, … |

The fixed-conditions controller sets only `T_C`, `flows`, `actual_flows`,
`pressure_psi`, and (on retry) `retry_of` / `retry_attempt`. The H2 pre-treatment of the
OFAT and BO controllers sets `session_id`, `T_C`, and `flows`, plus the per-trigger
fields.

### Example (OFAT, hydrogen stage)

```json
{
  "command": "RUN_GC",
  "run_id": "20261124_143015_123456_condhydrogen_2_rep01",
  "condition_id": "hydrogen_2",
  "replicate": 1,
  "method": "MyMethod",
  "meta": {
    "session_id": "20261124_090012_654321_pid4312",
    "T_C": 215.0,
    "flows": {"H2": 24.5, "N2": 13.5, "but": 2.0, "CH4": 0.0},
    "ofat_stage": "hydrogen",
    "ofat_variable": "H2",
    "candidate_value": 24.5,
    "run_role": "screen",
    "pressure_psi": 19.42,
    "actual_flows": {"H2": 24.6, "N2": 13.4, "but": 2.0, "CH4": 0.0}
  },
  "created_local": "2026-11-24T14:30:15"
}
```

> **Leftover triggers are run.** The Jobs-Watcher runs every `*_RUNGC.json` it finds
> when it starts, including triggers left over from an earlier run. Before you start the
> GC PC scripts, make sure `Job Files` holds no `*_RUNGC.json`.

---

## 2. GC Standby trigger: `<timestamp>_GCSTANDBY.json`

| | |
|---|---|
| Location | `Standby Triggers` (reactor PC) |
| Written by | Controller, `drop_gc_standby_trigger()`: at the end of a run and after an exception, **at most once per controller run** |
| Read by | Standby-Watcher (any `*.json`), standby macro runner |
| Removed | Moved to `Standby Triggers\_archive` after the macro was sent, or `_error` on failure |

| Field | Type | Meaning |
|---|---|---|
| `command` | string | `"GC_STANDBY"` (the Standby-Watcher also accepts `"GCSTANDBY"`, `"STANDBY"`; other commands are skipped) |
| `run_id` | string | `YYYYMMDDHHMMSS_GCSTANDBY` |
| `reason` | string | `"Completed ofat run"`, `"Completed bayes_opt run"`, `"Completed All Conditions."`, or `"Exception: …"` |
| `meta` | object | `{"source": "ofat" \| "bayes_opt" \| "sweep_conditions"}`; on normal completion of OFAT / BO also `best_conditions` (OFAT: best point in %FS; BO: campaign summary) |
| `created_local` | string | Local time the trigger was written |
| `macro` | string | Optional. Macro to send (default `"RunStandby"`). The Standby-Watcher writes this field into the file before it runs the macro. |

---

## 3. `last_gc_job.json`

| | |
|---|---|
| Location | `C:\Scripts\GC_Watcher\last_gc_job.json` (GC PC, local) |
| Written by | Macro runner, for **every** trigger, before it sends the macro |
| Read by | GC data processing |
| Lifetime | Overwritten by the next trigger; never deleted |

| Field | Meaning |
|---|---|
| `job_path` | Path of the trigger file that was run |
| `run_id`, `condition_id`, `replicate`, `method`, `command`, `meta` | Copied from the trigger |
| `T_C`, `flows` | Copies of `meta.T_C` and `meta.flows`, for quick reading |
| `sent_local` | Local time the macro was sent |

This file is how a GC result gets its trigger metadata (see the matching rule in
[section 4](#4-processed-json-areasjson)).

---

## 4. Processed JSON: `*.areas.json`

| | |
|---|---|
| Location | `Processed-Files` (GC PC) |
| Name | `<sequence folder>__<run folder>.areas.json`, e.g. `AutoSingleRun_2026-11-24_14-31-02__14-31-05.D.areas.json` (characters other than letters, digits, `.`, `_`, `-` become `_`) |
| Written by | GC data processing, once per new `report.TXT` under the ChemStation `AutoGC` data folder |
| Read by | ReportWatcher |
| Removed | Moved by the ReportWatcher to `processed file\YYYY-MM-DD` after its row is logged, to `stale_before_session` if stale, or to `failed` if unprocessable (see [section 12](#12-archive-and-quarantine-folders)) |

| Field | Type | Meaning |
|---|---|---|
| `areas` | object | `{species: area}` from the **External Standard Report, Signal 1, "TCD2 B, Back Signal"** only. If a species appears twice, the larger area is kept. |
| `source_report` | string | Path of the `report.TXT` |
| `data_file`, `sample_name`, `injection_date`, `method` | string | From the report header |
| `run_id`, `condition_id`, `replicate` | | From the matched job (empty / null if none) |
| `job_method` | string | `method` of the matched job |
| `job_meta` | object | `meta` of the matched job: everything in [the trigger's `meta`](#meta-fields) |

The ReportWatcher uses `areas` keys `H2`, `ethane`, `propane`, `n-butane`, `methane`
(missing species count as 0). No file is written if no areas were parsed or any area is
negative; the error is printed in the GC data-processing console.

### Matching a report to its trigger

1. The script looks in `Job Files\_archive` for a trigger whose `meta.data_file` equals
   the report's `Data File`. **No controller writes `meta.data_file`, so this step never
   matches.**
2. It then uses `last_gc_job.json`, i.e. the **most recent trigger sent**.

This is correct only while every report belongs to the latest trigger. It is wrong if:

- `retry.flag` is used after the GC already started the abandoned run: the late report is
  labeled with the new `run_id` (see Known limitations in the README);
- `gc_data_processing.py` is restarted, or `processed_runs.json` is deleted, while
  unprocessed reports remain in the `AutoGC` folder: they all get the latest trigger's
  metadata.

---

## 5. `processed_runs.json`

| | |
|---|---|
| Location | Working folder of the GC data-processing script (`gc_pc\` when started with `launch_gc_scripts.py`) |
| Written by / read by | GC data processing |
| Content | JSON list of the `*.D` run folders (resolved, case-normalized paths) already exported |

It stops the same run from being exported twice after a restart. **Do not delete it**
while reports that were already processed remain in the `AutoGC` folder: they would be
exported again, all labeled with the latest trigger (see [section 4](#matching-a-report-to-its-trigger)).

---

## 6. `_current_session.json`

| | |
|---|---|
| Location | `Processed-Files` |
| Written by | OFAT and BO controllers, once at startup (after the configuration checks and the process lock, before any hardware is opened). **Not** written by the fixed-conditions controller. |
| Read by | ReportWatcher, at startup and on every poll |

| Field | Type | Meaning |
|---|---|---|
| `session_id` | string | The controller's session |
| `written_local` | string | Local time written |
| `written_epoch` | float | Time written; the watcher trusts the file only if `written_epoch` ≥ watcher start − 10 s (`SESSION_FRESHNESS_TOL_S`) |

At startup the ReportWatcher waits up to `STARTUP_SESSION_WAIT_S` (60 s) for a fresh
file. If none appears (fixed-conditions run, or a watcher restart mid-run), it runs with
no active session.

---

## 7. `_watcher_state.json` (acknowledgement)

| | |
|---|---|
| Location | `Processed-Files` |
| Written by | ReportWatcher only |
| Read by | Controllers (acknowledgement), ReportWatcher (restart) |

| Field | Type | Meaning |
|---|---|---|
| `watcher` | string | Always `"processed_files_watcher"` |
| `updated_local` | string | Local time of this write |
| `last_seen_file` | string | Processed JSON name (then its archive name) |
| `last_seen_epoch` | float | Time the acknowledged JSON was logged (reactor PC clock) |
| `last_seen_run_id` | string | `run_id` of the acknowledged JSON |
| `last_seen_session_id` | string | `job_meta.session_id` of the acknowledged JSON (empty for fixed-conditions runs) |
| `total_seen` | int | Processed JSONs logged since watcher start |
| `error` | string | Empty, or `repr()` of the last processing error; acknowledgement fields are unchanged by an error write |

### When it is written

- **Watcher start:** reset (`last_seen_epoch = 0`, empty `run_id`). It keeps the previous
  acknowledgement only if that belongs to the active session (watcher restart mid-run).
- **After each processed JSON is logged**, twice: before and after archiving, with the
  same epoch. Not written for a JSON from another session (when the active session is
  known), or for an older `run_id` than the one already acknowledged in the same session.
- **On an error:** only `error` and `updated_local` change.

### Acceptance rule (controllers)

A controller accepts the acknowledgement for its trigger only if **all** hold:

1. `last_seen_run_id` == the trigger's `run_id` (exact);
2. `last_seen_epoch` ≥ the time the trigger was dropped;
3. `last_seen_epoch` > the value it read just before dropping the trigger;
4. OFAT and BO only: `last_seen_session_id` == the controller's `session_id`.

---

## 8. Results log: `GC_results.csv` / `.xlsx`

| | |
|---|---|
| Location | `Processed-Files` |
| Written by | ReportWatcher: one row per logged processed JSON, appended. The `.xlsx` is a mirror, disabled for the rest of the watcher run after its first write failure. |
| Read by | OFAT controller (stage results), BO controller (iteration results), people |
| Duplicate key | `source_json`: a processed JSON whose name is already in the CSV is not appended again |

The header is written when the file is created; rows from all sessions accumulate in
the same file. Columns, in order:

| Group | Columns |
|---|---|
| Bookkeeping | `logged_at`, `source_json`, `session_id`, `condition_id`, `run_id`, `replicate` |
| Campaign | `ofat_stage`, `ofat_variable`, `candidate_value`, `bo_iter` (copied from `job_meta`) |
| Conditions | `T_C`, `pressure_psi` (psia), `flow_H2_sccm`, `flow_but_sccm`, `flow_N2_sccm`, `P_H2_over_P_but`, `actual_flow_H2_sccm`, `actual_flow_but_sccm`, `actual_flow_N2_sccm`, `actual_P_H2_over_P_but` |
| GC areas | `area_H2`, `area_ethane`, `area_propane`, `area_n-butane`, `area_methane` |
| Volume fractions | `volfrac_<species>` (area × response factor, not normalized) |
| Carbon basis | `cfrac_n-butane`, `cfrac_propane`, `cfrac_ethane`, `cfrac_methane`, `cfrac_total`, `cpercent_<species>`, `butane_conversion`, `ethane_yield` |
| Molar balance, commanded flows | `mol_butane_in_per_min`, `mol_<species>_out_per_min`, `total_moles_C_out_per_min`, `c_balance` |
| Molar balance, actual flows | `actual_mole_butane_in_per_min`, `actual_mol_<species>_out_per_min`, `actual_total_moles_C_out_per_min`, `actual_c_balance` |
| Molar balance, calibrated n-butane | `cal_flow_but_sccm`, `cal_mole_butane_in_per_min`, `cal_mol_<species>_out_per_min`, `cal_total_moles_C_out_per_min`, `c_balance_cal_corrected` |

There is **no `run_role` column**. The controllers separate reference visits by
`ofat_stage` (`"<stage>_reference"`) instead.

### What the controllers read

| Controller | Rows used | Columns used |
|---|---|---|
| OFAT | `session_id` == own session and `ofat_stage` == stage name | `candidate_value` (rounded to 6 decimals), `ethane_yield` |
| BO | `session_id` == own session, `ofat_stage` == `"bayes_opt"`, `bo_iter` == iteration | `run_id` (replicate from the `_repNN` suffix; the latest `run_id` per replicate wins), `ethane_yield`, `pressure_psi` |

---

## 9. Operator flags (`Intervention\`)

Each flag is an **empty file** in `Processed-Files\Intervention\`; only its name matters.
The operator creates it; the controller deletes it when it acts on it.

| Flag | Read | Deleted |
|---|---|---|
| `pause.flag` | At each condition boundary | On entering the pause (together with any old `resume.flag`) |
| `resume.flag` | Every `PAUSE_POLL_S` (30 s) while paused | When acted on. A `resume.flag` dropped while not paused stays until the next pause starts, which deletes it. |
| `retry.flag` | About every second while an acknowledgement is awaited (normal wait and extended wait) | When acted on |
| `shutdown.flag` | Same as `retry.flag` | When acted on |
| `extend.flag` | During the extended wait only | When acted on |

**When stale flags are cleared:** in all three controllers, `retry.flag`,
`extend.flag`, and `shutdown.flag` are deleted each time a new trigger is dropped, and
again when a late acknowledgement arrives. A flag therefore always refers to the current
trigger; a flag dropped before a trigger is discarded.

If `retry.flag` and `shutdown.flag` are both present, shutdown wins.

---

## 10. BO and Ergun files

### `GP_predicted_optimum.csv` (BO)

`Processed-Files`, written by `controller_bo.py`: one row per BO iteration, appended and
closed each time. Columns: `session_id`, `timestamp_local`, `bo_iter`,
`n_observations`, `gp_fitted` (`yes` / `no`), `search_space`
(`ergun(T,P_H2,P_but)` or `molfrac(T,x_H2,x_but)`), `T_C_opt`, `x_H2_opt`, `x_but_opt`,
`P_up_opt_psia`, `P_H2_opt_psia`, `P_but_opt_psia`, `predicted_yield`,
`predicted_yield_std`, `best_observed_yield`, `notes`. Columns that do not apply to the
search space are empty.

### `ergun_fit.json`

`Processed-Files`, written atomically by `ergun_pressure_calibration.py`; read by
`controller_bo.py` in partial-pressure mode. The ReportWatcher never processes it.

| Field | Meaning |
|---|---|
| `alpha`, `beta` | Fitted bed constants. **Read by the BO controller.** |
| `P_atm_psia` | Downstream reference pressure (14.696). **Read by the BO controller** (default 14.696 if absent). |
| `calib_T_C`, `calib_x_H2`, `calib_x_N2`, `calib_x_but` | Calibration condition |
| `verify_flow_sccm`, `FS_SCCM` | Verification flow; MFC full scale |
| `P_baseline_psia`, `P_baseline_std_psi` | Zero-flow baseline |
| `feat_corr`, `calib_r2`, `calib_rmse_psi`, `verify_r2`, `verify_rmse_psi` | Fit diagnostics |
| `calib_records`, `calib_rejected`, `verify_records`, `verify_rejected` | Per-point data |
| `fitted_at`, `description` | Time stamp; model description |

### `ergun_calibration_results.csv`

`Processed-Files`, written by `ergun_pressure_calibration.py`. Three sections separated
by blank rows: fit summary (key, value), Phase 1 calibration points, Phase 2
verification points, each followed by its rejected points.

---

## 11. Lock files

| File | Held by | Effect |
|---|---|---|
| `C:\Scripts\LabVIEW control\.Controller.lock` | Any controller, or `ergun_pressure_calibration.py` | Only one of them can run at a time |
| `C:\Scripts\LabVIEW control\.ReportWatcher.lock` | ReportWatcher | Only one ReportWatcher can run |

The lock is a byte lock on the open file, released when the process ends (also on a
crash). The file itself stays on disk; you do not need to delete it.

---

## 12. Archive and quarantine folders

| Folder | Filled by | Content |
|---|---|---|
| `Job Files\_archive` | Jobs-Watcher | Triggers whose macro was sent |
| `Job Files\_error` | Jobs-Watcher | Triggers whose macro runner failed |
| `Standby Triggers\_archive`, `_error` | Standby-Watcher | Same, for standby triggers |
| `processed file\YYYY-MM-DD` | ReportWatcher | Processed JSONs, after their row was logged |
| `processed file\stale_before_session\YYYY-MM-DD` | ReportWatcher | Processed JSONs older than the watcher start that do not belong to the active session. Not logged. |
| `processed file\failed\YYYY-MM-DD` | ReportWatcher | Processed JSONs whose content could not be processed for `BAD_FILE_GRACE_S` (120 s). Not logged, not acknowledged. |

In the ReportWatcher folders, if a file with the same name already exists, `_HHMMSS` is
added to the new name. A stale or failed JSON can be moved back into
`Processed-Files` by hand to process it again.

---

## Identifiers

| ID | Format | Example |
|---|---|---|
| `session_id` (OFAT, BO) | `YYYYMMDD_HHMMSS_ffffff_pid<PID>` | `20261124_090012_654321_pid4312` |
| `run_id` (OFAT, BO) | `YYYYMMDD_HHMMSS_ffffff_cond<condition_id>_rep<NN>` | `20261124_143015_123456_condhydrogen_2_rep01` |
| `run_id` (fixed conditions) | `YYYYMMDD_HHMMSS_cond<condition_id>_rep<NN>` | `20261124_143015_cond3_rep02` |
| Standby `run_id` | `YYYYMMDDHHMMSS_GCSTANDBY` | `20261124183000_GCSTANDBY` |

The time-stamp prefix makes string order equal time order within one format; the
ReportWatcher relies on this so that the acknowledgement never moves back to an older
`run_id` of the same session.

`condition_id` values:

| Controller | Condition | `condition_id` |
|---|---|---|
| All | H2 pre-treatment | `Hydrogen Pretreatment` (contains a space; it also appears in the `run_id` and file name) |
| Fixed conditions | Conditions table | `1`, `2`, … (row number) |
| OFAT | Candidate | `<stage_name>_<index>`, e.g. `temperature_3` |
| OFAT, BO | Reference visit | `reference_after_<stage>`, e.g. `reference_after_hydrogen`, `reference_after_pre_optimization_campaign`, `reference_after_bo_iter_005` |
| BO | Point | `bo_iter_<NNN>`, e.g. `bo_iter_012` |
