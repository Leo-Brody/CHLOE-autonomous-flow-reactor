# Safety

This document lists, for each failure the software can meet, what detects it, what the
software does, and the state it leaves the **valves, MFCs, furnace, and syringe pumps**
in. Everything here is taken from the code in this branch. Where the behavior has not been
verified on the hardware, the document says so.

> **This software is not a safety interlock.** It commands flammable gases (H2,
> n-butane) and a furnace. Over-pressure, over-temperature, gas leaks, and loss of
> ventilation must be handled by hardware and lab procedures that work without this
> software. See [Required hardware protections](#required-hardware-protections).

---

## Contents

- [Safe states](#safe-states)
- [Failure-mode table](#failure-mode-table)
- [When an operator cannot stop a run remotely](#when-an-operator-cannot-stop-a-run-remotely)
- [Known gaps and recommended fixes](#known-gaps-and-recommended-fixes)
- [Required hardware protections](#required-hardware-protections)
- [Tests to run on the hardware](#tests-to-run-on-the-hardware)

---

## Safe states

### Shutdown Mode

`shutdown_mode()` is the same in all three controllers and in
`ergun_pressure_calibration.py`. It runs three steps; each step is attempted even if an
earlier one fails, and failures are raised together at the end.

| Step | Command | Confirmed by the software? |
|---|---|---|
| 1. Valves | `CLOSE_VALVES_OTHER_THAN_N2`: reactor-1 N2 2-way and 3-way energized (N2 to reactor 1); every other valve de-energized (2-way shut, 3-way to vent) | No. The DAQ write succeeds, but the valves have no position feedback. |
| 2. MFCs | H2, n-butane, CH4 to 0; N2 to `SHUTDOWN_N2_SCCM` (100 SCCM) | **No.** The controllers open the MFC driver with `verify=False`, and Shutdown Mode does not read the flows back. |
| 3. Furnace | SV to `SHUTDOWN_FURNACE_C` (20 °C) | Yes. The driver reads the SV back and raises if it does not match. |

What Shutdown Mode does **not** do:

- It does not cool the furnace actively; the furnace cools at its natural rate under N2.
- It does not stop N2. N2 flows at 100 SCCM until someone stops it.
- It does not touch the syringe pumps (no controller in this branch uses them).
- It does not alert the operator if a step fails: the failure is only written to the log.

Around Shutdown Mode, the controllers also:

- write one **GC Standby** trigger, before Shutdown Mode;
- send a Telegram alert when Shutdown Mode starts (**OFAT and BO only**; the
  fixed-conditions controller and the Ergun script send none);
- on exit, close the drivers. `ValveController.close()` applies
  `CLOSE_VALVES_OTHER_THAN_N2` again. Closing the MFC and furnace drivers does **not**
  change their setpoints.

### Valve driver states

| Situation | Valve state |
|---|---|
| `ValveController.open()` | All relays de-energized before any flow path is chosen |
| `ValveController.close()`, no valve fault | `CLOSE_VALVES_OTHER_THAN_N2` (N2 keeps flowing to reactor 1) |
| A valve write fails | All relays de-energized at once (best effort, N2 included); every later valve write is refused |
| `close()` after a valve fault | All relays de-energized again (best effort) |
| Python process killed, PC crash | **Not verified.** NI-DAQmx outputs may hold their last state. |
| cDAQ chassis loses power | Its relays de-energize: 2-way shut, 3-way to vent |

The de-energized state stops **all** gas to the reactor, N2 included: with the 2-way
valves shut, the MFCs push against closed valves and there is no purge flow.

---

## Failure-mode table

"Shutdown Mode" in the response column means the full sequence above: standby trigger,
Shutdown Mode, driver close, controller exits with an error.

### Planned endings

| Event | Response | Valves | MFCs | Furnace | Pumps | Operator alert |
|---|---|---|---|---|---|---|
| Campaign completes | Shutdown Mode | N2 state | N2 100 SCCM, others 0 (not verified) | SV 20 °C | Unchanged | Telegram at shutdown (OFAT, BO) |
| `shutdown.flag` while a GC acknowledgement is awaited | Shutdown Mode within ~1 s | N2 state | N2 100 SCCM, others 0 | SV 20 °C | Unchanged | Telegram |
| `shutdown.flag` at any other time | **Not read, then deleted at the next trigger.** See [below](#when-an-operator-cannot-stop-a-run-remotely). | Unchanged | Unchanged | Unchanged | Unchanged | None |
| GC acknowledgement never arrives (hard deadline: `GC_ACK_TIMEOUT_S` + `GC_ACK_EXTENDED_MAX_S` = 2 h by default; each `extend.flag` adds 90 min) | Holds the condition, Telegram alerts, then Shutdown Mode | Condition state, then N2 state | Condition flows, then N2 only | Condition SV, then 20 °C | Unchanged | Telegram at 30 min, every 30 min, and at shutdown |

### Faults the software detects

| Fault | Detected by | Response | Resulting state |
|---|---|---|---|
| Furnace does not settle within ±2 °C for 60 s inside `FURNACE_TIMEOUT_S` (2 h) | `wait_for_furnace_at_T()` | Shutdown Mode | Shutdown Mode state |
| Furnace sensor fault code (`0x8002`–`0x8007`) | PV read, **only while waiting for the furnace to settle** | Shutdown Mode | Shutdown Mode state |
| Furnace refuses writes (write-enable bit off) | `set_setpoint()` | Shutdown Mode; the furnace step also fails | Valves and MFCs as Shutdown Mode; **furnace stays at its last SV** |
| Actual H2, N2, or n-butane flow below 50 % of setpoint | Read before each GC trigger | Shutdown Mode | Shutdown Mode state |
| MFC reply malformed or missing a channel | Read before each GC trigger | Shutdown Mode | Shutdown Mode state (MFC step may also fail; see next row) |
| MFC serial link lost | Next MFC read or write | Shutdown Mode; the MFC step fails | Valves N2 state; **MFCs keep their last setpoints**; furnace 20 °C |
| Valve write fails | The write itself | All relays de-energized at once, then Shutdown Mode; the valve step fails | **All valves de-energized (no N2 purge)**; MFCs N2 100 SCCM against shut valves; furnace 20 °C |
| OFAT stage missing results or with too many replicates | End of each stage | Shutdown Mode | Shutdown Mode state |
| BO point still missing replicates after `BO_MAX_ITERATION_ATTEMPTS` | End of each iteration | Shutdown Mode | Shutdown Mode state |
| `GC_results.csv` unreadable (8 attempts, 16 s) | OFAT / BO result read | Shutdown Mode | Shutdown Mode state |
| Configuration error (OFAT plan, BO bounds or init points, reference condition, Ergun fit, conditions table) | Startup checks, before the lock and before any driver opens | Controller exits | **Hardware untouched** (whatever state it was in before) |
| A driver fails to open (COM port busy, cDAQ missing) | Startup | Shutdown Mode on the drivers that opened | Drivers that did not open are untouched; a failed valve open de-energizes the relays it reached |
| Second controller started | Process lock | Exits before opening hardware | Untouched; the running controller continues |

### Faults the software does not detect, or detects late

| Fault | What the software does | Consequence |
|---|---|---|
| Furnace over-temperature or sensor fault **during a hold** | Nothing: the PV is read only while waiting for the furnace to settle | Relies on the furnace controller's own alarms |
| Pressure transmitter read fails | Logs it, records `NA`, continues | No action |
| Pressure loop broken (0 mA) | Records −8.6 psig (6.1 psia) as a valid pressure | Wrong pressure in the results and in BO partial-pressure updates |
| Over-pressure | Nothing: the software never acts on pressure | Relies on the relief valve |
| MFC flow **above** its setpoint; CH4 flow | Not checked | No action |
| Any CH4 setpoint > 0 | Recorded as flowing, but no valve state opens CH4 | Metadata wrong; keep CH4 at 0 in this branch |
| cDAQ chassis loses power during a hold | Relays de-energize (all gas stops); pressure reads fail (`NA`) | Detected only at the next valve write (Shutdown Mode). Results logged in between come from a reactor without flow. |
| GC PC, ChemStation, GC data processing, or ReportWatcher stops | No acknowledgement | Late-acknowledgement path: holds the condition up to 2 h, then Shutdown Mode |
| `Processed-Files` share unreachable | Acknowledgements and flags cannot be read | Late-acknowledgement path; operator flags have no effect |
| No internet on the reactor PC | Telegram alerts are logged, not sent | The run continues; the operator is not alerted |

### Process and power failures

| Event | Shutdown Mode? | Valves | MFCs | Furnace | Pumps |
|---|---|---|---|---|---|
| Ctrl+C in the controller's own terminal | **No** (`KeyboardInterrupt` is not an `Exception`) | N2 state applied by `close()` | **Last setpoints** (H2 / n-butane push against shut valves; N2 at its last setpoint, possibly 0) | **Last SV** | Unchanged |
| Ctrl+C in the launcher terminal | **No** | As above **if** cleanup finishes; the launcher also terminates the controller, which on Windows can end it before cleanup | Last setpoints | Last SV | Unchanged |
| Controller process killed, PC crash, PC power loss | No | **Not verified** (may hold the last state) | Last setpoints (if powered) | Last SV (if powered) | A continuous infusion keeps running |
| Pause (`pause.flag`) | No | Condition state held | Condition flows held | Condition SV held | Unchanged |

A pause holds the reactor at the current condition, reactive gases included, for up to
`PAUSE_MAX_S` (6 h), then resumes automatically.

---

## When an operator cannot stop a run remotely

`shutdown.flag` is read **only while a GC acknowledgement is awaited**. The flags are
cleared every time a trigger is dropped, so a `shutdown.flag` dropped at any of these
times is **deleted at the next trigger without being acted on**:

| Window | Typical length |
|---|---|
| Furnace ramp and settling before each condition | Minutes to 2 h (`FURNACE_TIMEOUT_S`) |
| GC delay after the flow change | 5 min (`CONDITION_GC_DELAY_S`, `gc_delay_s`) |
| Rest of a hold after its last acknowledgement | Until the hold ends |
| Pause | Up to 6 h (`PAUSE_MAX_S`) |
| H2 pre-treatment ramp | Until the furnace settles |

During these windows the only ways to stop the run are Ctrl+C (no Shutdown Mode) or
acting on the hardware directly. Until this is fixed (gap 1 below): if you drop
`shutdown.flag`, watch the log for `shutdown.flag detected`. If it does not appear within
a few seconds, the controller is in one of these windows.

---

## Known gaps and recommended fixes

In order of priority. None of these is fixed in this branch yet.

1. **`shutdown.flag` is not honored at all times, and is silently deleted** (see the
   section above). Fix: check `shutdown.flag` in every wait loop (furnace settling, GC
   delay, between triggers, rest of the hold, pause), and stop clearing `shutdown.flag`
   at trigger drop; clear a leftover one only at controller startup, with a log line.
   The rule for operators then becomes "`shutdown.flag` works at any time."
2. **Shutdown Mode is not confirmed and its failures are not reported.** Fix: after
   Shutdown Mode, read the MFC flows back and raise an alert if H2 or n-butane is not near
   zero; send a Telegram alert whenever a Shutdown Mode step fails; add the shutdown
   Telegram alert to the fixed-conditions controller.
3. **A broken pressure loop is recorded as a valid pressure.** Fix: treat currents below
   ~3.6 mA (the usual NAMUR NE 43 fault limit; check the transmitter datasheet) as a
   failed read (`NA`) in `pressure_control.py`.
4. **Furnace PV is not monitored during holds.** Fix: read the PV with each pre-trigger
   reading and stop the run if it leaves a band around the SV.
5. **Ctrl+C skips Shutdown Mode.** Fix: catch `KeyboardInterrupt` in each controller's
   `main()` and run Shutdown Mode before exiting, and have the launcher give the
   controller time to finish instead of terminating it at once.
6. **Valve state after a process kill is unknown.** This needs a hardware test (below),
   not a code change.
7. **Syringe pumps are not part of Shutdown Mode.** No controller uses them in this
   branch; a branch that does must stop them in Shutdown Mode.

---

## Required hardware protections

The software cannot replace these. Confirm each one is in place before running
unattended:

- Pressure relief on the reactor feed line, set below the rating of the weakest component.
- Furnace over-temperature protection on the Love 16B (alarm settings) or an independent
  limit controller.
- Ventilation or enclosure exhaust for the reactor, the vents of the 3-way valves, and the
  reactor exhaust.
- Flammable-gas detection where H2 and n-butane are used, according to your institution's
  rules.
- An N2 supply that lasts through an unattended shutdown (Shutdown Mode keeps N2 at
  100 SCCM indefinitely).
- Manual isolation valves on the H2 and n-butane cylinders, reachable without the software.

---

## Tests to run on the hardware

Run these once, and again after any hardware or driver change. Record the results in
`docs/hardware.md`.

| Test | How | What to record |
|---|---|---|
| Shutdown flag | Start a short fixed-conditions run; drop `shutdown.flag` while a GC acknowledgement is awaited | Time to Shutdown Mode; final valve, MFC, and furnace states |
| Valve state after a process kill | With a safe gas (N2 only), put the valves in `OPEN_VALVES`, then end the Python process from Task Manager | Whether the relays hold or drop |
| cDAQ power loss | Remove power from one chassis with N2 only flowing | Valve states; what the controller logs at the next valve write |
| MFC behavior on SDPROC power loss | With N2 only | Whether the MFCs close or hold flow |
| Pressure loop break | Disconnect the transmitter loop | The value the software records (expected −8.6 psig until gap 3 is fixed) |
| Furnace alarm | Check the 16B alarm configuration | Alarm type and set point |
