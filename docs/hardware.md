# Hardware

This document describes the reactor and GC hardware as the software sees it: instruments,
ports, channels, units, valve states, and calibrations. Everything here is taken from the
driver modules and the calibration constants in the code; the file and constant are named
so you can check them. Items the code does not record are listed under
[Not yet documented](#not-yet-documented).

---

## Contents

- [Overview](#overview)
- [Flow diagram](#flow-diagram)
- [Reactors and gas paths](#reactors-and-gas-paths)
- [Mass flow controllers (Aalborg SDPROC)](#mass-flow-controllers-aalborg-sdproc)
- [Furnace controller (Love 16B)](#furnace-controller-love-16b)
- [Solenoid valves (NI 9482)](#solenoid-valves-ni-9482)
- [Pressure transmitter (NI-9203)](#pressure-transmitter-ni-9203)
- [Syringe pumps (Legato 200)](#syringe-pumps-legato-200)
- [Gas chromatograph (Agilent 8890, ChemStation)](#gas-chromatograph-agilent-8890-chemstation)
- [Calibrations](#calibrations)
- [Not yet documented](#not-yet-documented)

---

## Overview

| Instrument | Model | Interface | Port / channel | Driver |
|---|---|---|---|---|
| Furnace temperature controller | Love Controls Series 16B (Dwyer), on the Mellen furnace | Modbus RTU, RS-485 via USB adapter | `COM4` | `furnace_control.py` |
| Mass flow controllers (4) | Aalborg MFCs on an SDPROC command module | RS-232, ASCII | `COM7` | `mfc_control.py` |
| Solenoid valves (11) | NI 9482 relay modules in two NI CompactDAQ chassis | NI-DAQmx digital output | `cDAQ1Mod1`, `cDAQ1Mod2`, `cDAQ2Mod7` | `valve_control.py` |
| Upstream pressure transmitter | 4–20 mA transmitter on an NI-9203 | NI-DAQmx current input | `cDAQ1Mod4/ai0` | `pressure_control.py` |
| Syringe pumps (2) | KD Scientific Legato 200 | USB (Type B) virtual COM port, ASCII | `COM5`, `COM3` (not yet confirmed) | `legato_control.py` |
| Gas chromatograph | Agilent 8890 with TCD, on the GC PC | ChemStation macros via `pychemstation` | — | `gc_pc/` scripts |

COM port numbers can change if a USB adapter is plugged into a different socket. Check them
in Device Manager → Ports (COM & LPT) and update the `PORT` / `PUMP_PORTS` constant at the
top of the driver.

---

## Flow diagram

![CHLOE gas-flow schematic](img/chloe-flow-diagram.svg)

Gas flows from the MFCs (right) through the valve panels to the furnace (left). Valve
numbers match the [channel map](#channel-map). Dashed grey parts are used only in
dual-bed mode, which lives on a separate branch.

---

## Reactors and gas paths

- **Normal operation uses one reactor (reactor 1)** in the furnace. Every OFAT, BO, and
  fixed-conditions experiment in this branch runs on reactor 1.
- **A second reactor (reactor 2) is installed only for dual-bed operation**, which is
  developed on a separate branch. Both reactors then sit in the same furnace and share one
  temperature setpoint.
- **Reactor 1** is fed by the bottom valve panel (`cDAQ1`): N2, H2, and the hydrocarbon
  line (n-butane, CH4). **Reactor 2** is fed by the top valve panel (`cDAQ2`, valve names
  ending in `-2`): N2 and H2 only.
- Each gas has one MFC. The N2 and H2 lines split to both panels after their MFCs.
- n-butane and CH4 join after their 2-way valves and share one 3-way valve (#6).
- On the reactor-1 feed line, after the valve panel, sit the pressure transmitter and
  then the syringe pump 1 junction. Syringe pump 2 joins the reactor-2 line.
- The reactor outlet goes to the exhaust. Where the GC samples it is not yet documented.
- **The valve driver requires both cDAQ chassis**, also in single-reactor operation: the
  run stops at startup if `cDAQ2` is missing. The reactor-2 valves stay de-energized
  (shut / to vent) in every state the controllers in this branch use.

---

## Mass flow controllers (Aalborg SDPROC)

| Setting | Value |
|---|---|
| Port | `COM7` |
| Serial | 9600 baud, 8 data bits, no parity, 2 stop bits; ASCII, carriage-return terminated |
| Full scale | 500 SCCM = 100 % (`FULL_SCALE_SCCM`, the single source for all scripts) |
| Units on the wire | **% of full scale**, not SCCM (40.0 % = 200 SCCM) |

| SDPROC channel | Gas | Code key |
|---|---|---|
| 1 | H2 | `H2` |
| 2 | N2 | `N2` |
| 3 | n-butane | `but` |
| 4 | CH4 | `CH4` |

**Commands.** `SP <channel> <setpoint>\r` sets one channel, e.g. `SP 1 40.000\r`. `SD\r`
reads all four channels in one line (e.g. `#1= 38.0%I #2= 0.0%I …`); the driver also
accepts `:` as the separator and a trailing `*` (channel ADC uncalibrated).

**Behavior.**
- All four setpoints are always written together. The SDPROC cannot report its
  setpoints, so the driver keeps the last commanded set (`last_commanded()`).
- A setpoint above 100 % or below 0 % is **rejected** (raises), never clamped. This is a
  sanity limit only; experiment limits belong to the controllers (`BO_SAFETY_LIMITS`, the
  conditions table checks).
- Closing the connection does not change the flows: the MFCs hold their last setpoints.
- The controllers compare actual flows with setpoints before each GC trigger: an H2, N2,
  or n-butane reading below 50 % of its setpoint stops the run (Shutdown Mode). CH4 is
  not checked.
- `python mfc_control.py` opens a bench menu. **Option 4 writes live setpoints, and they
  remain after the tool exits.**

---

## Furnace controller (Love 16B)

| Setting | Value |
|---|---|
| Port | `COM4` |
| Serial | Modbus RTU, 9600 baud, 8 data bits, **even** parity, 1 stop bit, slave address 1 |
| PV register | `0x1000`, tenths of °C (function code 03) |
| SV register | `0x1001`, tenths of °C (read 03, write 06) |
| Communication-write enable | bit `0x0810`; must be on, or every SV write is refused |

**Behavior.**
- `set_setpoint()` checks the write-enable bit, writes the SV, and reads it back; a
  difference of more than 0.05 °C raises an error.
- PV fault codes are raised as errors, never returned as temperatures: `0x8002` initial
  process, `0x8003` sensor not connected, `0x8004` sensor input error, `0x8006` ADC input
  error, `0x8007` memory error.
- The driver writes only the setpoint. PID tuning and alarms are set on the instrument.
- The controllers wait until the PV stays within ±`FURNACE_BAND_C` (2 °C) for
  `FURNACE_STABLE_S` (60 s), with a `FURNACE_TIMEOUT_S` (2 h) limit that ends in Shutdown
  Mode.
- Shutdown Mode sets the SV to 20 °C. The furnace then cools at its natural rate; there is
  no active cooling.

---

## Solenoid valves (NI 9482)

Two NI CompactDAQ chassis, named `cDAQ1` and `cDAQ2` in NI MAX, both required. The NI 9482
is an electromechanical relay module.

- **2-way valves:** energized = open, de-energized = shut.
- **3-way valves:** energized = flow to the reactor, de-energized = flow to vent.

The de-energized state of every relay is the intended safe state (2-way shut, 3-way to
vent). Losing power to a chassis de-energizes its relays.

### Channel map

| # | Name in code | DAQ label | Physical channel | Type | Reactor |
|---|---|---|---|---|---|
| 0 | `N2_2way` | Mod1N2 | `cDAQ1Mod1/port0/line0` | 2-way | 1 |
| 1 | `N2_3way` | Mod1N3 | `cDAQ1Mod1/port0/line1` | 3-way | 1 |
| 2 | `H2_2way` | Mod1H2 | `cDAQ1Mod1/port0/line2` | 2-way | 1 |
| 3 | `H2_3way` | Mod1H3 | `cDAQ1Mod1/port0/line3` | 3-way | 1 |
| 4 | `butane_2way` | Mod2B2 | `cDAQ1Mod2/port0/line0` | 2-way | 1 |
| 5 | `methane_2way` | Mod2M2 | `cDAQ1Mod2/port0/line1` | 2-way | 1 |
| 6 | `hydrocarbon_3way` | Mod2G3 | `cDAQ1Mod2/port0/line2` | 3-way (hydrocarbon line) | 1 |
| 7 | `N2_2way-2` | Mod7N2 | `cDAQ2Mod7/port0/line0` | 2-way | 2 (dual-bed only) |
| 8 | `N2_3way-2` | Mod7N3 | `cDAQ2Mod7/port0/line1` | 3-way | 2 (dual-bed only) |
| 9 | `H2_2way-2` | Mod7H2 | `cDAQ2Mod7/port0/line2` | 2-way | 2 (dual-bed only) |
| 10 | `H2_3way-2` | Mod7H3 | `cDAQ2Mod7/port0/line3` | 3-way | 2 (dual-bed only) |

### Valve states

■ = energized, · = de-energized. Columns are the channel numbers above. Generated from
`valve_control.py`; `python valve_control.py` prints the same states from the code (valves as rows), without touching the hardware.

| State | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `OPEN_VALVES` | ■ | ■ | ■ | ■ | ■ | · | ■ | · | · | · | · |
| `CLOSE_VALVES_OTHER_THAN_N2` | ■ | ■ | · | · | · | · | · | · | · | · | · |
| `CLOSE_VALVES_OTHER_THAN_HYDROGEN` | ■ | · | ■ | ■ | ■ | · | · | · | · | · | · |
| `NITROGEN_CLOSE` | ■ | · | ■ | ■ | ■ | · | ■ | · | · | · | · |
| `NITROGEN_OPEN_PURGE` | ■ | ■ | ■ | · | ■ | · | · | · | · | · | · |
| `DUAL_RED_PRE` | · | · | ■ | · | · | · | · | · | · | ■ | · |
| `DUAL_RED` | · | · | ■ | ■ | · | · | · | · | · | ■ | ■ |
| `MODE1_PRE` | · | · | ■ | · | · | · | · | ■ | ■ | ■ | · |
| `MODE1` | · | · | ■ | ■ | · | · | · | · | · | ■ | ■ |
| `MODE2_PRE` | · | · | ■ | ■ | · | · | · | ■ | · | ■ | ■ |
| `MODE2` | · | · | ■ | ■ | · | · | · | ■ | ■ | · | · |
| `ALL_DE_ENERGIZED` | · | · | · | · | · | · | · | · | · | · | · |

### Where each state is used

| State | Used by the controllers when |
|---|---|
| `ALL_DE_ENERGIZED` | Startup: `ValveController.open()` applies it before any flow path is chosen |
| `NITROGEN_OPEN_PURGE` | Furnace ramp before the H2 pre-treatment (N2 purge); Ergun calibration ramp |
| `CLOSE_VALVES_OTHER_THAN_HYDROGEN` | H2 pre-treatment hold |
| `OPEN_VALVES` | Any condition with N2 setpoint > 0 |
| `NITROGEN_CLOSE` | Any condition with N2 setpoint = 0 (N2 3-way to vent; N2 2-way stays open) |
| `CLOSE_VALVES_OTHER_THAN_N2` | Shutdown Mode, and `ValveController.close()` on exit |
| `DUAL_RED_*`, `MODE1_*`, `MODE2_*` | Not used in this branch; dual-bed mode (separate branch) |

Notes on the states, as defined in the code:

- **No state energizes the CH4 2-way valve (#5).** CH4 is not used in this branch: keep
  every CH4 setpoint at 0. A CH4 setpoint above zero would not reach the reactor, yet the
  trigger metadata would record it as flowing, and the low-flow check does not cover CH4.
  The carburization branch adds a valve state that opens #5.
- `MODE1` and `DUAL_RED` are currently identical.

### Fail-safe behavior

- `open()` de-energizes all relays first.
- `close()` applies `CLOSE_VALVES_OTHER_THAN_N2`, so N2 keeps flowing to reactor 1. If a
  valve write failed during the run, it instead tries to de-energize all relays (N2
  included) and refuses further writes, because the actual valve states are unknown.
- **Not verified:** what the relays do if the Python process is killed or the PC crashes
  before `close()` runs. NI-DAQmx outputs may hold their last state. Test this on the
  hardware before relying on it.
- NI-DAQmx lets only one task reserve a line. A running LabVIEW valve VI or an open NI MAX
  test panel on these lines makes `open()` fail with a resource-reservation error.

---

## Pressure transmitter (NI-9203)

| Setting | Value |
|---|---|
| Channel | `cDAQ1Mod4/ai0`, NI-9203 current input, configured range 0–20 mA |
| Conversion | `psig = (I_A − 0.004) × 2142.8` (from the legacy LabVIEW VI) |
| Implied span | 0 psig at 4 mA to 34.3 psig at 20 mA |
| Recorded as | psia = psig + 14.7 (key `pressure_psi`) |
| Location | Reactor-1 feed line, after the valve panel and before the syringe pump 1 junction (see the [flow diagram](#flow-diagram)) |

**Limitations.**
- A broken current loop reads 0 mA, which converts to −8.6 psig (6.1 psia). The software
  does not flag this; it records it as a pressure. Only a failed DAQ read is recorded as
  `NA`.
- Pressures above 34.3 psig are outside the configured 0–20 mA range.
- The software does not act on pressure. Over-pressure protection must come from the
  hardware (relief valve).

---

## Syringe pumps (Legato 200)

| Setting | Value |
|---|---|
| Ports | `PUMP_PORTS`: pump 1 = `COM5` (reactor-1 line), pump 2 = `COM3` (reactor-2 line, dual-bed only); **not yet confirmed** |
| Serial | 115200 baud, 8 data bits, no parity, 2 stop bits; ASCII, carriage-return terminated |
| Default syringe inner diameter | 9.525 mm (`DEFAULT_SYRINGE_DIAMETER_MM`); set the real diameter with `set_syringe_diameter()` |

**Commands used.** `IRATE` (infusion rate), `TVOLUME` (target volume), `IRUN` (start),
`STOP`, `STATUS`, and `nvram off` before automation (KD Scientific recommendation).
`STATUS` returns rate (fL/s), elapsed time (ms), delivered volume (fL), and six flags:
running/direction, limit switch, stall (`S`), trigger, direction input, target reached
(`T`).

**Behavior.**
- `close()` only releases the port; **it does not stop a running pump**. Losing the PC
  does not stop a continuous infusion either.
- `stop()` sends `STOP` and checks that `STATUS` reports the motor idle.
- Targeted injections stop the pump on timeout, Ctrl+C, communication error, unexpected
  stop, or stall.
- No controller uses the pumps yet. `python legato_control.py --pump 1` (or `--port COMx`)
  connects and prints the status without starting the motor.

---

## Gas chromatograph (Agilent 8890, ChemStation)

| Item | Value |
|---|---|
| Acquisition sequence | `AutoSingleRun.S`, started by macro `RunAutoGCSequence` (`RunAutoSequence.mac`) |
| Acquisition method | `PlasticGas_Auto-B.M` |
| Standby method | `Standby_2023_07_24.M`, loaded by macro `RunStandby` (`RunStandby.mac`) |
| Data folder | `C:\Users\Public\Documents\ChemStation\2\Data\AutoGC` (one `*.D` folder per run, with `report.TXT`) |
| Signal used | External Standard Report, Signal 1, `TCD2 B, Back Signal` (`gc_data_processing.py`) |
| Species quantified | H2, ethane, propane, n-butane, methane |
| ChemStation communication | `hplc_talk.mac` / `HPLCTalk_Run` (pychemstation), command folder `...\ChemStation\CORE` |

N2 is not quantified, so volume fractions are not normalized. Peak identification and
integration come from the method's calibration table; check it whenever the column, the
method, or the gases change.

---

## Calibrations

| Calibration | Where in the code | Value | Date recorded in code | Update when |
|---|---|---|---|---|
| MFC full scale | `mfc_control.FULL_SCALE_SCCM` | 500 SCCM = 100 % | — | An MFC is replaced or re-ranged |
| n-butane MFC (commanded → measured flow) | `report_watcher.BUTANE_CAL_POINTS` | see below | 2026-04-20 | The n-butane MFC is recalibrated |
| TCD response factors | `report_watcher.TCD_RESPONSE_FACTORS` | see below | **not recorded** | The GC is recalibrated |
| Pressure transmitter | `pressure_control.ZERO_CURRENT_A`, `PSIG_PER_AMP` | 4 mA, 2142.8 psig/A | — (from the legacy VI) | The transmitter is replaced |
| Ergun bed constants | `Processed-Files\ergun_fit.json` (`alpha`, `beta`) | measured | `fitted_at` in the file | The bed is repacked or the catalyst changed |

### n-butane MFC calibration

Commanded vs. flow-meter-measured n-butane flow (SCCM), from
`Updated_MFC_Calibrations.xlsx`, 2026-04-20:

| Commanded | 10.0 | 20.0 | 30.0 | 40.0 | 50.0 |
|---|---|---|---|---|---|
| Measured | 12.20 | 22.73 | 31.27 | 43.97 | 54.00 |

Between points the ReportWatcher interpolates linearly; outside the range it scales by the
nearest end point's ratio. The calibration is used **only** for the
`c_balance_cal_corrected` family of results columns. The controllers command uncorrected
setpoints, and BO mole fractions and partial pressures are computed from commanded flows.

### TCD response factors

Volume fraction per unit area (`vol_frac = area × RF`):

| Species | RF |
|---|---|
| H2 | 1.39848e-4 |
| ethane | 2.16102e-6 |
| propane | 2.52962e-6 |
| n-butane | 2.90929e-6 |
| methane | 6.48786e-6 |

The code keeps more digits; the table is rounded to six significant figures.

### Molar flow basis

The ReportWatcher converts SCCM to mol/min with 22.4 L/mol (`MOLAR_FLOW_CONVERSION`, 0 °C,
1 atm), consistent with the SCCM standard used by the MFCs.

---

## Not yet documented

The code does not contain the following. Add them here when available:

- Where the GC samples the reactor exhaust, and the line from the exhaust to the GC.
- Physical labels of the valves, if they differ from the DAQ labels.
- Gas cylinders and regulators: purity, delivery pressure.
- MFC gas calibration: which gas each MFC is calibrated for, and any gas correction factor.
- Pressure transmitter model and rated range.
- Pressure relief valve set pressure; furnace over-temperature alarm settings.
- Thermocouple type and position relative to the beds.
- Reactor dimensions, catalyst mass, bed length, particle size, diluent.
- Date of the current TCD response factors.
- Syringe size and the confirmed pump COM ports.
