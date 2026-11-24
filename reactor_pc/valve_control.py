"""
valve_control.py
================

Direct Python control of the CHLOE flow-reactor solenoid valves via NI-DAQmx,
replacing the LabVIEW valve VIs and the LabVIEW VI Server (win32com) round-trip.

WHAT THIS REPLACES
------------------
CHLOE previously actuated valves by dispatching to a running LabVIEW application
and calling Run on one of five VIs in C:\\LabVIEW scripts\\ :

    OpenValves.vi                           -> open_valves()
    Close-Valves-other-than-N2.vi           -> close_all_valves_other_than_n2()
    Close-All-Valves-Other-Than-Hydrogen.vi -> close_valves_other_than_hydrogen()
    Nitrogen-close.vi                       -> n2_valve_close()
    Nitrogen-open-purge.vi                  -> n2_valve_open_purge()

None of these VIs took an input. Each contained a hardcoded 7-element boolean
constant array wired straight into a DAQ Assistant, so five VIs = five fixed
valve states. This module reproduces those five states (read directly off the
LabVIEW block diagrams) and writes them to the hardware without LabVIEW. It also
adds the reactor-2 valves and dual-reactor states (DUAL_RED_*, MODE1_*, MODE2_*)
that have no LabVIEW equivalent.

SCOPE
-----
This module covers the solenoid valves only. The furnace, MFCs, pressure
transmitter, and syringe pumps have their own drivers (furnace_control.py,
mfc_control.py, pressure_control.py, legato_control.py).

HARDWARE
--------
NI CompactDAQ with NI 9482 relay modules on two chassis:
    cDAQ1  Mod1, Mod2   reactor-1 valves (N2, H2, n-butane, CH4, hydrocarbon 3-way)
    cDAQ2  Mod7         reactor-2 valves (names ending in "-2": N2, H2)
The NI 9482 is an electromechanical relay module: each channel is a switch.

For the 2-WAY valves, powered = open, unpowered = shut.
For the 3-WAY valves, the boolean selects a FLOW PATH (reactor vs. vent), not
on/off. "Closing" a 3-way in the lab's vernacular means routing it to vent.

FAIL-SAFE AND SHUTDOWN BEHAVIOR
-------------------------------
The de-energized state of every relay is the intended safe state: 2-way valves
shut, 3-way valves to vent. The module uses it as follows:

    open()                  -> all relays de-energized (STARTUP_SAFE_STATE)
                               before any flow path is selected.
    close(), no fault       -> LEGACY_SHUTDOWN_STATE (= CLOSE_VALVES_OTHER_THAN_N2):
                               reactor-1 N2 2-way and 3-way energized, all other
                               valves de-energized, so N2 keeps flowing to reactor 1.
    close() after a fault   -> best-effort: all relays de-energized, N2 included.

A fault is a failed valve write, a failed open(), or any exception (including
Ctrl+C) that leaves a `with ValveController()` block. After a fault, apply()
refuses further writes and state() raises, because the actual valve states are
unverified.

A controller that calls open() and close() directly (as the CHLOE controllers
do) gets the N2 state on close() even when the run ended with an exception,
unless that exception came from a valve write.

NOT VERIFIED: what the relays do if the Python process is killed or the PC
crashes before close() runs. NI-DAQmx digital outputs may hold their last state
after the owning task is gone, so do not assume the valves fall to the
de-energized state until this has been tested on the hardware. Losing power to
a cDAQ chassis de-energizes its relays.

RESOURCE CONFLICT (read before first run)
-----------------------------------------
NI-DAQmx allows exactly one task to reserve a given digital line. Before running
this module, confirm that:
    - no LabVIEW valve VI is running or holding the DAQ task, and
    - no NI MAX test panel is open on the solenoid valve lines.
Both are already items on CHLOE's own trip-up list. If either holds the lines,
task.start() raises a DAQmx resource-reservation error. That is correct
behavior, not a defect: it is what prevents two owners fighting over a valve.

DEPENDENCIES
------------
    pip install nidaqmx

Requires the NI-DAQmx driver (or NI-DAQmx Runtime), already present on the lab
PC -- LabVIEW cannot reach this hardware without it.

SOURCES
-------
    NI, "Using a NI DAQ Device with Python and NI DAQmx in Windows",
        knowledge base article kA00Z0000019Pf1SAE
    nidaqmx-python documentation: https://nidaqmx-python.readthedocs.io/
    nidaqmx-python source (MIT license): https://github.com/ni/nidaqmx-python
"""

import nidaqmx
from nidaqmx.constants import LineGrouping


# -----------------------------------------------------------------------------
# Channel map
# -----------------------------------------------------------------------------
# Valve name -> physical DAQ channel. The single place the wiring is described:
# if the chassis is renamed or a module re-slotted, only this block changes.
#
# ORDER IS SIGNIFICANT. It is the index of each boolean in every state below
# (0-10). Entries 0-6 match the reactor-1 DAQ Assistant channel order of the
# legacy VIs (Order column, 0-6); entries 7-10 are the reactor-2 valves on
# cDAQ2. Each chassis gets its own task, with channels added in this order.

CHASSIS1 = "cDAQ1"
CHASSIS2 = "cDAQ2"   

VALVES = {
    # name              physical channel                DAQ label / order
    "N2_2way":          f"{CHASSIS1}Mod1/port0/line0",   # Mod1N2, order 0
    "N2_3way":          f"{CHASSIS1}Mod1/port0/line1",   # Mod1N3, order 1
    "H2_2way":          f"{CHASSIS1}Mod1/port0/line2",   # Mod1H2, order 2
    "H2_3way":          f"{CHASSIS1}Mod1/port0/line3",   # Mod1H3, order 3
    "butane_2way":      f"{CHASSIS1}Mod2/port0/line0",   # Mod2B2, order 4
    "methane_2way":     f"{CHASSIS1}Mod2/port0/line1",   # Mod2M2, order 5
    "hydrocarbon_3way": f"{CHASSIS1}Mod2/port0/line2",   # Mod2G3, order 6
    "N2_2way-2":        f"{CHASSIS2}Mod7/port0/line0",   # Mod7N2, order 7
    "N2_3way-2":        f"{CHASSIS2}Mod7/port0/line1",   # Mod7N3, order 8
    "H2_2way-2":        f"{CHASSIS2}Mod7/port0/line2",   # Mod7H2, order 9
    "H2_3way-2":        f"{CHASSIS2}Mod7/port0/line3",   # Mod7H3, order 10
}

VALVE_ORDER = list(VALVES)

# Readability aliases for the boolean written to a relay. For a 2-way valve,
# OPEN = powered open; for a 3-way, OPEN = the energized (reactor) path.
OPEN = True
CLOSED = False


def _state(bools):
    """Build a valve-state dict from a list of booleans in VALVE_ORDER (one per valve)"""
    if len(bools) != len(VALVE_ORDER):
        raise ValueError(
            f"Expected {len(VALVE_ORDER)} booleans, got {len(bools)}"
        )
    return {name: bool(value) for name, value in zip(VALVE_ORDER, bools)}


# -----------------------------------------------------------------------------
# Valve states
# -----------------------------------------------------------------------------
# Each list has one boolean per valve, in VALVE_ORDER (index 0 = N2_2way ...
# index 10 = H2_3way-2). The first five states were read directly off the legacy
# LabVIEW block diagrams (7-element arrays, indices 0-6; confirmed against the
# live screen). Those VIs predate reactor 2, so indices 7-10 are False in all
# five. The DUAL_RED and MODE states are new and have no LabVIEW equivalent.
#
#                          N2_2  N2_3  H2_2  H2_3  But   Meth  HC_3 N2_2-2 N2_3-2 H2_2-2 H2_3-2 
#                          (0)   (1)   (2)   (3)   (4)   (5)   (6)   (7)    (8)    (9)    (10)
OPEN_VALVES = _state(     [True, True, True, True, True, False, True, False, False, False, False])  # OpenValves.vi

CLOSE_VALVES_OTHER_THAN_N2 = _state(
                          [True, True, False, False, False, False, False, False, False, False, False])  # Close-Valves-other-than-N2.vi

CLOSE_VALVES_OTHER_THAN_HYDROGEN = _state(
                          [True, False, True, True, True, False, False, False, False, False, False])  # Close-All-Valves-Other-Than-Hydrogen.vi

NITROGEN_CLOSE = _state(  [True, False, True, True, True, False, True, False, False, False, False])  # Nitrogen-close.vi

NITROGEN_OPEN_PURGE = _state(
                          [True, True, True, False, True, False, False, False, False, False, False])  # Nitrogen-open-purge.vi

DUAL_RED_PRE = _state(    [False, False, True, False, False, False, False, False, False, True, False])

DUAL_RED = _state(        [False, False, True, True, False, False, False, False, False, True, True])

MODE1_PRE = _state(       [False, False, True, False, False, False, False, True, True, True, False])

MODE1 = _state(           [False, False, True, True, False, False, False, False, False, True, True])

MODE2_PRE = _state(       [False, False, True, True, False, False, False, True, False, True, True])

MODE2 = _state(           [False, False, True, True, False, False, False, True, True, False, False])

# All relays off. Not read from a VI -- the hardware's own power-off state,
# safe by construction (2-ways shut, 3-ways to vent).
ALL_DE_ENERGIZED = _state([False] * len(VALVE_ORDER))

# Startup state: all relays off until CHLOE deliberately selects a flow path.
STARTUP_SAFE_STATE = ALL_DE_ENERGIZED

# Controlled CHLOE shutdown state: N2 path remains open while all
# reactive-gas paths are closed/vented.
LEGACY_SHUTDOWN_STATE = CLOSE_VALVES_OTHER_THAN_N2


def _validate_state(state, label):
    """Reject any state that is mis-keyed relative to the channel map."""
    missing = set(VALVE_ORDER) - set(state)
    extra = set(state) - set(VALVE_ORDER)
    if missing or extra:
        raise KeyError(
            f"Valve state {label!r} has the wrong keys "
            f"(missing={sorted(missing)}, unexpected={sorted(extra)})"
        )
    return {name: bool(state[name]) for name in VALVE_ORDER}


class ValveController:
    """
    Owns one NI-DAQmx digital-output task per cDAQ chassis (cDAQ1: reactor-1
    valves, cDAQ2: reactor-2 valves), 11 valves in total. Both chassis are
    required; open() fails if either is missing.

    Every state change writes a complete named valve state to both tasks
    ("1 Sample (On Demand)", software timed), the same operation the LabVIEW
    DAQ Assistant performed. The two chassis are written one after the other,
    so a state change is not atomic across chassis: if the second write fails,
    the controller faults and attempts all-off.

    Usage:
        with ValveController() as valves:
            valves.n2_valve_open_purge()
            ...
        # on exit: N2 shutdown state, or all relays off after an exception

    or, as the CHLOE controllers do, call open() and close() explicitly.
    See FAIL-SAFE AND SHUTDOWN BEHAVIOR in the module docstring.
    """


    def __init__(self, valves=VALVES, logger=print):
        self.valves = dict(valves)
        self.names = list(self.valves)
        self.log = logger

        self._names_by_chassis = {
            chassis: [
                name for name in self.names
                if self.valves[name].startswith(f"{chassis}Mod")
            ]
            for chassis in (CHASSIS1, CHASSIS2)
        }

        grouped_names = [
            name
            for names in self._names_by_chassis.values()
            for name in names
        ]

        if (
            set(grouped_names) != set(self.names)
            or any(not names for names in self._names_by_chassis.values())
        ):
            raise ValueError(
                "Each valve must belong to cDAQ1 or cDAQ2, "
                "and both chassis must have channels"
            )

        self._tasks = {}
        self._faulted = False
        self._state = dict(ALL_DE_ENERGIZED)


        # -- lifecycle ------------------------------------------------------------


    def open(self):
        """Create a DO task for each chassis."""
        if self._tasks:
            raise RuntimeError("ValveController is already open")

        self._faulted = False

        try:
            for chassis in (CHASSIS1, CHASSIS2):
                task = nidaqmx.Task()
                self._tasks[chassis] = task

                for name in self._names_by_chassis[chassis]:
                    task.do_channels.add_do_chan(
                        self.valves[name],
                        line_grouping=LineGrouping.CHAN_PER_LINE,
                    )

                task.start()

            self.apply(
                STARTUP_SAFE_STATE,
                "SAFE STATE (startup)"
            )
            return self

        except BaseException:
            self._faulted = True
            self._best_effort_all_off()
            self._release_tasks()
            raise


    def _best_effort_all_off(self):
        """Attempt to de-energize both chassis."""
        for chassis in (CHASSIS1, CHASSIS2):
            task = self._tasks.get(chassis)
            if task is None:
                continue

            try:
                task.write(
                    [False] * len(self._names_by_chassis[chassis]),
                    auto_start=True
                )
            except Exception as exc:
                self.log(
                    f"[VALVES] WARNING: unable to command "
                    f"{chassis} off: {exc}"
                )


    def _release_tasks(self):
        """Release both tasks independently."""
        for chassis, task in list(self._tasks.items()):
            try:
                task.stop()
            except Exception as exc:
                self.log(
                    f"[VALVES] WARNING: stop failed "
                    f"for {chassis}: {exc}"
                )

            try:
                task.close()
            except Exception as exc:
                self.log(
                    f"[VALVES] WARNING: close failed "
                    f"for {chassis}: {exc}"
                )

        self._tasks.clear()


    def close(self):
        """Normal shutdown: N2; fault shutdown: all off."""
        if not self._tasks:
            return

        try:
            if self._faulted:
                self._best_effort_all_off()
            else:
                self.apply(
                    LEGACY_SHUTDOWN_STATE,
                    "N2 SHUTDOWN STATE"
                )
        finally:
            self._release_tasks()
   

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        if exc_type is not None:
            self._faulted = True
        self.close()
        return None

        # -- core write -----------------------------------------------------------

    
    def apply(self, state, label=""):
        """Write the 11-valve state across two chassis."""

        if self._faulted:
            raise RuntimeError(
                "ValveController faulted; reinitialize before use"
            )

        if set(self._tasks) != {CHASSIS1, CHASSIS2}:
            raise RuntimeError(
                "ValveController not open; "
                "use 'with ValveController()'"
            )

        checked = _validate_state(
            state, label or "<state>"
        )

        try:
            for chassis in (CHASSIS1, CHASSIS2):
                values = [
                    checked[name]
                    for name in self._names_by_chassis[chassis]
                ]

                self._tasks[chassis].write(
                    values,
                    auto_start=False
                )

        except Exception as exc:
            self._faulted = True
            self._best_effort_all_off()

            raise RuntimeError(
                "Valve-state write failed; an all-off command "
                "was attempted, but actual valve states "
                "are unverified"
            ) from exc

        self._state = checked

        if label:
            self.log(f"[VALVES] {label}")

    
    def state(self):
        """Return the last fully issued valve command."""
        if self._faulted:
            raise RuntimeError(
                "Output state is unverified after a DAQmx fault"
            )
        return dict(self._state)


    def set_valve(self, name, is_open):
        """Change one valve for diagnostic purposes."""
        current = self.state()

        if name not in current:
            raise KeyError(
                f"Unknown valve {name!r}; "
                f"known: {list(current)}"
            )

        current[name] = bool(is_open)

        self.apply(
            current,
            f"{name} -> {'OPEN' if is_open else 'CLOSED'}"
        )

    def open_valves(self):
            """Equivalent of OpenValves.vi"""
            self.apply(OPEN_VALVES, "ALL VALVES OPENED")

    def close_all_valves_other_than_n2(self):
            """Equivalent of Close-Valves-other-than-N2.vi"""
            self.apply(CLOSE_VALVES_OTHER_THAN_N2, "[H2,Butane,Methane Valves] CLOSED")

    def close_valves_other_than_hydrogen(self):
            """Equivalent of Close-All-Valves-Other-Than-Hydrogen.vi"""
            self.apply(CLOSE_VALVES_OTHER_THAN_HYDROGEN,
                    "ALL VALVES OTHER THAN HYDROGEN CLOSED")

    def n2_valve_close(self):
            """Equivalent of Nitrogen-close.vi. Routes the N2 3-way to vent; the N2 2-way stays open."""
            self.apply(NITROGEN_CLOSE, "[N2 VALVE] CLOSED")

    def n2_valve_open_purge(self):
            """Equivalent of Nitrogen-open-purge.vi"""
            self.apply(NITROGEN_OPEN_PURGE, "[N2 VALVE] OPENED")

    def dual_red_pre(self):
            """Open only H2 2-ways for both DAQs"""
            self.apply(DUAL_RED_PRE, "[H2 2-way Valves Opened - Preparing for Reduction]")

    def dual_red(self):
            """Open all H2 valves for both DAQs"""
            self.apply(DUAL_RED, "[H2 2-way Valves Opened for Reduction]")

    def mode1_pre(self):
            """Preparing for Mode 1 Valve States"""
            self.apply(MODE1_PRE, "[Valves Prepared for Mode 1]")

    def mode1(self):
            """Setting Mode 1 Valve States"""
            self.apply(MODE1, "[Valves Set for Mode 1]")

    def mode2_pre(self):
            """Preparing for Mode 2 Valve States"""
            self.apply(MODE2_PRE, "[Valves Prepared for Mode 2]")

    def mode2(self):
            """Setting Mode 2 Valve States"""
            self.apply(MODE2, "[Valves Set for Mode 2]")

    def all_de_energized(self):
            """Drive every relay off. The hardware's own safe state."""
            self.apply(ALL_DE_ENERGIZED, "ALL RELAYS DE-ENERGIZED")

# -----------------------------------------------------------------------------
# Offline check -- runs with no hardware attached. Prints the channel map and
# every named state as a table, so the encoded arrays can be eyeballed against
# the LabVIEW block diagrams without touching a relay.
#
#     python valve_control.py
# -----------------------------------------------------------------------------
if __name__ == "__main__":
    
    print("Channel map:")
    for order, valve_name in enumerate(VALVE_ORDER):
        print(f"  [{order}] {valve_name:<18} {VALVES[valve_name]}")

    named_states = {
        "OpenValves": OPEN_VALVES,
        "Close-oth-N2": CLOSE_VALVES_OTHER_THAN_N2,
        "Close-oth-H2": CLOSE_VALVES_OTHER_THAN_HYDROGEN,
        "N2-close": NITROGEN_CLOSE,
        "N2-open-purge": NITROGEN_OPEN_PURGE,
        "all-de-energized": ALL_DE_ENERGIZED,
        "Dual-red-pre": DUAL_RED_PRE,
        "Dual-red": DUAL_RED,
        "Mode1-pre": MODE1_PRE,
        "Mode1": MODE1,
        "Mode2-pre": MODE2_PRE,
        "Mode2": MODE2
    }

    print("\nEncoded valve states (T = open/energized, . = closed/de-energized):\n")
    print(f"{'valve':<18} " + " ".join(f"{k:>16}" for k in named_states))
    for name in VALVE_ORDER:
        cells = " ".join(
            f"{('T' if s[name] else '.'):>16}" for s in named_states.values()
        )
        print(f"{name:<18} {cells}")
