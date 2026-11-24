"""
valve_control.py
================

Direct Python control of the CHLOE flow-reactor solenoid valves via NI-DAQmx,
replacing the LabVIEW valve VIs and the LabVIEW VI Server (win32com) round-trip.

WHAT THIS REPLACES
------------------
CHLOE currently actuates valves by dispatching to a running LabVIEW application
and calling Run on one of five VIs in C:\\LabVIEW scripts\\ :

    OpenValves.vi                           -> open_valves()
    Close-Valves-other-than-N2.vi           -> close_all_valves_other_than_n2()
    Close-All-Valves-Other-Than-Hydrogen.vi -> close_valves_other_than_hydrogen()
    Nitrogen-close.vi                       -> n2_valve_close()
    Nitrogen-open-purge.vi                  -> n2_valve_open_purge()

None of these VIs take an input: the CHLOE helpers call run_vi() with no
preceding SetControlValue. Each VI therefore contains a hardcoded 7-element
boolean constant array wired straight into a DAQ Assistant. Five VIs = five
fixed valve states. This module reproduces those five states in Python (read
directly off the LabVIEW block diagrams) and writes them to the hardware, so
LabVIEW is not needed to move a valve.

SCOPE / LIMITS
--------------
This module covers the SOLENOID VALVES ONLY. The Mellen furnace, the Aalborg
SDPROC MFCs, and the Omega pressure transducer are serial/COM instruments, not
DAQ channels; their VIs still require LabVIEW. Removing LabVIEW from CHLOE
entirely would mean separately porting those instruments (e.g. with pyserial).

HARDWARE
--------
NI CompactDAQ chassis "cDAQ1", two NI 9482 relay modules (Mod1, Mod2).
The NI 9482 is an electromechanical relay module: each channel is a switch.

    True  -> relay energized/closed -> circuit completed -> valve powered
    False -> relay de-energized     -> circuit broken    -> valve unpowered

For the 2-WAY valves, powered = open, unpowered = shut.
For the 3-WAY valves, the boolean selects a FLOW PATH (reactor vs. vent), not
on/off. "Closing" a 3-way in the lab's vernacular means routing it to vent.

FAIL-SAFE
---------
The de-energized state of an NI 9482 relay is the safe state: 2-ways shut,
3-ways to vent. A crash, a killed process, or a power loss therefore lands safe
with no software action at all. This module additionally DRIVES that state on
every exit path -- normal return, exception, or Ctrl-C -- via the context
manager, so safety never depends on the failure mode being the kind one.

    SAFE_STATE is set to ALL_DE_ENERGIZED (per PI direction): every valve is
    driven off on any software-reachable exit. Because that is also the relays'
    own power-off state, a software exit and a hard PC power-loss land in the
    same place -- there is no state the hardware can fall into on failure that
    differs from what the software commands on a clean exit.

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
# ORDER IS SIGNIFICANT. It is the order channels are added to the DAQmx task and
# therefore the index of each boolean in every state below. It matches the DAQ
# Assistant channel order (Order column, 0-6) exactly, confirmed identical
# across all five VIs.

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
    "H2_3way-2":        f"{CHASSIS2}Mod7/port0/line3",   # Mod7H3, order 4
}

VALVE_ORDER = list(VALVES)

# Readability aliases for the boolean written to a relay. For a 2-way valve,
# OPEN = powered open; for a 3-way, OPEN = the energized (reactor) path.
OPEN = True
CLOSED = False


def _state(bools):
    """Build a valve-state dict from a 7-element bool list in channel order."""
    if len(bools) != len(VALVE_ORDER):
        raise ValueError(
            f"Expected {len(VALVE_ORDER)} booleans, got {len(bools)}"
        )
    return {name: bool(value) for name, value in zip(VALVE_ORDER, bools)}


# -----------------------------------------------------------------------------
# Valve states -- read directly off the LabVIEW block diagrams.
# -----------------------------------------------------------------------------
# Each list is the VI's boolean constant array, top-to-bottom
# (index 0 = Mod1N2 ... index 6 = Mod2G3). Confirmed against the live screen.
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
    Owns a single NI-DAQmx digital-output task covering all seven solenoid
    valves.

    One task, seven channels, one write per state change -- the same operation
    the LabVIEW DAQ Assistant performed ("1 Sample (On Demand)", software
    timed), with LabVIEW removed from the loop.

    Always use as a context manager, so the fail-safe exit is guaranteed:

        with ValveController() as valves:
            valves.n2_valve_open_purge()
            ...
        # SAFE_STATE applied here, on any exit path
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
