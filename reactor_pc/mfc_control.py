"""
mfc_control.py
======

Single-file Python interface to the Aalborg SDPROC command module over RS-232,
replacing CHLOE's LabVIEW MFC read AND write paths (MFC-single.vi and
MFC-single-with-read-loop.vi, via VI Server). Talks straight to the serial port
with pyserial -- no LabVIEW, no NI-VISA, no NI runtime, no Aalborg driver.

One class, MFCController, does everything:
  - read()          -- read current flows for all channels (%F.S.)
  - set_setpoints() -- command all four setpoints (%F.S.), with read-back
  - purge()         -- explicit N2-only purge
  - monitor()       -- live refreshing read loop

WHAT THIS REPLACES
------------------
CHLOE talked to the SDPROC through two LabVIEW VIs:
    read_mfc_actual_flows(vi_mfc_read)          -> {"H2","N2","but","CH4"} %F.S.
    set_mfc_setpoints(vi_mfc, H2, N2, but, CH4) -> writes SP commands

This module does both directly. The per-channel write command (from CHLOE,
authoritative) is:
    "SP <channel> <setpoint>\\r"     e.g. "SP 1 40.000\\r"
The read command is:
    "SD\\r"  -> one line, all channels, e.g. "#1= 0.5%I #2= 20.0%I ..."

CHANNEL MAP (confirmed on the bench)
------------------------------------
    Channel 1 -> H2   (hydrogen)
    Channel 2 -> N2   (nitrogen)
    Channel 3 -> but  (n-butane)
    Channel 4 -> CH4  (methane)

UNITS  (CHLOE convention -- read before touching setpoints)
-----------------------------------------------------------
Setpoints and readings are PERCENT OF 500 SCCM full scale, NOT SCCM:
    100.0 %F.S. = 500 SCCM      40.0 %F.S. = 200 SCCM      2.0 %F.S. = 10 SCCM
So a setpoint of 40 means 200 SCCM. The module logs SCCM next to every %F.S.
value so the scale is always visible.

SD REPLY FORMAT
---------------
The manual documents "#N: value%", but real SDPROC firmware on the bench sends
"#N= value%" (equals, not colon). The parser accepts ':' OR '=' OR no separator,
tolerates whitespace, the optional reference letter (I internal / E external),
and a trailing '*' (channel ADC uncalibrated).

SAFETY DESIGN (conservative, modeled on CHLOE)
----------------------------------------------
1. CEILING. Any setpoint above MAX_SETPOINT is REJECTED (raises), not clamped.
   MAX_SETPOINT is 100.0 %F.S. -- the instrument full scale -- as a sanity
   backstop only. Real operating caps are experiment-dependent (per the PI) and
   belong in the experiment/optimizer layer that calls this module.
2. ALL FOUR AT ONCE. Setpoints are always written as a full (H2, N2, but, CH4)
   tuple, matching CHLOE. The SDPROC has no setpoint read-back, so a full tuple
   keeps the commanded state fully specified.
3. CLOSING DOES NOT CHANGE FLOW. Closing the connection / leaving the context
   manager releases the serial port ONLY; setpoints are left exactly as last
   commanded, so the reactor keeps holding (matches CHLOE pause/resume).
   Stopping flow is always explicit: call purge() or set_setpoints().
4. SETPOINTS ONLY. Sends only SP and SD. No valve-mode (VM) commands -- the
   solenoid valves are the separate DAQ system (valve_control.py).
5. READ-BACK VERIFICATION (on by default for writes). After a write, reads
   actual flows via SD and logs commanded-vs-actual -- the programmatic version
   of watching the Aalborg screen.
6. OPTIONAL read_only FLAG. Construct MFCController(read_only=True) for an
   instance that refuses to write (for dashboards/loggers that must not command
   gas). Default is False (read + write).

SERIAL PARAMETERS (SDPROC manual TD9704M section h.1)
-----------------------------------------------------
    9600 baud, 8 data bits, 2 stop bits, no parity. ASCII, space-delimited,
    carriage-return terminated.

USAGE
-----
    from mfc_control import MFCController

    # read
    with MFCController(read_only=True) as mfc:
        print(mfc.read())

    # write a composition, then hold
    with MFCController() as mfc:
        mfc.set_setpoints(H2=10.0, N2=20.0, but=5.0, CH4=0.0)
    # port closed here; flows KEEP HOLDING until explicitly changed/purged

Or run it directly for an interactive menu:  python mfc_control.py

DEPENDENCIES
------------
    pip install pyserial      (install "pyserial", import "serial")
No vendor driver required. A USB-serial adapter's driver (FTDI/Prolific), if
one is in the path, is already present since COM7 exists and LabVIEW used it.

SOURCES
-------
    Aalborg SDPROC Operating Manual TD9704M Rev G, section (h) RS-232 commands.
    CHLOE set_mfc_setpoints / read_mfc_actual_flows (authoritative syntax+units).
    pyserial documentation: https://pyserial.readthedocs.io/
"""

import re
import time
import serial


# -----------------------------------------------------------------------------
# Shared configuration
# -----------------------------------------------------------------------------
PORT = "COM7"          # confirm in Device Manager -> Ports (COM & LPT)
BAUD = 9600
BYTESIZE = serial.EIGHTBITS
STOPBITS = serial.STOPBITS_TWO      # SDPROC uses TWO stop bits
PARITY = serial.PARITY_NONE
TIMEOUT_S = 1.0

FULL_SCALE_SCCM = 500.0             # 100 %F.S. = 500 SCCM (CHLOE convention)

# Instrument full-scale backstop. NOT an experiment safety cap (see docstring).
MAX_SETPOINT = 100.0

# Purge state (CHLOE N2-only purge). PURGE_N2 = 40.0 %F.S. = 200 SCCM.
PURGE_N2 = 40.0

# SDPROC channel number -> CHLOE gas key. Order defines the write/read order.
CHANNEL_GAS = {1: "H2", 2: "N2", 3: "but", 4: "CH4"}
GAS_CHANNEL = {gas: ch for ch, gas in CHANNEL_GAS.items()}
GAS_ORDER = [CHANNEL_GAS[ch] for ch in sorted(CHANNEL_GAS)]

# One channel field of an SD reply, e.g. "#1= 0.5%I" or "#3: 0.0%".
_FIELD = re.compile(r"#(\d)\s*[:=]?\s*([0-9]*\.?[0-9]+)\s*%")

READ_COMMAND = b"SD\r"

PURGE_SETPOINTS = {"H2": 0.0, "N2": PURGE_N2, "but": 0.0, "CH4": 0.0}


def sccm(percent):
    """Convert a %F.S. value to SCCM, for human-readable logging."""
    return percent / 100.0 * FULL_SCALE_SCCM


class MFCReadError(RuntimeError):
    """Raised when an SD reply cannot be parsed into all four channels."""


class MFCSetpointError(ValueError):
    """Raised when a requested setpoint is invalid or exceeds MAX_SETPOINT."""


class MFCWriteForbidden(RuntimeError):
    """Raised when a write is attempted on a read_only=True controller."""


def _validate_setpoints(setpoints):
    """Validate a {gas: percent} dict; return a clean float dict or raise."""
    missing = set(GAS_ORDER) - set(setpoints)
    extra = set(setpoints) - set(GAS_ORDER)
    if missing or extra:
        raise MFCSetpointError(
            f"Setpoints must specify exactly {GAS_ORDER} "
            f"(missing={sorted(missing)}, unexpected={sorted(extra)})"
        )
    for gas in GAS_ORDER:
        value = setpoints[gas]
        if not isinstance(value, (int, float)):
            raise MFCSetpointError(f"{gas} setpoint must be a number, got {value!r}")
        value = float(value)
        if value < 0.0:
            raise MFCSetpointError(f"{gas} setpoint {value} is negative")
        if value > MAX_SETPOINT:
            raise MFCSetpointError(
                f"{gas} setpoint {value:.3f} %F.S. ({sccm(value):.0f} SCCM) "
                f"exceeds MAX_SETPOINT {MAX_SETPOINT:.1f} %F.S. "
                f"({sccm(MAX_SETPOINT):.0f} SCCM). Rejected -- not clamped."
            )
    return {gas: float(setpoints[gas]) for gas in GAS_ORDER}


class MFCController:
    """
    Read + write serial connection to the Aalborg SDPROC.

    Use as a context manager so the port is always released:

        with MFCController() as mfc:
            flows = mfc.read()
            mfc.set_setpoints(H2=10, N2=20, but=5, CH4=0)
        # port closed; setpoints LEFT AS-IS (reactor keeps holding)

    Construct with read_only=True for an instance that cannot write.
    """

    def __init__(self, port=PORT, logger=print, verify=True, read_only=False):
        self.port = port
        self.log = logger
        self.verify = verify
        self.read_only = read_only
        self._ser = None
        self._last = None      # last commanded setpoints (SDPROC has no readback)

    # -- lifecycle ------------------------------------------------------------

    def open(self):
        self._ser = serial.Serial(
            port=self.port, baudrate=BAUD, bytesize=BYTESIZE,
            stopbits=STOPBITS, parity=PARITY, timeout=TIMEOUT_S,
        )
        return self

    def close(self):
        """Release the serial port. Does NOT change setpoints (matches CHLOE)."""
        if self._ser is None:
            return
        self._ser.close()
        self._ser = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()      # port only; flow is left holding
        return None

    def _require_open(self):
        if self._ser is None:
            raise RuntimeError(
                "MFCController is not open. Use it as a context manager: "
                "`with MFCController() as mfc:`"
            )

    # -- read -----------------------------------------------------------------

    def read(self):
        """Read current flows for all channels. Returns {"H2","N2","but","CH4"}
        in %F.S. Raises MFCReadError on a malformed/incomplete reply (never
        returns partial data or silent zeros)."""
        self._require_open()
        self._ser.reset_input_buffer()          # flush stale bytes
        self._ser.write(READ_COMMAND)
        raw = self._ser.readline().decode(errors="replace").strip()
        self.log(f"[MFC READ] raw SD reply = {raw!r}")

        by_channel = {int(c): float(v) for c, v in _FIELD.findall(raw)}
        missing = [ch for ch in CHANNEL_GAS if ch not in by_channel]
        if missing:
            raise MFCReadError(f"SD reply missing channels {missing}: {raw!r}")

        flows = {gas: by_channel[ch] for ch, gas in CHANNEL_GAS.items()}
        self.log("[MFC READ] " + "  ".join(
            f"{g}={flows[g]:.1f}%" for g in GAS_ORDER
        ))
        return flows

    # -- write ----------------------------------------------------------------

    def set_setpoints(self, H2, N2, but, CH4, settle_s=2.0):
        """Command all four setpoints in %F.S. (100 = 500 SCCM).

        Rejects any channel over MAX_SETPOINT (raises, writes nothing). If
        verify=True, reads actual flows back after settle_s and logs
        commanded-vs-actual (advisory; does not raise on mismatch since MFCs
        need time to slew)."""
        if self.read_only:
            raise MFCWriteForbidden(
                "This MFCController was constructed read_only=True; "
                "set_setpoints() is not allowed."
            )
        self._require_open()
        clean = _validate_setpoints({"H2": H2, "N2": N2, "but": but, "CH4": CH4})
        for gas in GAS_ORDER:
            cmd = f"SP {GAS_CHANNEL[gas]} {clean[gas]:.3f}\r"
            self._ser.write(cmd.encode())
        self._last = clean
        self.log("[MFC WRITE]  " + "  ".join(
            f"{g}={clean[g]:.2f}%({sccm(clean[g]):.0f}sccm)" for g in GAS_ORDER
        ))
        if self.verify:
            self._verify(clean, settle_s)
        return clean

    def purge(self):
        """Explicitly drive the N2-only purge state (H2/but/CH4=0, N2=PURGE_N2)."""
        return self.set_setpoints(**PURGE_SETPOINTS, settle_s=0.0)

    def last_commanded(self):
        """Return the last commanded setpoints (SDPROC has no setpoint readback)."""
        return dict(self._last) if self._last else None

    def _verify(self, commanded, settle_s):
        """Read actual flows and log commanded-vs-actual. Advisory only."""
        time.sleep(max(0.0, settle_s))
        try:
            actual = self.read()
        except MFCReadError as e:
            self.log(f"[MFC VERIFY] read-back failed (advisory): {e}")
            return
        self.log("[MFC VERIFY] " + "   ".join(
            f"{g}: cmd {commanded[g]:.1f}% / act {actual[g]:.1f}%" for g in GAS_ORDER
        ))

    # -- live monitor ---------------------------------------------------------

    def monitor(self, interval_s=1.0):
        """Poll read() every interval_s and reprint on one refreshing line.
        Ctrl-C to stop."""
        try:
            while True:
                try:
                    flows = self.read_quiet()
                    line = "  ".join(f"{g}={flows[g]:6.1f}%" for g in GAS_ORDER)
                except MFCReadError as e:
                    line = f"read error: {e}"
                print("  " + line + "        ", end="\r", flush=True)
                time.sleep(interval_s)
        except KeyboardInterrupt:
            print("\nStopped.")

    def read_quiet(self):
        """Like read() but without per-read logging (for the monitor loop)."""
        saved, self.log = self.log, (lambda m: None)
        try:
            return self.read()
        finally:
            self.log = saved


# Module-level drop-ins matching CHLOE's function names ------------------------
def read_mfc_actual_flows(port=PORT, logger=print):
    """One-shot read. Drop-in for CHLOE's read_mfc_actual_flows (takes a port
    instead of a LabVIEW VI ref); returns the same dict."""
    with MFCController(port=port, logger=logger, read_only=True) as mfc:
        return mfc.read()


def set_mfc_setpoints(H2, N2, but, CH4, port=PORT, logger=print, verify=False):
    """One-shot write. Drop-in for CHLOE's set_mfc_setpoints. close() releases
    the port but does NOT change setpoints, so commanded flows persist after
    this returns (matching CHLOE, where the reactor holds)."""
    with MFCController(port=port, logger=logger, verify=verify) as mfc:
        return mfc.set_setpoints(H2=H2, N2=N2, but=but, CH4=CH4)


# -----------------------------------------------------------------------------
# Interactive launcher:  python mfc_control.py
# -----------------------------------------------------------------------------
def _offline_check():
    print(f"Port: {PORT}  ({BAUD} baud, 8 data, 2 stop, no parity)")
    print(f"MAX_SETPOINT = {MAX_SETPOINT:.1f} %F.S. ({sccm(MAX_SETPOINT):.0f} SCCM)  [instrument backstop]")
    print(f"Purge state: N2={PURGE_N2:.1f}% ({sccm(PURGE_N2):.0f} SCCM), others 0\n")
    print("Channel map:")
    for ch in sorted(CHANNEL_GAS):
        print(f"  #{ch}  SP {ch} -> {CHANNEL_GAS[ch]}")

    print("\nSD parser self-check:")
    samples = {
        "real bench (equals)":   "#1= 0.5%I #2= 0.5%I #3= 0.2%I #4= 1.1%I",
        "manual (colon)":        "#1: 40.0%I #2: 20.0%I #3: 0.0%I #4: 0.0%I",
        "uncalibrated star":     "#1: 40.0%I #2: 20.0%I* #3: 0.0%I #4: 0.0%I",
        "tight spacing":         "#1:40.0% #2:20.0% #3:0.0% #4:0.0%",
    }
    for label, raw in samples.items():
        by = {int(c): float(v) for c, v in _FIELD.findall(raw)}
        ok = all(ch in by for ch in CHANNEL_GAS)
        parsed = {CHANNEL_GAS[c]: by[c] for c in sorted(CHANNEL_GAS)} if ok else by
        print(f"  {'OK  ' if ok else 'FAIL'} {label:<20} -> {parsed}")

    print("\nSetpoint validation self-check:")
    for sp in ({"H2":10,"N2":20,"but":5,"CH4":0}, {"H2":150,"N2":0,"but":0,"CH4":0}):
        try:
            _validate_setpoints(sp); print(f"  OK       {sp}")
        except MFCSetpointError as e:
            print(f"  REJECTED {sp} -> {e}")


def _single_read():
    try:
        flows = read_mfc_actual_flows(logger=lambda m: None)
    except (MFCReadError, OSError) as e:
        print(f"Read failed: {e}"); return
    print("  " + "  ".join(f"{g}={flows[g]:6.1f}%" for g in GAS_ORDER))


def _live_monitor():
    print(f"Live monitor ({PORT}) -- Ctrl-C to stop.\n")
    try:
        with MFCController(logger=lambda m: None, read_only=True) as mfc:
            mfc.monitor(interval_s=1.0)
    except OSError as e:
        print(f"\nSerial error: {e}")


def _write_once():
    print("Enter setpoints in %F.S. (100 = 500 SCCM). Blank = 0.")
    vals = {}
    for gas in GAS_ORDER:
        raw = input(f"  {gas} (max {MAX_SETPOINT:.0f}): ").strip()
        vals[gas] = float(raw) if raw else 0.0
    try:
        clean = _validate_setpoints(vals)
    except MFCSetpointError as e:
        print(f"Rejected: {e}"); return

    human = "  ".join(f"{g}={clean[g]:.2f}% ({sccm(clean[g]):.0f} SCCM)" for g in GAS_ORDER)
    print(f"\nAbout to command:  {human}")
    print("NOTE: these setpoints REMAIN after this tool exits -- nothing auto-stops.")
    if input("Type 'yes' to write: ").strip().lower() != "yes":
        print("Aborted; nothing written."); return
    try:
        with MFCController(verify=True) as mfc:
            mfc.set_setpoints(**clean)
            print("\nSetpoints written and now holding.")
            if input("Purge now (N2-only) before exit? [yes/No]: ").strip().lower() == "yes":
                mfc.purge(); print("Purged: N2-only.")
            else:
                print("Leaving setpoints in place. Reactor holds at commanded flow.")
    except OSError as e:
        print(f"Serial error: {e}")


if __name__ == "__main__":
    print("Aalborg MFC interface (read + write)\n")
    print("  1: Offline check   (no hardware, safe)")
    print("  2: Single read     (one SD query)")
    print("  3: Live monitor    (refreshes every second)")
    print("  4: Write setpoints (LIVE -- commands gas flow)")
    choice = input("Choose [1/2/3/4]: ").strip()
    if choice == "1":
        _offline_check()
    elif choice == "2":
        _single_read()
    elif choice == "3":
        _live_monitor()
    elif choice == "4":
        _write_once()
    else:
        print("Nothing selected.")
