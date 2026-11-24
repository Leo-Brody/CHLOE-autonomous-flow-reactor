"""
furnace_control.py
==========

Python interface to the Mellen furnace's Love Controls Series 16B temperature
controller over Modbus RTU (RS-485), replacing CHLOE's LabVIEW furnace control
path (Mellen Control.vi via VI Server). The module talks directly to the
controller with minimalmodbus over the serial port -- no LabVIEW, NI-VISA, or
NI runtime is required for furnace communication.

SUPPORTED OPERATIONS
--------------------
- Read the process value (PV = measured furnace temperature).
- Read the setpoint value (SV = target furnace temperature).
- Write a new SV directly to the controller.
- Verify an SV write by immediately reading the setpoint back.
- Check whether Modbus communication writes are enabled before attempting an
  SV change.

The module deliberately limits writes to the furnace setpoint. It does not
modify PID tuning parameters or other controller configuration.

WHAT THIS REPLACES
------------------
CHLOE previously controlled the furnace by running a LabVIEW VI, populating its
setpoint control, and scraping its PV indicator. This module performs the same
PV/SV communication directly over Modbus RTU, allowing the furnace portion of
the automation stack to operate independently of LabVIEW and its license
server.

INSTRUMENT
----------
Love Controls Series 16B PID controller (Dwyer), on the Mellen furnace.
Modbus RTU, RS-485, reached as a COM port via a USB/RS-232-to-RS-485 adapter.

Settings (from CHLOE's LabVIEW config, cross-checked against the 16B manual):
    Port         COM4
    Baud         9600
    Parity       EVEN         <- note: differs from the MFC (which was none)
    Stop bits    1            <- and the MFC used 2
    Data bits    8
    Mode         Modbus RTU
    Slave addr   1

REGISTER MAP
------------
    0x1000  Process value (PV)   unit 0.1 degree
    0x1001  Set point (SV)       unit 0.1 degree
    0x0810  Communication-write enable bit

PV and SV are read with function code 03. SV is written with function code 06.
Temperatures are stored in tenths of a degree, so 21.0 C is transmitted as 210.

PV ERROR CODES
--------------
The 16B reports sensor/instrument faults in the PV register as 0x8xxx codes:
    0x8002  initial process (temperature not yet available)
    0x8003  temperature sensor not connected
    0x8004  temperature sensor input error
    0x8006  cannot get temperature (ADC input error)
    0x8007  memory read/write error

The module checks for these codes before temperature scaling and raises
FurnaceSensorError, preventing a fault code from being interpreted as a
plausible temperature.

SV WRITE BEHAVIOR
-----------------
set_setpoint(temperature_C) first confirms that communication writes are
enabled. It then converts the requested temperature to the controller's 0.1 C
integer representation and writes register 0x1001. By default, the function
reads the SV back immediately and raises FurnaceError if the returned value does
not match the requested setpoint within 0.05 C.

Typical usage:

    from furnace_control import FurnaceController

    with FurnaceController(logger=print) as furnace:
        furnace.set_setpoint(21.0)
        pv = furnace.read_temperature()
        sv = furnace.read_setpoint()

Using FurnaceController as a context manager ensures that the serial port is
closed and released when the operation finishes, including if an exception is
raised.

DEPENDENCIES
------------
    pip install minimalmodbus      (pulls in pyserial)

No vendor driver is required beyond the USB-RS485 adapter's installed serial
driver.

SOURCES
-------
    Love Controls Series 4B/8B/16B/32B manual, Bulletin E-90-BPC (Dwyer).
    CHLOE set_furnace_sv / wait_for_furnace_at_T behavior.
    minimalmodbus documentation: https://minimalmodbus.readthedocs.io/
"""

import minimalmodbus
import serial   # for the parity/stopbit constants


# -----------------------------------------------------------------------------
# Configuration  (from CHLOE's LabVIEW Modbus block, verified against the manual)
# -----------------------------------------------------------------------------
PORT = "COM4"
SLAVE_ADDRESS = 1
BAUD = 9600
PARITY = serial.PARITY_EVEN     # furnace uses EVEN parity (MFC used none)
STOPBITS = 1                    # furnace uses 1 stop bit (MFC used 2)
BYTESIZE = 8
TIMEOUT_S = 1.0

# Register addresses (Love 16B).
REG_PV = 0x1000     # process value (actual temperature), unit 0.1 deg
REG_SV = 0x1001     # set point (target), unit 0.1 deg; readable and writable
REG_COMM_WRITE_ENABLE = 0x0810  # communication-write enable bit

SCALE = 10.0        # register is tenths of a degree -> divide by 10 for degrees

# PV-register fault codes (returned instead of a temperature). See module docs.
PV_ERROR_CODES = {
    0x8002: "initial process -- temperature not yet available",
    0x8003: "temperature sensor not connected",
    0x8004: "temperature sensor input error",
    0x8006: "cannot get temperature (ADC input error)",
    0x8007: "memory read/write error",
}


class FurnaceError(RuntimeError):
    """Base class for furnace communication, read, or write problems."""


class FurnaceSensorError(FurnaceError):
    """Raised when the PV register returns a sensor/instrument fault code."""


class FurnaceController:
    """
    Direct Modbus connection to the Love 16B furnace controller.

    Use as a context manager so the serial port is always released:

        with FurnaceController() as furnace:
            furnace.set_setpoint(21.0)
            print(furnace.read_temperature())
            print(furnace.read_setpoint())

    read_temperature() returns the PV in degrees C and raises
    FurnaceSensorError for documented controller/sensor faults.

    read_setpoint() returns the current SV in degrees C.

    set_setpoint() writes a new SV after confirming communication writes are
    enabled and, by default, verifies the write by reading the SV back.
    """

    def __init__(self, port=PORT, slave=SLAVE_ADDRESS, logger=print):
        self.port = port
        self.slave = slave
        self.log = logger
        self._inst = None

    # -- lifecycle ------------------------------------------------------------

    def open(self):
        inst = minimalmodbus.Instrument(self.port, self.slave, mode=minimalmodbus.MODE_RTU)
        inst.serial.baudrate = BAUD
        inst.serial.bytesize = BYTESIZE
        inst.serial.parity = PARITY
        inst.serial.stopbits = STOPBITS
        inst.serial.timeout = TIMEOUT_S
        self._inst = inst
        return self

    def close(self):
        if self._inst is not None:
            # minimalmodbus opens an underlying pyserial port; close it.
            try:
                self._inst.serial.close()
            finally:
                self._inst = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return None

    def _require_open(self):
        if self._inst is None:
            raise RuntimeError(
                "FurnaceController is not open. Use it as a context manager: "
                "`with FurnaceController() as furnace:`"
            )

    # -- reads ----------------------------------------------------------------

    def _read_raw_unsigned(self, register):
        """Read one holding register as a raw UNSIGNED 16-bit int (func 03).

        Unsigned so the exact fault-code bit patterns (e.g. 0x8003) match. The
        caller reinterprets as signed for temperature values."""
        self._require_open()
        return self._inst.read_register(register, number_of_decimals=0,
                                        functioncode=3, signed=False)

    @staticmethod
    def _as_signed(raw):
        """Reinterpret an unsigned 16-bit value as two's-complement signed,
        so negative temperatures (e.g. 0xFF6A -> -150 -> -15.0 C) scale right."""
        return raw - 0x10000 if raw >= 0x8000 else raw

    def _check_pv_fault(self, raw):
        """Raise if a raw PV value is one of the controller's fault codes.

        IMPORTANT: only the specific documented codes 0x8002-0x8007 are faults.
        We must NOT treat every high-bit value as a fault, because negative
        temperatures come back as two's-complement signed values (e.g. -15.0 C
        is stored as 0xFF6A, which has the high bit set). Those are read as
        signed integers elsewhere; here we compare against the exact fault list.
        """
        # raw arrives here as an unsigned 16-bit value (0..65535) so the exact
        # fault codes match regardless of how the temperature is later signed.
        if raw in PV_ERROR_CODES:
            raise FurnaceSensorError(
                f"Furnace PV register returned fault 0x{raw:04X}: "
                f"{PV_ERROR_CODES[raw]}"
            )

    def read_temperature(self):
        """Return the furnace process value (actual temperature) in degrees.

        Raises FurnaceSensorError if the controller reports a sensor fault.
        Handles negative temperatures (two's-complement) correctly."""
        raw = self._read_raw_unsigned(REG_PV)
        self._check_pv_fault(raw)                 # exact fault codes only
        temp = self._as_signed(raw) / SCALE       # then interpret as signed
        self.log(f"[FURNACE] PV = {temp:.1f} deg (raw 0x{raw:04X})")
        return temp

    def read_setpoint(self):
        """Return the furnace set point (target temperature) in degrees C."""
        raw = self._read_raw_unsigned(REG_SV)
        temp = self._as_signed(raw) / SCALE
        self.log(f"[FURNACE] SV = {temp:.1f} deg (raw 0x{raw:04X})")
        return temp

    def read_all(self):
        """Return {'PV': actual_deg, 'SV': setpoint_deg}."""
        return {"PV": self.read_temperature(), "SV": self.read_setpoint()}

    def communication_writes_enabled(self):
        """Return True if the controller currently permits Modbus writes."""
        self._require_open()
        return bool(
            self._inst.read_bit(REG_COMM_WRITE_ENABLE, functioncode=2)
        )

    def set_setpoint(self, temperature_C: float, verify: bool = True):
        """Write the furnace SV in degrees C.

        The requested value is converted to tenths of a degree and written to
        REG_SV using Modbus function code 06. Before writing, the controller's
        communication-write enable bit is checked. If ``verify`` is True, the
        SV is read back immediately and FurnaceError is raised if the returned
        value differs from the request by more than 0.05 C.

        Returns the verified SV when ``verify`` is True; otherwise returns None.
        """
        self._require_open()
        temperature_C = float(temperature_C)
        if not self.communication_writes_enabled():
            raise FurnaceError(
                "Furnace communication writes are disabled "
                "(bit register 0x0810)"
            )
        raw = int(round(temperature_C*SCALE))
        self._inst.write_register(REG_SV, raw, number_of_decimals=0, functioncode=6, signed=True,)
        self.log(
            f"[FURNACE] SV -> {temperature_C: .1f} deg "
            f"(raw {raw})"
        )
        if verify:
            actual_sv = self.read_setpoint()
            if abs(actual_sv - temperature_C) > 0.05:
                raise FurnaceError(
                    f"SV write verification failed: "
                    f"requested={temperature_C:.1f} C, "
                    f"readback={actual_sv:.1f} C"
                )
            return actual_sv
    
# Module-level one-shot, drop-in shaped for CHLOE's PV read.
def read_furnace_pv(port=PORT, slave=SLAVE_ADDRESS, logger=print):
    """One-shot: open, read PV in degrees, close."""
    with FurnaceController(port=port, slave=slave, logger=logger) as furnace:
        return furnace.read_temperature()


# -----------------------------------------------------------------------------
# Launcher:  python furnace_control.py
#   1: Offline check   -- no hardware; shows config, register map, decode logic
#   2: Single read     -- read PV (and SV) once
#   3: Live monitor    -- refresh PV every second (Ctrl-C to stop)
# -----------------------------------------------------------------------------
def _decode_demo(raw):
    """Show how a raw register value is interpreted (for the offline check)."""
    if raw in PV_ERROR_CODES:
        return f"raw 0x{raw:04X} -> FAULT ({PV_ERROR_CODES[raw]})"
    signed = raw - 0x10000 if raw >= 0x8000 else raw
    return f"raw 0x{raw:04X} ({signed:>6}) -> {signed/SCALE:.1f} deg"


def _offline_check():
    print(f"Port {PORT}  slave {SLAVE_ADDRESS}  {BAUD} 8-E-1  Modbus RTU")
    print(f"PV register 0x{REG_PV:04X}, SV register 0x{REG_SV:04X}, "
          f"scale /{SCALE:.0f}\n")
    print("Raw-value decode self-check:")
    for raw in (0x0000, 0x00C8, 0x08AE, 0x2710, 0xFF6A, 0x8002, 0x8003, 0x8006):
        print("  " + _decode_demo(raw))
    print("\n(0x00C8=200 -> 20.0 deg, 0x08AE=2222 -> 222.2 deg, "
          "0x2710=10000 -> 1000.0 deg, 0xFF6A -> -15.0 deg; 0x800x -> faults)")


def _single_read():
    try:
        with FurnaceController(logger=lambda m: None) as f:
            data = f.read_all()
        print(f"  PV (actual) = {data['PV']:.1f} deg")
        print(f"  SV (target) = {data['SV']:.1f} deg")
    except FurnaceSensorError as e:
        print(f"  SENSOR FAULT: {e}")
    except (FurnaceError, OSError, ValueError) as e:
        print(f"  Read failed: {e}")


def _live_monitor(interval_s=1.0):
    import time
    print(f"Furnace live monitor ({PORT}) -- Ctrl-C to stop.\n")
    try:
        with FurnaceController(logger=lambda m: None) as f:
            while True:
                try:
                    pv = f.read_temperature()
                    line = f"PV = {pv:7.1f} deg"
                except FurnaceSensorError as e:
                    line = f"SENSOR FAULT: {e}"
                print("  " + line + "        ", end="\r", flush=True)
                time.sleep(interval_s)
    except KeyboardInterrupt:
        print("\nStopped.")
    except OSError as e:
        print(f"\nSerial error: {e}")


if __name__ == "__main__":
    print("Mellen furnace (Love 16B) reader")
    while True:
        print("\n  1: Offline check (no hardware, safe)")
        print("  2: Single read   (PV and SV)")
        print("  3: Live monitor  (PV every second)")
        print("  q: Quit")
        try:
            choice = input("Choose [1/2/3/q]: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\nExiting.")
            break

        if choice in ("q", "quit", "exit", ""):
            print("Exiting.")
            break
        elif choice == "1":
            _offline_check()
        elif choice == "2":
            _single_read()
        elif choice == "3":
            _live_monitor()
        else:
            print("  Not a valid choice.")
