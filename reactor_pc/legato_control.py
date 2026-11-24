"""
legato_control.py
=================

Direct Python interface to a KD Scientific Legato 200-series syringe pump.

This module bypasses the LabVIEW VI entirely and talks directly to the pump's
ASCII serial command interface with pyserial.

Typical use
-----------

    from legato_control import SyringeController, PUMP_PORTS

    with SyringeController(PUMP_PORTS[1], logger=print) as pump:
        pump.set_syringe_diameter(9.525)

        # Continuous infusion until explicitly stopped:
        pump.start_continuous_infusion(rate=0.5, rate_units="ml/min")
        ...
        pump.stop()

        # Or a targeted volume injection:
        result = pump.infuse_volume(
            volume=0.250,
            volume_units="ml",
            rate=0.500,
            rate_units="ml/min",
        )
        print(result)

The class exposes status() so higher-level controllers can monitor the pump's
reported motor state, delivered volume, target completion, limit switch, and
stall flag.  High-level monitored infusion methods treat a reported stall as a
hard error and attempt STOP before raising.

Legato 200 protocol notes used here
-----------------------------------
- Rig connections: see PUMP_PORTS; 115200 baud, 8 data bits, no parity, 2 stop bits.
- Commands are ASCII and terminated by carriage return.
- IRATE sets infusion rate; TVOLUME sets target volume; IRUN starts infusion;
  STOP stops the pump.
- STATUS returns three integer fields followed by a six-character flag field:
    current rate [fL/s], elapsed time [ms], delivered volume [fL], flags
  Flag 1: direction/running (I/W running, i/w idle)
  Flag 2: limit switch
  Flag 3: S = stalled
  Flag 4: T = trigger high
  Flag 5: direction input state
  Flag 6: T = target reached
- KD Scientific recommends issuing ``nvram off`` before automation commands.

Safety / behavior
-----------------
- close() only releases the serial port. It does NOT stop an active pump.
  This mirrors the behavior of the other CHLOE hardware drivers: hardware
  state is changed only by explicit commands.
- stop() sends STOP and then verifies that STATUS reports the motor idle.
- High-level blocking targeted injections stop the pump on timeout, Ctrl+C,
  communication error, unexpected stop, or stall before re-raising.
- The low-level status() method is observational: it reports a stall rather
  than raising. Call assert_healthy() when a hard fault gate is desired.

Dependencies
------------
    pip install pyserial
"""

from __future__ import annotations

from dataclasses import dataclass
import re
import threading
import time
from typing import Optional

import serial


# -----------------------------------------------------------------------------
# Serial configuration
# -----------------------------------------------------------------------------

# Syringe pump COM ports. Verify in Device Manager: USB virtual COM ports can be
# renumbered by Windows if a pump is plugged into a different USB socket.
# Pump 1 feeds the reactor-1 line; pump 2 feeds the reactor-2 line.
PUMP_PORTS = {
    1: "COM5",   # TODO: confirm
    2: "COM3",   # TODO: confirm
}
BAUD = 115200
BYTESIZE = serial.EIGHTBITS
PARITY = serial.PARITY_NONE
STOPBITS = serial.STOPBITS_TWO
SERIAL_READ_SLICE_S = 0.05
COMMAND_TIMEOUT_S = 2.0
RESPONSE_IDLE_GAP_S = 0.12

DEFAULT_SYRINGE_DIAMETER_MM = 9.525

# Give IRUN a brief period to transition from idle to running before deciding
# that a start command failed.
START_VERIFY_TIMEOUT_S = 3.0
START_VERIFY_POLL_S = 0.10
STOP_VERIFY_TIMEOUT_S = 5.0
STOP_VERIFY_POLL_S = 0.10

# Monitored targeted-injection polling interval.
DEFAULT_MONITOR_POLL_S = 0.50


# -----------------------------------------------------------------------------
# Exceptions
# -----------------------------------------------------------------------------

class SyringePumpError(RuntimeError):
    """Base class for Legato communication, command, and execution errors."""


class SyringePumpConnectionError(SyringePumpError):
    """Pump could not be opened or did not respond to serial commands."""


class SyringePumpCommandError(SyringePumpError):
    """Pump rejected a command or argument."""


class SyringePumpProtocolError(SyringePumpError):
    """Pump returned a response that could not be interpreted safely."""


class SyringePumpStallError(SyringePumpError):
    """Pump STATUS reported a motor stall."""


class SyringePumpUnexpectedStopError(SyringePumpError):
    """Pump stopped before the requested target was reached."""


class SyringePumpTimeoutError(SyringePumpError):
    """Requested operation did not complete within its allowed time."""


# -----------------------------------------------------------------------------
# Data models
# -----------------------------------------------------------------------------

@dataclass(frozen=True)
class PumpStatus:
    """Parsed response from the Legato STATUS command."""

    rate_fl_per_s: int
    elapsed_ms: int
    delivered_volume_fl: int
    flags: str
    raw_response: str

    @property
    def direction(self) -> str:
        c = self.flags[0].upper()
        if c == "I":
            return "infuse"
        if c == "W":
            return "withdraw"
        return "unknown"

    @property
    def running(self) -> bool:
        # The manual uses upper case for a running motor and lower case for idle.
        return self.flags[0] in ("I", "W")

    @property
    def idle(self) -> bool:
        return not self.running

    @property
    def limit_switch(self) -> Optional[str]:
        c = self.flags[1]
        if c == ".":
            return None
        if c.upper() == "I":
            return "infuse"
        if c.upper() == "W":
            return "withdraw"
        return c

    @property
    def stalled(self) -> bool:
        return self.flags[2].upper() == "S"

    @property
    def trigger_high(self) -> bool:
        return self.flags[3].upper() == "T"

    @property
    def direction_port(self) -> Optional[str]:
        c = self.flags[4]
        if c == ".":
            return None
        if c.upper() == "I":
            return "infuse"
        if c.upper() == "W":
            return "withdraw"
        return c

    @property
    def target_reached(self) -> bool:
        return self.flags[5].upper() == "T"

    @property
    def elapsed_s(self) -> float:
        return self.elapsed_ms / 1000.0

    @property
    def delivered_volume_ml(self) -> float:
        # 1 mL = 10^12 fL
        return self.delivered_volume_fl / 1.0e12

    @property
    def delivered_volume_ul(self) -> float:
        return self.delivered_volume_fl / 1.0e9

    @property
    def rate_ml_per_min(self) -> float:
        # fL/s -> mL/min
        return self.rate_fl_per_s * 60.0 / 1.0e12

    @property
    def rate_ul_per_min(self) -> float:
        return self.rate_fl_per_s * 60.0 / 1.0e9


@dataclass(frozen=True)
class InjectionResult:
    """Summary returned after a monitored targeted infusion completes."""

    requested_volume: float
    requested_volume_units: str
    requested_rate: float
    requested_rate_units: str
    final_status: PumpStatus
    wall_time_s: float

    @property
    def delivered_volume_ml(self) -> float:
        return self.final_status.delivered_volume_ml

    @property
    def target_reached(self) -> bool:
        return self.final_status.target_reached


# -----------------------------------------------------------------------------
# Unit helpers
# -----------------------------------------------------------------------------

_RATE_UNITS = {
    # human-readable spellings -> Legato compact syntax
    "ml/h": "m/h",
    "ml/hr": "m/h",
    "ml/hour": "m/h",
    "ml/min": "m/m",
    "ml/s": "m/s",
    "ml/sec": "m/s",
    "ul/h": "u/h",
    "ul/hr": "u/h",
    "ul/hour": "u/h",
    "ul/min": "u/m",
    "ul/s": "u/s",
    "ul/sec": "u/s",
    "µl/h": "u/h",
    "µl/min": "u/m",
    "µl/s": "u/s",
    "nl/h": "n/h",
    "nl/min": "n/m",
    "nl/s": "n/s",
    "pl/h": "p/h",
    "pl/min": "p/m",
    "pl/s": "p/s",
    # raw pump spellings are also accepted
    "m/h": "m/h",
    "m/m": "m/m",
    "m/s": "m/s",
    "u/h": "u/h",
    "u/m": "u/m",
    "u/s": "u/s",
    "n/h": "n/h",
    "n/m": "n/m",
    "n/s": "n/s",
    "p/h": "p/h",
    "p/m": "p/m",
    "p/s": "p/s",
}

_VOLUME_UNITS = {
    "ml": "ml",
    "ul": "ul",
    "µl": "ul",
    "nl": "nl",
    "pl": "pl",
}

_VOLUME_TO_ML = {
    "ml": 1.0,
    "ul": 1.0e-3,
    "nl": 1.0e-6,
    "pl": 1.0e-9,
}

_RATE_TO_ML_PER_MIN = {
    "m/h": 1.0 / 60.0,
    "m/m": 1.0,
    "m/s": 60.0,
    "u/h": 1.0e-3 / 60.0,
    "u/m": 1.0e-3,
    "u/s": 1.0e-3 * 60.0,
    "n/h": 1.0e-6 / 60.0,
    "n/m": 1.0e-6,
    "n/s": 1.0e-6 * 60.0,
    "p/h": 1.0e-9 / 60.0,
    "p/m": 1.0e-9,
    "p/s": 1.0e-9 * 60.0,
}


def _normalize_rate_units(units: str) -> str:
    key = str(units).strip().lower().replace("μ", "µ")
    try:
        return _RATE_UNITS[key]
    except KeyError:
        raise ValueError(
            f"Unsupported rate units {units!r}. Examples: 'ml/min', 'ul/min', "
            f"'nl/s', or raw Legato units such as 'm/m'."
        )


def _normalize_volume_units(units: str) -> str:
    key = str(units).strip().lower().replace("μ", "µ")
    try:
        return _VOLUME_UNITS[key]
    except KeyError:
        raise ValueError(
            f"Unsupported volume units {units!r}. Use ml, ul/µl, nl, or pl."
        )


def _positive_number(value, name: str) -> float:
    value = float(value)
    if value <= 0:
        raise ValueError(f"{name} must be > 0, got {value!r}")
    return value


# -----------------------------------------------------------------------------
# Controller
# -----------------------------------------------------------------------------

class SyringeController:
    """
    Persistent direct serial connection to a KD Scientific Legato 200 pump.

    Designed to mirror the lifecycle style of CHLOE's FurnaceController,
    MFCController, ValveController, and PressureController:

        pump = SyringeController(PUMP_PORTS[1], logger=log)
        pump.open()
        ...
        pump.stop()
        pump.close()

    or:

        with SyringeController(PUMP_PORTS[1]) as pump:
            ...

    Parameters
    ----------
    port:
        Windows COM port (required). Use PUMP_PORTS[n] for the rig's pumps.
    baudrate:
        Default 115200.
    protect_nvram:
        If True (recommended), issue ``nvram off`` when the connection opens.
    verify_on_open:
        If True, query ``ver`` after opening to prove that the pump responds.
    logger:
        Callable taking one string; use the CHLOE log function or print.
    """

    _STATUS_RE = re.compile(
        r"(?<!\d)(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+([iIwW][iIwW.][sS.][tT.][iIwW.][tT.])"
    )

    def __init__(
        self,
        port: str,
        baudrate: int = BAUD,
        *,
        logger=print,
        protect_nvram: bool = True,
        verify_on_open: bool = True,
        command_timeout_s: float = COMMAND_TIMEOUT_S,
        response_idle_gap_s: float = RESPONSE_IDLE_GAP_S,
    ):
        self.port = port
        self.baudrate = int(baudrate)
        self.log = logger
        self.protect_nvram = bool(protect_nvram)
        self.verify_on_open = bool(verify_on_open)
        self.command_timeout_s = float(command_timeout_s)
        self.response_idle_gap_s = float(response_idle_gap_s)
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.RLock()

    # -- lifecycle ------------------------------------------------------------

    def open(self):
        if self._ser is not None and self._ser.is_open:
            return self

        try:
            self._ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=BYTESIZE,
                parity=PARITY,
                stopbits=STOPBITS,
                timeout=SERIAL_READ_SLICE_S,
                write_timeout=self.command_timeout_s,
            )
        except Exception as e:
            self._ser = None
            raise SyringePumpConnectionError(
                f"Could not open Legato pump on {self.port} at {self.baudrate} baud: {e}"
            ) from e

        try:
            # Wake/re-establish the command prompt. We deliberately tolerate an
            # empty response here; the following real command is the proof.
            self._ser.reset_input_buffer()
            self._ser.write(b"\r")
            self._ser.flush()
            self._read_response(allow_empty=True, timeout_s=0.5)

            if self.protect_nvram:
                try:
                    self.command("nvram off")
                except SyringePumpCommandError as e:
                    raise SyringePumpProtocolError(
                        "Pump rejected 'nvram off'. KD Scientific notes that a Legato "
                        "can switch command sets; if this has happened, restore the Ultra "
                        "command set (e.g. with Pump Terminal / 'cmd ultra') before using "
                        "this automated controller. Original response: " + str(e)
                    ) from e

            if self.verify_on_open:
                version = self.version()
                self.log(f"[SYRINGE] Connected on {self.port}: {version}")
            else:
                self.log(f"[SYRINGE] Serial connection established on {self.port}")

            return self

        except Exception:
            try:
                self._ser.close()
            finally:
                self._ser = None
            raise

    def close(self):
        """Release the serial port. Does NOT issue STOP."""
        if self._ser is None:
            return
        try:
            self._ser.close()
        finally:
            self._ser = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return None

    def _require_open(self):
        if self._ser is None or not self._ser.is_open:
            raise SyringePumpConnectionError(
                "SyringeController is not open. Call open() or use it as a context manager."
            )

    # -- low-level serial -----------------------------------------------------

    def _read_response(self, *, allow_empty=False, timeout_s=None) -> str:
        """Read until the pump has gone quiet after returning data.

        Legato responses normally end with a prompt, but STATUS is documented
        primarily as a CR/LF-terminated data record. Using an idle-gap terminator
        handles both forms without depending on the exact prompt character.
        """
        self._require_open()
        if timeout_s is None:
            timeout_s = self.command_timeout_s

        deadline = time.monotonic() + float(timeout_s)
        last_byte_t = None
        buf = bytearray()

        while time.monotonic() < deadline:
            chunk = self._ser.read(self._ser.in_waiting or 1)
            now = time.monotonic()
            if chunk:
                buf.extend(chunk)
                last_byte_t = now
                continue

            if buf and last_byte_t is not None and (now - last_byte_t) >= self.response_idle_gap_s:
                break

        text = buf.decode("ascii", errors="replace")
        if not text and not allow_empty:
            raise SyringePumpConnectionError(
                f"No response from Legato pump on {self.port} within {timeout_s:.2f}s"
            )
        return text

    @staticmethod
    def _raise_for_error(command: str, response: str) -> None:
        lower = response.lower()

        # Explicit pump UI/error code. Error 217 is specifically motor stall.
        stall_match = re.search(r"error\s*217\b", lower, flags=re.IGNORECASE)
        if stall_match or "motor has stalled" in lower:
            raise SyringePumpStallError(
                f"Legato reported a motor stall while executing {command!r}: {response.strip()}"
            )

        if "command error:" in lower or "argument error:" in lower:
            raise SyringePumpCommandError(
                f"Legato rejected {command!r}: {response.strip()}"
            )

        # Catch other numbered error responses without pretending to interpret
        # every firmware-specific code here.
        if re.search(r"\berror\s+\d{3}\b", lower, flags=re.IGNORECASE):
            raise SyringePumpCommandError(
                f"Legato returned an error while executing {command!r}: {response.strip()}"
            )

    def command(self, command: str, *, timeout_s=None, allow_empty=False) -> str:
        """Send one ASCII command and return the raw pump response."""
        self._require_open()
        command = str(command).strip()
        if not command:
            raise ValueError("command must not be empty")

        with self._lock:
            try:
                self._ser.reset_input_buffer()
                self._ser.write((command + "\r").encode("ascii"))
                self._ser.flush()
                response = self._read_response(
                    allow_empty=allow_empty,
                    timeout_s=timeout_s,
                )
            except SyringePumpError:
                raise
            except Exception as e:
                raise SyringePumpConnectionError(
                    f"Serial failure while executing {command!r}: {e}"
                ) from e

        self._raise_for_error(command, response)
        return response

    # -- identity / configuration --------------------------------------------

    def version(self) -> str:
        """Return the short version string reported by VER."""
        response = self.command("ver")
        # Prefer the descriptive line; leave prompts/address prefixes behind.
        for line in re.split(r"[\r\n]+", response):
            clean = line.strip()
            clean = re.sub(r"^\d{1,2}:\s*", "", clean)
            if "legato" in clean.lower():
                return clean
        return response.strip()

    def set_syringe_diameter(self, diameter_mm: float) -> None:
        diameter_mm = _positive_number(diameter_mm, "diameter_mm")
        self.command(f"diameter {diameter_mm:.5g}")
        self.log(f"[SYRINGE] Diameter -> {diameter_mm:.4f} mm")

    def set_infuse_rate(self, rate: float, units: str = "ml/min") -> None:
        rate = _positive_number(rate, "rate")
        pump_units = _normalize_rate_units(units)
        self.command(f"irate {rate:.10g} {pump_units}")
        self.log(f"[SYRINGE] Infuse rate -> {rate:g} {units}")

    def set_target_volume(self, volume: float, units: str = "ml") -> None:
        volume = _positive_number(volume, "volume")
        pump_units = _normalize_volume_units(units)
        self.command(f"tvolume {volume:.10g} {pump_units}")
        self.log(f"[SYRINGE] Target volume -> {volume:g} {units}")

    def clear_target_volume(self) -> None:
        self.command("ctvolume")

    def clear_target_time(self) -> None:
        self.command("cttime")

    def clear_infused_volume(self) -> None:
        self.command("civolume")

    def clear_infused_time(self) -> None:
        self.command("citime")

    # -- status ---------------------------------------------------------------

    def status(self) -> PumpStatus:
        """Query and parse the pump's raw STATUS record."""
        response = self.command("status")
        match = self._STATUS_RE.search(response)
        if not match:
            raise SyringePumpProtocolError(
                "Could not parse Legato STATUS response. Expected three integers "
                f"and six flags; received: {response!r}"
            )

        rate_fl_s = int(match.group(1))
        elapsed_ms = int(match.group(2))
        volume_fl = int(match.group(3))
        flags = match.group(4)

        return PumpStatus(
            rate_fl_per_s=rate_fl_s,
            elapsed_ms=elapsed_ms,
            delivered_volume_fl=volume_fl,
            flags=flags,
            raw_response=response,
        )

    def assert_healthy(self, status: Optional[PumpStatus] = None) -> PumpStatus:
        """Raise on a stall; otherwise return the status object."""
        if status is None:
            status = self.status()
        if status.stalled:
            raise SyringePumpStallError(
                "Legato STATUS stall flag is set "
                f"(flags={status.flags!r}, delivered={status.delivered_volume_ml:.6g} ml)."
            )
        return status

    # -- run / stop -----------------------------------------------------------

    def start_infusion(self, *, verify=True) -> PumpStatus:
        """Issue IRUN and optionally verify that the pump began running."""
        self.command("irun")
        self.log("[SYRINGE] IRUN commanded")

        if not verify:
            return self.status()

        deadline = time.monotonic() + START_VERIFY_TIMEOUT_S
        last_status = None
        while time.monotonic() < deadline:
            last_status = self.status()
            self.assert_healthy(last_status)
            if last_status.running:
                self.log(
                    f"[SYRINGE] Infusion running; flags={last_status.flags}, "
                    f"rate={last_status.rate_ml_per_min:.6g} ml/min"
                )
                return last_status
            if last_status.target_reached:
                # Very small targets can complete before the first status poll.
                return last_status
            time.sleep(START_VERIFY_POLL_S)

        raise SyringePumpUnexpectedStopError(
            "IRUN was accepted, but STATUS did not report a running motor within "
            f"{START_VERIFY_TIMEOUT_S:.1f}s. Last status={last_status!r}"
        )

    def stop(self, *, verify=True, timeout_s: float = STOP_VERIFY_TIMEOUT_S) -> PumpStatus:
        """Send STOP and verify that STATUS reports the motor idle."""
        self.command("stop")
        self.log("[SYRINGE] STOP commanded")

        if not verify:
            return self.status()

        deadline = time.monotonic() + float(timeout_s)
        last_status = None
        while time.monotonic() < deadline:
            last_status = self.status()
            if not last_status.running:
                self.log(
                    f"[SYRINGE] Pump idle after STOP; flags={last_status.flags}"
                )
                return last_status
            time.sleep(STOP_VERIFY_POLL_S)

        raise SyringePumpTimeoutError(
            f"STOP was sent but the pump still reported running after {timeout_s:.1f}s. "
            f"Last status={last_status!r}"
        )

    def stop_best_effort(self) -> None:
        """Attempt STOP without masking an existing exception."""
        try:
            self.stop(verify=True)
        except Exception as e:
            self.log(f"[SYRINGE] WARNING: best-effort STOP failed: {e!r}")

    # -- high-level operations ------------------------------------------------

    def start_continuous_infusion(
        self,
        *,
        rate: float,
        rate_units: str = "ml/min",
        syringe_diameter_mm: Optional[float] = None,
        clear_counter: bool = True,
    ) -> PumpStatus:
        """Start an infusion that continues until stop() is called.

        Any stale target volume/time is explicitly cleared first so a prior
        experiment cannot unexpectedly terminate this infusion.
        """
        current = self.status()
        self.assert_healthy(current)
        if current.running:
            raise SyringePumpCommandError(
                "Refusing to reconfigure a running pump. Call stop() first."
            )

        if syringe_diameter_mm is not None:
            self.set_syringe_diameter(syringe_diameter_mm)

        self.clear_target_volume()
        self.clear_target_time()
        if clear_counter:
            self.clear_infused_volume()
            self.clear_infused_time()
        self.set_infuse_rate(rate, rate_units)
        return self.start_infusion(verify=True)

    def infuse_volume(
        self,
        *,
        volume: float,
        volume_units: str = "ml",
        rate: float,
        rate_units: str = "ml/min",
        syringe_diameter_mm: Optional[float] = None,
        wait: bool = True,
        poll_s: float = DEFAULT_MONITOR_POLL_S,
        timeout_s: Optional[float] = None,
        clear_counter: bool = True,
    ):
        """Infuse a specified volume at a specified rate.

        If ``wait`` is True (default), block while polling STATUS until the
        target-reached flag is set. A motor stall, unexpected stop, timeout,
        Ctrl+C, or serial exception causes a best-effort STOP before the error
        propagates. Returns InjectionResult when complete.

        If ``wait`` is False, returns the first PumpStatus after IRUN and leaves
        monitoring/stopping to the caller.
        """
        volume = _positive_number(volume, "volume")
        rate = _positive_number(rate, "rate")
        pump_volume_units = _normalize_volume_units(volume_units)
        pump_rate_units = _normalize_rate_units(rate_units)

        current = self.status()
        self.assert_healthy(current)
        if current.running:
            raise SyringePumpCommandError(
                "Refusing to reconfigure a running pump. Call stop() first."
            )

        if syringe_diameter_mm is not None:
            self.set_syringe_diameter(syringe_diameter_mm)

        # Ensure this run is controlled by volume only, not a stale time target.
        self.clear_target_time()
        self.clear_target_volume()
        if clear_counter:
            self.clear_infused_volume()
            self.clear_infused_time()

        self.set_infuse_rate(rate, rate_units)
        self.set_target_volume(volume, volume_units)

        started = self.start_infusion(verify=True)
        if not wait:
            return started

        # If caller did not specify a timeout, derive a generous one from the
        # commanded dose. This catches a pump that stays 'running' forever but
        # never reports target completion.
        if timeout_s is None:
            volume_ml = volume * _VOLUME_TO_ML[pump_volume_units]
            rate_ml_min = rate * _RATE_TO_ML_PER_MIN[pump_rate_units]
            ideal_s = 60.0 * volume_ml / rate_ml_min
            timeout_s = max(30.0, ideal_s * 1.50 + 15.0)

        t0 = time.monotonic()
        last_status = started

        try:
            while True:
                last_status = self.status()
                self.assert_healthy(last_status)

                if last_status.target_reached:
                    wall_s = time.monotonic() - t0
                    self.log(
                        f"[SYRINGE] Target reached after {wall_s:.2f}s; "
                        f"delivered={last_status.delivered_volume_ml:.6g} ml, "
                        f"flags={last_status.flags}"
                    )
                    return InjectionResult(
                        requested_volume=volume,
                        requested_volume_units=volume_units,
                        requested_rate=rate,
                        requested_rate_units=rate_units,
                        final_status=last_status,
                        wall_time_s=wall_s,
                    )

                if not last_status.running:
                    raise SyringePumpUnexpectedStopError(
                        "Pump became idle before target-reached was reported "
                        f"(flags={last_status.flags!r}, "
                        f"delivered={last_status.delivered_volume_ml:.6g} ml)."
                    )

                if (time.monotonic() - t0) > float(timeout_s):
                    raise SyringePumpTimeoutError(
                        f"Target volume was not reached within {timeout_s:.1f}s "
                        f"(last delivered={last_status.delivered_volume_ml:.6g} ml, "
                        f"flags={last_status.flags!r})."
                    )

                time.sleep(max(0.05, float(poll_s)))

        except BaseException:
            # Includes Ctrl+C. If the monitoring loop exits abnormally, do not
            # leave a pump running merely because Python stopped waiting.
            self.stop_best_effort()
            raise


# -----------------------------------------------------------------------------
# Safe command-line diagnostic
# -----------------------------------------------------------------------------

def _diagnostic_main():
    """Connection/status check only; never starts motor motion."""
    import argparse

    parser = argparse.ArgumentParser(
        description="Query a KD Scientific Legato pump without starting it."
    )
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--pump", type=int, choices=sorted(PUMP_PORTS),
                        help="pump number (uses PUMP_PORTS)")
    target.add_argument("--port", help="explicit COM port, e.g. COM5")
    parser.add_argument("--no-nvram", action="store_true")
    args = parser.parse_args()

    port = args.port or PUMP_PORTS[args.pump]
    with SyringeController(
        port=port,
        protect_nvram=not args.no_nvram,
        logger=print,
    ) as pump:
        st = pump.status()
        print(st)
        print(
            f"running={st.running} direction={st.direction} stalled={st.stalled} "
            f"target_reached={st.target_reached} "
            f"delivered_ml={st.delivered_volume_ml:.9g}"
        )


if __name__ == "__main__":
    _diagnostic_main()
