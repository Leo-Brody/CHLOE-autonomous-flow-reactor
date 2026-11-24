"""
pressure_control.py
===================

Direct Python interface to the CHLOE upstream pressure transmitter via
NI-DAQmx and the NI-9203 current-input module.

Replaces:
    Pressure-LP-no-valve.vi

Hardware:
    NI CompactDAQ
    NI-9203
    Physical channel: cDAQ1Mod4/ai0

Conversion reproduced from the legacy LabVIEW VI:

    Pressure_psig = (Current_A - 0.004) * 2142.8

Current is returned by NI-DAQmx in amperes.
"""

import nidaqmx
from nidaqmx.constants import CurrentUnits, CurrentShuntResistorLocation


# -----------------------------------------------------------------------------
# Hardware configuration
# -----------------------------------------------------------------------------

PHYSICAL_CHANNEL = "cDAQ1Mod4/ai0"

# NI-9203 current measurement range
MIN_CURRENT_A = 0.0
MAX_CURRENT_A = 0.020

# Legacy LabVIEW pressure conversion
ZERO_CURRENT_A = 0.004
PSIG_PER_AMP = 2142.8

READ_TIMEOUT_S = 2.0


class PressureController:
    """Persistent NI-DAQmx connection to the upstream pressure transmitter."""

    def __init__(self, channel=PHYSICAL_CHANNEL, logger=print):
        self.channel = channel
        self.log = logger
        self._task = None

    def open(self):
        """Create and start the NI-DAQmx current-input task."""
        self._task = nidaqmx.Task()

        self._task.ai_channels.add_ai_current_chan(
            physical_channel=self.channel,
            min_val=MIN_CURRENT_A,
            max_val=MAX_CURRENT_A,
            units=CurrentUnits.AMPS,
            shunt_resistor_loc=CurrentShuntResistorLocation.INTERNAL,
        )

        self._task.start()
        self.log(
            f"[PRESSURE] NI-9203 connection established on "
            f"{self.channel}"
        )
        return self

    def close(self):
        """Stop and release the NI-DAQmx task."""
        if self._task is None:
            return

        try:
            self._task.stop()
        finally:
            self._task.close()
            self._task = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return None

    def _require_open(self):
        if self._task is None:
            raise RuntimeError(
                "PressureController is not open. "
                "Call open() before reading pressure."
            )

    def read_current(self):
        """Return the NI-9203 current measurement in amperes."""
        self._require_open()

        current_A = float(
            self._task.read(timeout=READ_TIMEOUT_S)
        )

        self.log(
            f"[PRESSURE] Current = {current_A * 1000.0:.4f} mA"
        )

        return current_A

    def read_psig(self):
        """Read current and convert it to pressure in psig."""
        current_A = self.read_current()

        pressure_psig = (
            current_A - ZERO_CURRENT_A
        ) * PSIG_PER_AMP

        self.log(
            f"[PRESSURE] Pressure = {pressure_psig:.3f} psig"
        )

        return pressure_psig