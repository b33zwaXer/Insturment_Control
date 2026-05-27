"""
Keysight MSO-X 3104T Live Streaming Oscilloscope
=================================================
Two dedicated threaded PyVISA connections:
  - DATA connection  : HiSLIP (high-speed waveform acquisition)
  - CONTROL connection: inst0 (settings R/W, channel config)

Usage:
    python scope_stream.py

Dependencies:
    pip install pyvisa pyvisa-py matplotlib numpy
    (or with NI-VISA backend: just pyvisa matplotlib numpy)
"""

import threading
import queue
import time
from enum import Enum, auto
import numpy as np
import matplotlib
matplotlib.use("TkAgg")  # Ensure Tk backend
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.widgets import RectangleSelector
from dataclasses import dataclass, field
from typing import Optional
import pyvisa
import tkinter as tk
from tkinter import ttk

# ──────────────────────────────────────────────────────────────────────────────
# Resource strings
# ──────────────────────────────────────────────────────────────────────────────
RESOURCE_DATA    = "TCPIP::msox.local::hislip0::INSTR"   # streaming / waveform
RESOURCE_CONTROL = "TCPIP::msox.local::inst0::INSTR"     # settings R/W
# RESOURCE_SOCKET = "TCPIP::msox.local::5025::SOCKET"    # raw socket fallback

# ──────────────────────────────────────────────────────────────────────────────
# Control polling interval (seconds)
# ──────────────────────────────────────────────────────────────────────────────
# How often to poll the scope for settings changes (Run/Stop, timebase, etc.)
# Adjust this value to balance responsiveness vs. communication overhead
CONTROL_POLL_INTERVAL = 0.5  # seconds

# ──────────────────────────────────────────────────────────────────────────────
# Waveform streaming points
# ──────────────────────────────────────────────────────────────────────────────
# Number of points to transfer during live streaming (RUN mode)
# Lower = faster updates, higher = more detail
# When STOPPED, switches to MAX points for full resolution
STREAMING_POINTS = 2000  # points (1000-2000 recommended for smooth display)

# ──────────────────────────────────────────────────────────────────────────────
# Keysight channel colour palette (matches front-panel colours)
# ──────────────────────────────────────────────────────────────────────────────
KEYSIGHT_COLORS = {
    1: "#FFD700",   # CH1 – Yellow
    2: "#00FF7F",   # CH4 – Green
    3: "#00BFFF",   # CH2 – Cyan/Blue
    4: "#FF69B4",   # CH3 – Pink/Magenta
    
}

KEYSIGHT_COLORS_DARK = {
    1: "#FFD700",
    2: "#39FF14",
    3: "#00CFFF",
    4: "#FF6EC7",

}

# ──────────────────────────────────────────────────────────────────────────────
# Standard oscilloscope scale values (V/div)
# ──────────────────────────────────────────────────────────────────────────────
SCALE_OPTIONS = [
    "1mV", "2mV", "5mV", "10mV", "20mV", "50mV",
    "100mV", "200mV", "500mV",
    "1V", "2V", "5V", "10V",
]

SCALE_VALUES = {
    "1mV": 0.001, "2mV": 0.002, "5mV": 0.005,
    "10mV": 0.01, "20mV": 0.02, "50mV": 0.05,
    "100mV": 0.1, "200mV": 0.2, "500mV": 0.5,
    "1V": 1.0, "2V": 2.0, "5V": 5.0, "10V": 10.0,
}

# ──────────────────────────────────────────────────────────────────────────────
# Timebase options (s/div)
# ──────────────────────────────────────────────────────────────────────────────
TIMEBASE_OPTIONS = [
    "2ns", "5ns", "10ns", "20ns", "50ns", "100ns", "200ns", "500ns",
    "1us", "2us", "5us", "10us", "20us", "50us", "100us", "200us", "500us",
    "1ms", "2ms", "5ms", "10ms", "20ms", "50ms", "100ms", "200ms", "500ms", "1s"
]

TIMEBASE_VALUES = {
    "2ns": 2e-9, "5ns": 5e-9, "10ns": 10e-9, "20ns": 20e-9, "50ns": 50e-9,
    "100ns": 100e-9, "200ns": 200e-9, "500ns": 500e-9,
    "1us": 1e-6, "2us": 2e-6, "5us": 5e-6, "10us": 10e-6, "20us": 20e-6,
    "50us": 50e-6, "100us": 100e-6, "200us": 200e-6, "500us": 500e-6,
    "1ms": 1e-3, "2ms": 2e-3, "5ms": 5e-3, "10ms": 10e-3, "20ms": 20e-3,
    "50ms": 50e-3, "100ms": 100e-3, "200ms": 200e-3, "500ms": 500e-3, "1s": 1.0,
}

# ──────────────────────────────────────────────────────────────────────────────
# Trigger configuration options
# ──────────────────────────────────────────────────────────────────────────────
TRIGGER_SOURCES = ["CH1", "CH2", "CH3", "CH4", "EXT", "LINE"]
TRIGGER_SOURCE_SCPI = {
    "CH1": "CHANnel1", "CH2": "CHANnel2", "CH3": "CHANnel3", "CH4": "CHANnel4",
    "EXT": "EXTernal", "LINE": "LINE"
}

TRIGGER_TYPES = ["EDGE", "GLITCH", "PATTERN"]
TRIGGER_TYPE_SCPI = {"EDGE": "EDGE", "GLITCH": "GLITch", "PATTERN": "PATTern"}

TRIGGER_SLOPES = ["RISING", "FALLING", "EITHER"]
TRIGGER_SLOPE_SCPI = {"RISING": "POSitive", "FALLING": "NEGative", "EITHER": "EITHer"}

TRIGGER_COUPLINGS = ["DC", "AC", "LF REJECT", "HF REJECT"]
TRIGGER_COUPLING_SCPI = {"DC": "DC", "AC": "AC", "LF REJECT": "LFReject", "HF REJECT": "HFReject"}

TRIGGER_MODES = ["AUTO", "NORMAL"]
TRIGGER_MODE_SCPI = {"AUTO": "AUTO", "NORMAL": "NORMal"}

# ──────────────────────────────────────────────────────────────────────────────
# Acquisition state machine
# ──────────────────────────────────────────────────────────────────────────────
class AcquisitionState(Enum):
    RUNNING = auto()   # Continuous acquisition
    STOPPED = auto()   # No acquisition, display last waveform
    SINGLE = auto()    # Acquire one waveform, then STOPPED


# ──────────────────────────────────────────────────────────────────────────────
# Data structures
# ──────────────────────────────────────────────────────────────────────────────
@dataclass
class TriggerSettings:
    source: str = "CH1"        # CH1-4, EXT, LINE
    mode: str = "EDGE"         # EDGE, GLITCH, PATTERN
    sweep: str = "AUTO"        # AUTO, NORMAL
    edge_slope: str = "RISING" # RISING, FALLING, EITHER
    edge_level: float = 0.0    # Volts
    coupling: str = "DC"       # DC, AC, LF REJECT, HF REJECT


@dataclass
class ChannelSettings:
    number:      int   = 1
    enabled:     bool  = False
    label:       str   = ""
    scale:       float = 1.0        # V/div
    offset:      float = 0.0        # V
    coupling:    str   = "DC"
    impedance:   str   = "ONEMEG"
    bwlimit:     bool  = False
    probe_ratio: float = 1.0
    units:       str   = "VOLT"
    invert:      bool  = False


@dataclass
class AcquisitionSettings:
    mode:          str   = "NORMAL"
    sample_rate:   float = 1e6
    depth:         int   = 1000
    time_scale:    float = 1e-3     # s/div  (10 divs across screen)
    time_offset:   float = 0.0      # s
    time_range:    float = 10e-3    # s  (10 × time_scale)


@dataclass
class ScopeSettings:
    channels:    dict[int, ChannelSettings] = field(default_factory=dict)
    acquisition: AcquisitionSettings       = field(default_factory=AcquisitionSettings)
    trigger:     TriggerSettings           = field(default_factory=TriggerSettings)
    num_channels: int                      = 4
    model:       str                       = ""
    serial:      str                       = ""


@dataclass
class WaveformData:
    channel:    int
    time:       np.ndarray
    voltage:    np.ndarray
    timestamp:  float = field(default_factory=time.time)


# ──────────────────────────────────────────────────────────────────────────────
# Control thread  –  reads/writes scope settings
# ──────────────────────────────────────────────────────────────────────────────
class ControlThread(threading.Thread):
    """Dedicated thread for SCPI settings commands and periodic polling."""

    def __init__(self, resource_string: str, settings_ready: threading.Event):
        super().__init__(name="ControlThread", daemon=True)
        self.resource_string = resource_string
        self.settings_ready  = settings_ready
        self.settings        = ScopeSettings()
        self._cmd_queue: queue.Queue[tuple[str, Optional[queue.Queue]]] = queue.Queue()
        self._stop_event = threading.Event()
        self.instrument: Optional[pyvisa.resources.Resource] = None
        self._lock = threading.Lock()

        # Dedup pending ATOMIC commands: keyed by set_cmd, only latest value is sent
        self._pending_atomic: dict[str, tuple] = {}
        self._pending_atomic_lock = threading.Lock()

        # Polling and change notification
        self._last_poll_time = 0.0
        self._change_callbacks: list = []
        self._run_state = "RUN"  # Track scope run state: RUN, STOP, SING

    # ── public API ─────────────────────────────────────────────────────────────
    def send_command(self, scpi: str) -> None:
        """Fire-and-forget write."""
        self._cmd_queue.put((scpi, None))

    def query(self, scpi: str, timeout: float = 3.0) -> str:
        """Blocking query; returns response string."""
        resp_q: queue.Queue[str] = queue.Queue()
        self._cmd_queue.put((scpi + "?", resp_q))
        try:
            return resp_q.get(timeout=timeout)
        except queue.Empty:
            return ""

    def send_and_verify(self, set_cmd: str, query_cmd: str, timeout: float = 3.0) -> str:
        """Send command, wait for completion, then query to verify.

        This is an ATOMIC operation - all three steps are processed together
        without polling interruption. Rapid calls with the same set_cmd are
        deduplicated: only the latest value is sent.

        Args:
            set_cmd: Command to send (e.g., ":TIMebase:SCALe 1e-3")
            query_cmd: Query to verify (e.g., ":TIMebase:SCALe")

        Returns:
            The actual value from the query response.
        """
        resp_q: queue.Queue[str] = queue.Queue()
        with self._pending_atomic_lock:
            old = self._pending_atomic.get(set_cmd)
            if old is not None:
                # Unblock the superseded waiter immediately with empty response
                old[2].put("")
            self._pending_atomic[set_cmd] = (set_cmd, query_cmd, resp_q)
        try:
            return resp_q.get(timeout=timeout)
        except queue.Empty:
            return ""

    def do_autoscale(self, timeout: float = 15.0) -> bool:
        """Perform autoscale and refresh settings atomically.

        This blocks until autoscale completes and settings are refreshed.
        Returns True on success.
        """
        resp_q: queue.Queue[str] = queue.Queue()
        # Format: ("AUTOSCALE", resp_q)
        self._cmd_queue.put(("AUTOSCALE", resp_q))
        try:
            result = resp_q.get(timeout=timeout)
            return result == "OK"
        except queue.Empty:
            print("[CTRL] Autoscale timeout")
            return False

    def add_change_callback(self, callback) -> None:
        """Register a callback to be notified when scope settings change.

        Callback signature: callback(change_type: str, data: dict)
        change_type can be: 'run_state', 'timebase', 'trigger', 'channel'
        """
        self._change_callbacks.append(callback)

    def _notify_change(self, change_type: str, data: dict) -> None:
        """Notify all registered callbacks of a settings change."""
        for cb in self._change_callbacks:
            try:
                cb(change_type, data)
            except Exception:
                pass

    def stop(self) -> None:
        self._stop_event.set()

    # ── thread body ────────────────────────────────────────────────────────────
    def run(self) -> None:
        rm = pyvisa.ResourceManager()
        _reconnect_count = 0
        _MAX_RECONNECTS  = 3
        _first_connect   = True

        try:
            while not self._stop_event.is_set():
                # --- connect / reconnect ---
                try:
                    if self.instrument is not None:
                        try: self.instrument.close()
                        except Exception: pass
                    self.instrument = rm.open_resource(self.resource_string)
                    self.instrument.timeout = 10_000
                    self.instrument.write_termination = "\n"
                    self.instrument.read_termination  = "\n"
                    print(f"[CTRL] {'Connected' if _first_connect else 'Reconnected'}: {self.resource_string}")
                    if _first_connect:
                        self._read_all_settings()
                        self.settings_ready.set()
                        _first_connect = False
                    else:
                        self._notify_change("connection", {"state": "connected"})
                    _reconnect_count = 0
                except Exception as e:
                    print(f"[CTRL] Connection failed: {e}")
                    self.settings_ready.set()
                    return

                # --- command dispatch loop ---
                try:
                    while not self._stop_event.is_set():
                        # Drain dedup dict: flush latest pending ATOMIC commands into queue
                        with self._pending_atomic_lock:
                            _batch = list(self._pending_atomic.values())
                            self._pending_atomic.clear()
                        for (_sc, _qc, _rq) in _batch:
                            self._cmd_queue.put(("ATOMIC", _sc, _qc, _rq))

                        # Process any pending commands (non-blocking check)
                        try:
                            cmd_item = self._cmd_queue.get(timeout=0.05)
                            with self._lock:
                                try:
                                    if isinstance(cmd_item, tuple) and len(cmd_item) == 2 and cmd_item[0] == "AUTOSCALE":
                                        _, resp_q = cmd_item
                                        self._do_autoscale_atomic(resp_q)
                                    elif isinstance(cmd_item, tuple) and len(cmd_item) == 4 and cmd_item[0] == "ATOMIC":
                                        _, set_cmd, query_cmd, resp_q = cmd_item
                                        response = self.instrument.query(f"{set_cmd};{query_cmd}?")
                                        resp_q.put(response.strip())
                                    else:
                                        scpi, resp_q = cmd_item
                                        if resp_q is not None:
                                            response = self.instrument.query(scpi)
                                            resp_q.put(response.strip())
                                        else:
                                            self.instrument.write(scpi)
                                except pyvisa.errors.VisaIOError:
                                    raise
                                except Exception as e:
                                    cmd_str = cmd_item[1] if isinstance(cmd_item, tuple) and len(cmd_item) >= 2 else str(cmd_item)
                                    print(f"[CTRL] Command error '{cmd_str}': {e}")
                                    if isinstance(cmd_item, tuple):
                                        if len(cmd_item) == 2 and cmd_item[0] == "AUTOSCALE":
                                            cmd_item[1].put("ERROR")
                                        elif len(cmd_item) == 4:
                                            cmd_item[3].put("")
                                        elif len(cmd_item) == 2 and cmd_item[1] is not None:
                                            cmd_item[1].put("")
                        except queue.Empty:
                            pass

                        # Periodic polling (only when queue is idle)
                        now = time.time()
                        if now - self._last_poll_time >= CONTROL_POLL_INTERVAL:
                            if self._cmd_queue.empty():
                                self._last_poll_time = now
                                self._poll_scope_state()

                except pyvisa.errors.VisaIOError as e:
                    _reconnect_count += 1
                    print(f"[CTRL] VISA IO error (attempt {_reconnect_count}/{_MAX_RECONNECTS}): {e}")
                    self._notify_change("connection", {"state": "disconnected"})
                    if _reconnect_count > _MAX_RECONNECTS:
                        print("[CTRL] Max reconnects reached, stopping.")
                        return
                    time.sleep(2.0)
                    # Loop back to reconnect

        finally:
            if self.instrument:
                try: self.instrument.close()
                except Exception: pass
            rm.close()
            print("[CTRL] Disconnected.")

    def _poll_scope_state(self) -> None:
        """Poll ESR to detect front panel activity and errors.

        Only polls *ESR? - when User Request (bit 6) is detected,
        triggers a full settings refresh.
        """
        with self._lock:
            try:
                self._poll_esr()
            except Exception as e:
                print(f"[CTRL] Poll error: {e}")

    def _poll_esr(self) -> None:
        """Poll Event Status Register and handle events."""
        try:
            esr_raw = self.instrument.query("*ESR?").strip()
            if not esr_raw:
                return

            esr = int(esr_raw)

            # Notify UI of ESR value for display
            self._notify_change("esr", {"value": esr})

            # Check for errors (bits 2-5)
            error_bits = esr & 0x3C
            if error_bits:
                self._read_error_queue()

            # Check for front panel activity (bit 6 - User Request)
            if esr & 0x40:
                print("[CTRL] Front panel activity detected - refreshing settings and Waveforms")
                self._poll_all_settings(force_notify=True)

        except Exception as e:
            print(f"[CTRL] ESR poll error: {e}")

    def _read_error_queue(self) -> None:
        """Read all errors from the error queue and notify UI."""
        errors = []
        max_errors = 20

        for _ in range(max_errors):
            try:
                err = self.instrument.query(":SYSTem:ERRor?").strip()
                if not err or err.startswith("0,") or err.startswith("+0,"):
                    break
                errors.append(err)
                print(f"[CTRL] Error: {err}")
            except Exception:
                break

        if errors:
            self._notify_change("errors", {"errors": errors})

    def _poll_all_settings(self, force_notify: bool = False) -> None:
        """Poll all settings after front panel activity detected.

        Args:
            force_notify: If True, always notify UI of all settings regardless
                          of whether they changed. Use after autoscale to ensure
                          UI is fully synced with scope.
        """
        # Single stacked query for all core settings
        query = (
            ":RSTate?;"
            ":TIMebase:SCALe?;"
            ":TIMebase:POSition?;"
            ":CHANnel1:DISPlay?;:CHANnel1:SCALe?;:CHANnel1:COUPling?;"
            ":CHANnel2:DISPlay?;:CHANnel2:SCALe?;:CHANnel2:COUPling?;"
            ":CHANnel3:DISPlay?;:CHANnel3:SCALe?;:CHANnel3:COUPling?;"
            ":CHANnel4:DISPlay?;:CHANnel4:SCALe?;:CHANnel4:COUPling?;"
            ":TRIGger:EDGE:SOURce?;:TRIGger:EDGE:SLOPe?;:TRIGger:EDGE:LEVel?;"
            ":TRIGger:SWEep?;:TRIGger:COUPling?"
        )
        try:
            response = self.instrument.query(query).strip()
            parts = response.split(";")
            if len(parts) < 20:
                print(f"[CTRL] Settings poll: expected 20 parts, got {len(parts)}")
                return

            # Parse responses
            idx = 0

            # Run state
            rstate = parts[idx].strip().upper()
            idx += 1
            if force_notify or rstate != self._run_state:
                old_state = self._run_state
                self._run_state = rstate
                self._notify_change("run_state", {"state": rstate, "old_state": old_state})

            # Timebase scale
            timebase = float(parts[idx].strip())
            idx += 1
            if force_notify or abs(timebase - self.settings.acquisition.time_scale) > 1e-12:
                self.settings.acquisition.time_scale = timebase
                self.settings.acquisition.time_range = timebase * 10
                self._notify_change("timebase", {"scale": timebase, "range": timebase * 10})

            # Timebase position (delay)
            delay = float(parts[idx].strip())
            idx += 1
            if force_notify or abs(delay - self.settings.acquisition.time_offset) > 1e-12:
                self.settings.acquisition.time_offset = delay
                self._notify_change("delay", {"offset": delay})

            # Channels (display, scale, coupling for each)
            for ch in range(1, 5):
                cs = self.settings.channels.get(ch)
                if not cs:
                    idx += 3
                    continue

                disp_raw = parts[idx].strip()
                idx += 1
                enabled = disp_raw in ("1", "ON")

                scale_raw = parts[idx].strip()
                idx += 1
                scale = float(scale_raw)

                coupling_raw = parts[idx].strip().upper()
                idx += 1

                # Always update local state
                changed = force_notify
                changes: dict = {"channel": ch}

                if force_notify or enabled != cs.enabled:
                    cs.enabled = enabled
                    changes["enabled"] = enabled
                    changed = True

                if force_notify or abs(scale - cs.scale) > 1e-12:
                    cs.scale = scale
                    changes["scale"] = scale
                    changed = True

                if force_notify or coupling_raw != cs.coupling.upper():
                    cs.coupling = coupling_raw
                    changes["coupling"] = coupling_raw
                    changed = True

                if changed:
                    self._notify_change("channel", changes)

            # Trigger settings
            trig_source = parts[idx].strip()
            idx += 1
            trig_slope = parts[idx].strip().upper()
            idx += 1
            trig_level = float(parts[idx].strip())
            idx += 1
            trig_sweep = parts[idx].strip().upper()
            idx += 1
            trig_coupling = parts[idx].strip().upper()
            idx += 1

            trig = self.settings.trigger
            trig_changes: dict = {}

            # Map SCPI source to display name
            src_map = {"CHAN1": "CH1", "CHAN2": "CH2", "CHAN3": "CH3", "CHAN4": "CH4",
                       "CHANNEL1": "CH1", "CHANNEL2": "CH2", "CHANNEL3": "CH3", "CHANNEL4": "CH4",
                       "EXT": "EXT", "LINE": "LINE"}
            src_display = src_map.get(trig_source.upper(), trig_source)

            # Map SCPI slope to display name
            slope_map = {"POS": "RISING", "POSITIVE": "RISING",
                         "NEG": "FALLING", "NEGATIVE": "FALLING",
                         "EITH": "EITHER", "EITHER": "EITHER"}
            slope_display = slope_map.get(trig_slope, trig_slope)

            # Map SCPI sweep to display name
            sweep_map = {"AUTO": "AUTO", "NORM": "NORMAL", "NORMAL": "NORMAL"}
            sweep_display = sweep_map.get(trig_sweep, trig_sweep)

            # Map SCPI coupling to display name
            coup_map = {"DC": "DC", "AC": "AC", "LFR": "LF REJECT", "LFREJECT": "LF REJECT",
                        "HFR": "HF REJECT", "HFREJECT": "HF REJECT"}
            coup_display = coup_map.get(trig_coupling, trig_coupling)

            trig_changed = force_notify
            if force_notify or src_display != trig.source:
                trig.source = src_display
                trig_changes["source"] = src_display
                trig_changed = True

            if force_notify or slope_display != trig.edge_slope:
                trig.edge_slope = slope_display
                trig_changes["slope"] = slope_display
                trig_changed = True

            if force_notify or abs(trig_level - trig.edge_level) > 1e-6:
                trig.edge_level = trig_level
                trig_changes["level"] = trig_level
                trig_changed = True

            if force_notify or sweep_display != trig.sweep:
                trig.sweep = sweep_display
                trig_changes["sweep"] = sweep_display
                trig_changed = True

            if force_notify or coup_display != trig.coupling:
                trig.coupling = coup_display
                trig_changes["coupling"] = coup_display
                trig_changed = True

            if trig_changed:
                self._notify_change("trigger", trig_changes)

        except Exception as e:
            print(f"[CTRL] Settings poll error: {e}")

    # ── settings readers ───────────────────────────────────────────────────────
    def _q(self, cmd: str) -> str:
        """Internal synchronous query (called only from run() at startup)."""
        try:
            return self.instrument.query(cmd).strip()
        except Exception as e:
            print(f"[CTRL] Query error '{cmd}': {e}")
            return ""

    def _w(self, cmd: str) -> None:
        try:
            self.instrument.write(cmd)
        except Exception as e:
            print(f"[CTRL] Write error '{cmd}': {e}")

    def _read_all_settings(self) -> None:
        print("[CTRL] Reading scope settings …")

        # identity
        idn = self._q("*IDN?").split(",")
        if len(idn) >= 4:
            self.settings.model  = idn[1].strip()
            self.settings.serial = idn[2].strip()
        print(f"[CTRL] Model: {self.settings.model}  Serial: {self.settings.serial}")

        # Read initial run state (so first poll doesn't see a false "change")
        rstate = self._q(":RSTate?").upper()
        self._run_state = rstate if rstate in ("RUN", "STOP", "SING") else "STOP"
        print(f"[CTRL] Initial run state: {self._run_state}")

        # acquisition
        self._read_acquisition()

        # channels
        for ch in range(1, self.settings.num_channels + 1):
            self._read_channel(ch)

        # trigger
        self._read_trigger()

        print("[CTRL] Settings loaded.")

    def _read_acquisition(self) -> None:
        acq = self.settings.acquisition
        acq.mode       = self._q(":ACQuire:MODE?")
        acq.time_scale = float(self._q(":TIMebase:SCALe?") or 1e-3)
        acq.time_offset= float(self._q(":TIMebase:POSition?") or 0.0)
        acq.time_range = float(self._q(":TIMebase:RANGe?") or acq.time_scale * 10)
        sr_raw         = self._q(":ACQuire:SRATe?")
        acq.sample_rate= float(sr_raw) if sr_raw else 1e6
        depth_raw      = self._q(":ACQuire:POINts?")
        acq.depth      = int(float(depth_raw)) if depth_raw else 1000
        print(f"[CTRL] Timebase: {acq.time_scale*1e3:.3f} ms/div  "
              f"SR: {acq.sample_rate/1e6:.1f} MSa/s  Depth: {acq.depth}")

    def _read_channel(self, ch: int) -> None:
        cs = ChannelSettings(number=ch)

        disp_raw = self._q(f":CHANnel{ch}:DISPlay?")
        cs.enabled = disp_raw.strip() in ("1", "ON")

        cs.scale       = float(self._q(f":CHANnel{ch}:SCALe?")    or 1.0)
        cs.offset      = float(self._q(f":CHANnel{ch}:OFFSet?")   or 0.0)
        cs.coupling    = self._q(f":CHANnel{ch}:COUPling?")        or "DC"
        cs.impedance   = self._q(f":CHANnel{ch}:IMPedance?")       or "ONEMEG"
        cs.invert      = self._q(f":CHANnel{ch}:INVert?")          in ("1","ON")
        cs.probe_ratio = float(self._q(f":CHANnel{ch}:PROBe?")     or 1.0)
        cs.units       = self._q(f":CHANnel{ch}:UNITs?")           or "VOLT"

        # label
        lbl_raw = self._q(f":CHANnel{ch}:LABel?")
        cs.label = lbl_raw.strip('"').strip() if lbl_raw else f"CH{ch}"
        if not cs.label:
            cs.label = f"CH{ch}"

        bw_raw = self._q(f":CHANnel{ch}:BWLimit?")
        cs.bwlimit = bw_raw.strip() in ("1", "ON")

        self.settings.channels[ch] = cs
        state = "ON" if cs.enabled else "off"
        print(f"[CTRL] CH{ch} [{state}]  label='{cs.label}'  "
              f"{cs.scale} V/div  offset={cs.offset} V  {cs.coupling}")

    def _read_trigger(self) -> None:
        """Read trigger settings from scope."""
        trig = self.settings.trigger

        # Read trigger source
        src_raw = self._q(":TRIGger:EDGE:SOURce?").upper()
        # Map SCPI response back to our display names
        src_map = {"CHAN1": "CH1", "CHAN2": "CH2", "CHAN3": "CH3", "CHAN4": "CH4",
                   "CHANNEL1": "CH1", "CHANNEL2": "CH2", "CHANNEL3": "CH3", "CHANNEL4": "CH4",
                   "EXT": "EXT", "EXTERNAL": "EXT", "LINE": "LINE"}
        trig.source = src_map.get(src_raw, "CH1")

        # Read trigger mode (EDGE, GLITCH, etc.)
        mode_raw = self._q(":TRIGger:MODE?").upper()
        mode_map = {"EDGE": "EDGE", "GLIT": "GLITCH", "GLITCH": "GLITCH",
                    "PATT": "PATTERN", "PATTERN": "PATTERN"}
        trig.mode = mode_map.get(mode_raw, "EDGE")

        # Read trigger sweep (AUTO/NORMAL)
        sweep_raw = self._q(":TRIGger:SWEep?").upper()
        sweep_map = {"AUTO": "AUTO", "NORM": "NORMAL", "NORMAL": "NORMAL"}
        trig.sweep = sweep_map.get(sweep_raw, "AUTO")

        # Read edge slope
        slope_raw = self._q(":TRIGger:EDGE:SLOPe?").upper()
        slope_map = {"POS": "RISING", "POSITIVE": "RISING",
                     "NEG": "FALLING", "NEGATIVE": "FALLING",
                     "EITH": "EITHER", "EITHER": "EITHER"}
        trig.edge_slope = slope_map.get(slope_raw, "RISING")

        # Read edge level
        level_raw = self._q(":TRIGger:EDGE:LEVel?")
        trig.edge_level = float(level_raw) if level_raw else 0.0

        # Read coupling
        coup_raw = self._q(":TRIGger:COUPling?").upper()
        coup_map = {"DC": "DC", "AC": "AC", "LFR": "LF REJECT", "LFREJECT": "LF REJECT",
                    "HFR": "HF REJECT", "HFREJECT": "HF REJECT"}
        trig.coupling = coup_map.get(coup_raw, "DC")

        print(f"[CTRL] Trigger: {trig.source} {trig.mode} {trig.edge_slope} "
              f"level={trig.edge_level:.3f}V sweep={trig.sweep} coupling={trig.coupling}")

    def _do_autoscale_atomic(self, resp_q: queue.Queue) -> None:
        """Perform autoscale atomically and refresh settings.

        This is called from the command dispatch loop with the lock held.
        """
        try:
            print("[CTRL] Autoscale: sending command...")
            # Stack *OPC? so we block until the scope finishes autoscaling,
            # without a fixed sleep.
            self.instrument.query(":AUToscale;*OPC?")
            print("[CTRL] Autoscale: complete, checking run state...")

            rstate = self.instrument.query(":RSTate?").strip().upper()
            if rstate:
                old_state = self._run_state
                self._run_state = rstate
                print(f"[CTRL] Autoscale: run state = {rstate} (was {old_state})")
                # Always notify to ensure UI and data thread are in sync
                self._notify_change("run_state", {"state": rstate, "old_state": old_state})

            print("[CTRL] Autoscale: reading all settings...")
            # Re-read all settings synchronously (we have the lock)
            #self._read_all_settings()
            # Force-notify UI of all settings to ensure full sync
            self._poll_all_settings(force_notify=True)
            print("[CTRL] Autoscale: complete")
            resp_q.put("OK")
        except Exception as e:
            print(f"[CTRL] Autoscale error: {e}")
            resp_q.put("ERROR")

    def refresh_settings(self) -> None:
        """Queue a full settings re-read (non-blocking)."""
        threading.Thread(target=self._read_all_settings, daemon=True).start()


# ──────────────────────────────────────────────────────────────────────────────
# Data thread  –  streams waveforms as fast as possible
# ──────────────────────────────────────────────────────────────────────────────
class DataThread(threading.Thread):
    """Dedicated thread for waveform acquisition via HiSLIP."""

    def __init__(self,
                 resource_string: str,
                 data_queue:       queue.Queue,
                 settings:         ScopeSettings,
                 settings_ready:   threading.Event,
                 ctrl_thread:      "ControlThread",
                 target_fps:       float = 10.0):
        super().__init__(name="DataThread", daemon=True)
        self.resource_string = resource_string
        self.data_queue      = data_queue
        self.settings        = settings
        self.settings_ready  = settings_ready
        self.ctrl_thread     = ctrl_thread  # Reference to get initial run state
        self.target_fps      = target_fps
        self._stop_event     = threading.Event()
        self.instrument: Optional[pyvisa.resources.Resource] = None

        # Acquisition state machine - will be set from scope's actual state at startup
        self._state = AcquisitionState.STOPPED  # Default, will be updated
        self._state_lock = threading.Lock()
        self._run_event = threading.Event()
        # Don't set _run_event yet - will be set based on scope's actual state

        # Lock for instrument access (prevents concurrent commands)
        self._instrument_lock = threading.Lock()

        # Flag to request MAX points acquisition after stop
        self._pending_max_acquisition = False

        # Pending state change requests (processed by main loop)
        self._pending_run = False
        self._pending_stop = False
        self._pending_single = False

        # Callbacks for state change notifications (called from data thread)
        self._state_callbacks: list = []

        # Callbacks for channel settings changes (scale/offset from preamble)
        self._settings_callbacks: list = []

        # Streaming data save callback
        self._stream_callback = None

    def add_state_callback(self, callback) -> None:
        """Register a callback to be notified when acquisition state changes."""
        self._state_callbacks.append(callback)

    def add_settings_callback(self, callback) -> None:
        """Register a callback for channel settings extracted from preamble.

        Callback signature: callback(change_type: str, data: dict)
        change_type: 'channel'
        data: {'channel': int, 'scale': float, 'offset': float}
        """
        self._settings_callbacks.append(callback)

    def _notify_state_change(self) -> None:
        """Notify all registered callbacks of state change."""
        for cb in self._state_callbacks:
            try:
                cb(self._state)
            except Exception:
                pass

    def _notify_settings_change(self, change_type: str, data: dict) -> None:
        """Notify all registered callbacks of settings change."""
        for cb in self._settings_callbacks:
            try:
                cb(change_type, data)
            except Exception:
                pass

    def update_points_for_state(self) -> None:
        """Update waveform points based on current acquisition state.

        Call this when state changes externally (e.g., scope button pressed).
        """
        with self._state_lock:
            current_state = self._state
            if current_state == AcquisitionState.STOPPED:
                # Request MAX acquisition
                self._pending_max_acquisition = True
                self._run_event.set()  # Wake up loop
            elif current_state == AcquisitionState.RUNNING:
                # Will be handled by main loop resuming streaming
                pass

    def set_stream_callback(self, callback) -> None:
        """Set callback for streaming data (called with each waveform during RUN).

        Callback signature: callback(waveform: WaveformData)
        """
        self._stream_callback = callback

    @property
    def state(self) -> AcquisitionState:
        with self._state_lock:
            return self._state

    def set_running(self) -> None:
        """Request transition to continuous RUNNING mode.

        Sets a flag that the main loop will process to send :RUN command.
        """
        with self._state_lock:
            self._pending_run = True
            self._pending_stop = False
            self._pending_single = False
            self._run_event.set()  # Wake up loop

    def set_stopped(self) -> None:
        """Request transition to STOPPED mode with MAX resolution.

        Sets a flag that the main loop will process to send :STOP command.
        """
        with self._state_lock:
            self._pending_stop = True
            self._pending_run = False
            self._pending_single = False
            self._run_event.set()  # Wake up loop

    def set_single(self) -> None:
        """Request single acquisition.

        Sets a flag that the main loop will process to send :SINGle command.
        """
        with self._state_lock:
            self._pending_single = True
            self._pending_run = False
            self._pending_stop = False
            self._run_event.set()  # Wake up loop

    def stop(self) -> None:
        self._stop_event.set()
        self._run_event.set()  # Unblock waiting thread for clean shutdown

    def run(self) -> None:
        # wait for control thread to finish reading settings
        self.settings_ready.wait(timeout=15.0)

        rm = pyvisa.ResourceManager()
        _reconnect_count = 0
        _MAX_RECONNECTS  = 3
        _first_connect   = True

        try:
            while not self._stop_event.is_set():
                # --- connect / reconnect ---
                try:
                    if self.instrument is not None:
                        try: self.instrument.close()
                        except Exception: pass
                    self.instrument = rm.open_resource(self.resource_string)
                    self.instrument.timeout = 15_000
                    self.instrument.write_termination = "\n"
                    self.instrument.read_termination  = "\n"
                    print(f"[DATA] {'Connected' if _first_connect else 'Reconnected'}: {self.resource_string}")
                    self._configure_waveform_transfer()
                    _first_connect = False
                    _reconnect_count = 0
                except Exception as e:
                    print(f"[DATA] Connection failed: {e}")
                    return

                # --- acquisition loop ---
                try:
                    with self._state_lock:
                        last_state = self._state
                    while not self._stop_event.is_set():
                        self._run_event.wait(timeout=0.1)
                        if self._stop_event.is_set():
                            break

                        with self._state_lock:
                            do_run = self._pending_run
                            do_stop = self._pending_stop
                            do_single = self._pending_single
                            do_max_acquisition = self._pending_max_acquisition
                            self._pending_run = False
                            self._pending_stop = False
                            self._pending_single = False
                            self._pending_max_acquisition = False

                        if do_run:
                            self._execute_run()
                            last_state = self._state
                            continue

                        if do_stop:
                            self._execute_stop()
                            last_state = self._state
                            continue

                        if do_single:
                            self._execute_single()
                            last_state = self._state
                            continue

                        if do_max_acquisition:
                            self._do_max_acquisition()
                            with self._state_lock:
                                self._run_event.clear()
                            last_state = AcquisitionState.STOPPED
                            continue

                        with self._state_lock:
                            current_state = self._state

                        if current_state == AcquisitionState.STOPPED:
                            last_state = AcquisitionState.STOPPED
                            continue

                        if last_state == AcquisitionState.STOPPED and current_state == AcquisitionState.RUNNING:
                            self._resume_streaming()

                        last_state = current_state
                        self._acquire_all_channels()

                        with self._state_lock:
                            if self._state == AcquisitionState.SINGLE:
                                self._state = AcquisitionState.STOPPED
                                self._do_max_acquisition()
                                self._run_event.clear()
                                last_state = AcquisitionState.STOPPED
                                threading.Thread(target=self._notify_state_change, daemon=True).start()

                except pyvisa.errors.VisaIOError as e:
                    _reconnect_count += 1
                    print(f"[DATA] VISA IO error (attempt {_reconnect_count}/{_MAX_RECONNECTS}): {e}")
                    self._notify_settings_change("connection", {"state": "disconnected"})
                    if _reconnect_count > _MAX_RECONNECTS:
                        print("[DATA] Max reconnects reached, stopping.")
                        return
                    time.sleep(2.0)
                    # Loop back to reconnect

        finally:
            if self.instrument:
                try: self.instrument.close()
                except Exception: pass
            rm.close()
            print("[DATA] Disconnected.")

    def _w(self, cmd: str) -> None:
        self.instrument.write(cmd)

    def _q(self, cmd: str) -> str:
        try:
            return self.instrument.query(cmd).strip()
        except Exception:
            return ""

    def _do_max_acquisition(self) -> None:
        """Set MAX points and acquire full resolution waveform.

        Note: Scope should already be stopped by set_stopped() before this is called.
        """
        try:
            actual_mode   = self._q(":WAVeform:POINts:MODE RAW;:WAVeform:POINts:MODE?")
            print(f"[DATA] Points mode set to RAW, actual: {actual_mode}")
            actual_points = self._q(":WAVeform:POINts MAX;:WAVeform:POINts?")
            print(f"[DATA] MAX points requested, actual: {actual_points}")

            # Acquire full resolution data
            self._acquire_all_channels()
            print(f"[DATA] MAX resolution waveform acquired ({actual_points} points)")
        except Exception as e:
            print(f"[DATA] MAX acquisition error: {e}")

    def _resume_streaming(self) -> None:
        """Resume streaming mode with reduced points.

        Note: Scope should already be running by set_running() before this is called.
        """
        try:
            actual_points = self._q(
                f":WAVeform:POINts:MODE NORMal;:WAVeform:POINts {STREAMING_POINTS};:WAVeform:POINts?"
            )
            print(f"[DATA] Streaming: NORMal mode, {actual_points} points")
        except Exception as e:
            print(f"[DATA] Resume streaming error: {e}")

    def _execute_run(self) -> None:
        """Send :RUN command and verify scope accepted it."""
        try:
            actual_state = self._q(
                f":WAVeform:POINts:MODE NORMal;:WAVeform:POINts {STREAMING_POINTS};:RUN;:RSTate?"
            ).upper()
            print(f"[DATA] RUN sent, scope state: {actual_state}")

            if actual_state == "RUN":
                with self._state_lock:
                    self._state = AcquisitionState.RUNNING
                    self._pending_max_acquisition = False
                self._notify_state_change()
            else:
                print(f"[DATA] WARNING: RUN not accepted, scope is {actual_state}")
        except Exception as e:
            print(f"[DATA] RUN error: {e}")

    def _execute_stop(self) -> None:
        """Send :STOP command, verify, then do MAX acquisition."""
        try:
            actual_state = self._q(":STOP;:RSTate?").upper()
            print(f"[DATA] STOP sent, scope state: {actual_state}")

            if actual_state == "STOP":
                with self._state_lock:
                    self._state = AcquisitionState.STOPPED
                self._notify_state_change()

                # Now do MAX acquisition
                self._do_max_acquisition()

                with self._state_lock:
                    self._run_event.clear()
            else:
                print(f"[DATA] WARNING: STOP not accepted, scope is {actual_state}")
        except Exception as e:
            print(f"[DATA] STOP error: {e}")

    def _execute_single(self) -> None:
        """Send :SINGle command and verify scope accepted it."""
        try:
            actual_state = self._q(":SINGle;:RSTate?").upper()
            print(f"[DATA] SINGLE sent, scope state: {actual_state}")

            # SINGLE may report as "SING" or transition to "STOP" quickly
            if actual_state in ("SING", "STOP", "RUN"):
                with self._state_lock:
                    self._state = AcquisitionState.SINGLE
                self._notify_state_change()
            else:
                print(f"[DATA] WARNING: SINGLE not accepted, scope is {actual_state}")
        except Exception as e:
            print(f"[DATA] SINGLE error: {e}")

    def _configure_waveform_transfer(self) -> None:
        """Set up waveform transfer based on scope's current state."""
        self._w(":WAVeform:FORMat WORD")        # 16-bit signed integers
        self._w(":WAVeform:BYTeorder LSBFirst") # little-endian
        self._w(":WAVeform:UNSigned 0")         # signed

        # Get the actual run state from scope (via control thread)
        initial_run_state = self.ctrl_thread._run_state
        print(f"[DATA] Scope initial state: {initial_run_state}")

        # Report enabled channels
        enabled = [ch for ch, cs in self.settings.channels.items() if cs.enabled]
        print(f"[DATA] Enabled channels: {enabled if enabled else 'NONE - enable a channel!'}")

        # Initialize based on scope's actual state
        if initial_run_state == "RUN":
            # Scope is running - configure for streaming
            self._w(":WAVeform:POINts:MODE NORMal")
            self._w(f":WAVeform:POINts {STREAMING_POINTS}")
            with self._state_lock:
                self._state = AcquisitionState.RUNNING
                self._run_event.set()
            print(f"[DATA] Streaming mode configured ({STREAMING_POINTS} points)")
        else:
            # Scope is stopped or single - configure for MAX points and read initial data
            with self._state_lock:
                self._state = AcquisitionState.STOPPED
                self._run_event.clear()
            print(f"[DATA] Scope is stopped - reading MAX resolution waveform")
            self._do_max_acquisition()

        # Notify UI of initial state
        self._notify_state_change()

    def _acquire_all_channels(self) -> None:
        enabled_channels = [
            ch for ch, cs in self.settings.channels.items() if cs.enabled
        ]
        if not enabled_channels:
            time.sleep(0.1)
            return

        # NO :DIGitize - just read current display buffer (non-blocking)
        for ch in enabled_channels:
            self._w(f":WAVeform:SOURce CHANnel{ch}")

            # preamble → scaling factors
            pre_raw = self._q(":WAVeform:PREamble?")
            if not pre_raw:
                continue
            pre = [float(x) for x in pre_raw.split(",")]
            # preamble fields: fmt, typ, pts, cnt, x_inc, x_org, x_ref, y_inc, y_org, y_ref
            x_inc, x_org, x_ref = pre[4], pre[5], pre[6]
            y_inc, y_org, y_ref = pre[7], pre[8], pre[9]
            n_pts = int(pre[2])

            # Extract channel scale and offset from preamble
            # For WORD format (16-bit signed): full range = 8 divs = y_inc * 65536
            # So: scale (V/div) = y_inc * 8192
            preamble_scale = y_inc * 8192.0
            preamble_offset = y_org  # voltage at center of screen

            # Update settings and notify if changed
            cs = self.settings.channels.get(ch)
            if cs:
                changes = {}
                # Use 1% tolerance for scale comparison (preamble rounding)
                if abs(preamble_scale - cs.scale) / max(cs.scale, 1e-9) > 0.01:
                    cs.scale = preamble_scale
                    changes["scale"] = preamble_scale
                if abs(preamble_offset - cs.offset) > 0.001:
                    cs.offset = preamble_offset
                    changes["offset"] = preamble_offset
                if changes:
                    changes["channel"] = ch
                    self._notify_settings_change("channel", changes)

            # raw binary data
            try:
                raw = self.instrument.query_binary_values(
                    ":WAVeform:DATA?",
                    datatype="h",       # signed 16-bit
                    is_big_endian=False,
                    container=np.array,
                )
            except Exception as e:
                print(f"[DATA] CH{ch} read error: {e}")
                continue

            if raw is None or len(raw) == 0:
                continue

            # convert to physical units
            n = min(len(raw), n_pts)
            time_axis = (np.arange(n) - x_ref) * x_inc + x_org
            voltage   = (raw[:n].astype(np.float64) - y_ref) * y_inc + y_org

            wf = WaveformData(channel=ch, time=time_axis, voltage=voltage)

            # Call stream callback if set (for streaming save)
            if self._stream_callback:
                try:
                    self._stream_callback(wf)
                except Exception:
                    pass

            # drop oldest frame if queue full (non-blocking, keep fresh data)
            if self.data_queue.full():
                try:
                    self.data_queue.get_nowait()
                except queue.Empty:
                    pass
            self.data_queue.put_nowait(wf)


# ──────────────────────────────────────────────────────────────────────────────
# Live Plot (embedded in ScopeWindow)
# ──────────────────────────────────────────────────────────────────────────────
class LivePlot:
    """Matplotlib plot with pre-created axes for all 4 channels; dynamic visibility."""

    XDIVS = 10      # horizontal divisions on a Keysight scope
    YDIVS = 8       # vertical divisions

    def __init__(self, settings: ScopeSettings, data_queue: queue.Queue,
                 fig: plt.Figure):
        self.settings   = settings
        self.data_queue = data_queue
        self.fig        = fig
        self._waveforms: dict[int, WaveformData] = {}

        # Track which channels are visible
        self._visible_channels: set[int] = set()
        for ch, cs in settings.channels.items():
            if cs.enabled:
                self._visible_channels.add(ch)
        if not self._visible_channels:
            self._visible_channels = {1}  # Default to CH1 if none enabled

        # Combined mode flag (False = split view, True = combined view)
        self._combined_mode: bool = False

        # Twin axes and lines for combined multi-Y-axis mode
        self._combined_twin_axes: dict[int, plt.Axes] = {}
        self._combined_lines: dict[int, plt.Line2D] = {}

        # Autoscale and manual limits
        self._autoscale: bool = True
        self._manual_x_limits: tuple[float, float] | None = None
        self._manual_y_limits: tuple[float, float] | None = None

        # Cached display unit label per channel
        self._display_units: dict[int, str] = {}

        # Frame-rate cap: monotonic timestamp of last actual draw (30 fps max)
        self._last_draw_time: float = 0.0

        # Zoom select (rectangle selector)
        self._zoom_selector: RectangleSelector | None = None
        self._zoom_select_active: bool = False

        # Pre-create axes for all 4 channels
        self.axes: dict[int, plt.Axes] = {}
        self.lines: dict[int, plt.Line2D] = {}

        for ch in range(1, 5):
            cs    = settings.channels.get(ch, ChannelSettings(number=ch))
            color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")

            # Create subplot (will be repositioned by _redistribute_axes)
            ax = self.fig.add_subplot(4, 1, ch)
            label = cs.label if cs.label else f"CH{ch}"

            _, unit_label = self._display_unit(cs)
            self._display_units[ch] = unit_label

            line, = ax.plot([], [], color=color, linewidth=0.9, aa=True)
            ax.set_ylabel(f"{label}({unit_label})", color=color,
                          fontsize=8, labelpad=4)
            ax.yaxis.label.set_color(color)
            ax.tick_params(axis="y", labelsize=7, colors=color)
            ax.tick_params(axis="x", labelsize=7)
            ax.grid(True, which="both", alpha=0.4)
            ax.minorticks_on()
            ax.set_facecolor("#0D0D0D")
            for spine in ax.spines.values():
                spine.set_edgecolor("#2A2A2A")

            self.axes[ch]  = ax
            self.lines[ch] = line

        # Initial layout based on enabled channels
        self._redistribute_axes()

        acq = settings.acquisition
        self._format_time_axis(acq.time_range)

    def set_channel_visible(self, ch: int, visible: bool) -> None:
        """Toggle visibility of a channel's axis."""
        if visible:
            self._visible_channels.add(ch)
        else:
            self._visible_channels.discard(ch)
            # Clear the line data when hiding
            if ch in self.lines:
                self.lines[ch].set_data([], [])
        self._redistribute_axes()

    def set_channel_label(self, ch: int, label: str) -> None:
        """Update channel label on the plot."""
        if ch in self.axes:
            cs = self.settings.channels.get(ch, ChannelSettings(number=ch))
            color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
            _, unit_label = self._display_unit(cs)
            self._display_units[ch] = unit_label
            self.axes[ch].set_ylabel(f"{label}({unit_label})", color=color,
                                      fontsize=8, labelpad=4)

    def set_combined_mode(self, combined: bool) -> None:
        """Switch between combined (single axis) and split (per-channel axes) view."""
        self._combined_mode = combined
        self._redistribute_axes()

    def set_autoscale(self, enabled: bool) -> None:
        """Enable or disable autoscaling of axes."""
        self._autoscale = enabled
        if enabled:
            self._manual_x_limits = None
            self._manual_y_limits = None

    def set_x_limits(self, x_min: float, x_max: float) -> None:
        """Set manual X-axis limits."""
        self._manual_x_limits = (x_min, x_max)
        for ax in self.axes.values():
            if ax.get_visible():
                ax.set_xlim(x_min, x_max)
        self.fig.canvas.draw_idle()

    def set_y_limits(self, y_min: float, y_max: float) -> None:
        """Set manual Y-axis limits."""
        self._manual_y_limits = (y_min, y_max)
        if self._combined_mode:
            for ax in self._combined_twin_axes.values():
                ax.set_ylim(y_min, y_max)
        else:
            for ax in self.axes.values():
                if ax.get_visible():
                    ax.set_ylim(y_min, y_max)
        self.fig.canvas.draw_idle()

    def zoom(self, axis: str, factor: float) -> None:
        """Zoom on specified axis by factor (< 1 = zoom in, > 1 = zoom out)."""
        visible = sorted(self._visible_channels)
        if not visible:
            return

        ref_ax = self.axes[visible[0]]

        if axis == 'x':
            x_min, x_max = ref_ax.get_xlim()
            center = (x_min + x_max) / 2
            half_range = (x_max - x_min) / 2 * factor
            new_min, new_max = center - half_range, center + half_range
            self._manual_x_limits = (new_min, new_max)
            # In combined mode twinx share X with host; just set on host
            ref_ax.set_xlim(new_min, new_max)
            if not self._combined_mode:
                for ch in visible[1:]:
                    self.axes[ch].set_xlim(new_min, new_max)
        elif axis == 'y':
            self._autoscale = False
            if self._combined_mode:
                for ax in self._combined_twin_axes.values():
                    y_min, y_max = ax.get_ylim()
                    ctr = (y_min + y_max) / 2
                    hr  = (y_max - y_min) / 2 * factor
                    ax.set_ylim(ctr - hr, ctr + hr)
            else:
                y_min, y_max = ref_ax.get_ylim()
                center = (y_min + y_max) / 2
                half_range = (y_max - y_min) / 2 * factor
                new_min, new_max = center - half_range, center + half_range
                self._manual_y_limits = (new_min, new_max)
                for ax in self.axes.values():
                    if ax.get_visible():
                        ax.set_ylim(new_min, new_max)

        self.fig.canvas.draw_idle()

    def pan(self, axis: str, fraction: float) -> None:
        """Pan on specified axis by fraction of current range."""
        visible = sorted(self._visible_channels)
        if not visible:
            return

        ref_ax = self.axes[visible[0]]

        if axis == 'x':
            x_min, x_max = ref_ax.get_xlim()
            shift = (x_max - x_min) * fraction
            new_min, new_max = x_min + shift, x_max + shift
            self._manual_x_limits = (new_min, new_max)
            ref_ax.set_xlim(new_min, new_max)
            if not self._combined_mode:
                for ch in visible[1:]:
                    self.axes[ch].set_xlim(new_min, new_max)
        elif axis == 'y':
            self._autoscale = False
            if self._combined_mode:
                for ax in self._combined_twin_axes.values():
                    y_min, y_max = ax.get_ylim()
                    shift = (y_max - y_min) * fraction
                    ax.set_ylim(y_min + shift, y_max + shift)
            else:
                y_min, y_max = ref_ax.get_ylim()
                shift = (y_max - y_min) * fraction
                new_min, new_max = y_min + shift, y_max + shift
                self._manual_y_limits = (new_min, new_max)
                for ax in self.axes.values():
                    if ax.get_visible():
                        ax.set_ylim(new_min, new_max)

        self.fig.canvas.draw_idle()

    def reset_view(self) -> None:
        """Reset view to autoscale mode."""
        self._autoscale = True
        self._manual_x_limits = None
        self._manual_y_limits = None
        # The next update() call will restore autoscale behavior

    def enable_zoom_select(self) -> None:
        """Enable zoom select mode with rectangle selector."""
        if self._zoom_select_active:
            return

        visible = sorted(self._visible_channels)
        if not visible:
            return

        # Use first visible axis for the selector
        ax = self.axes[visible[0]]

        def on_select(eclick, erelease):
            """Called when rectangle selection is complete."""
            x1, y1 = eclick.xdata, eclick.ydata
            x2, y2 = erelease.xdata, erelease.ydata
            if x1 is None or x2 is None:
                return

            # Set the new limits
            x_min, x_max = min(x1, x2), max(x1, x2)
            y_min, y_max = min(y1, y2), max(y1, y2)

            # Only zoom if selection is meaningful
            if x_max - x_min > 0 and y_max - y_min > 0:
                self._autoscale = False
                self._manual_x_limits = (x_min, x_max)
                self._manual_y_limits = (y_min, y_max)
                for a in self.axes.values():
                    if a.get_visible():
                        a.set_xlim(x_min, x_max)
                        a.set_ylim(y_min, y_max)
                self.fig.canvas.draw_idle()

        self._zoom_selector = RectangleSelector(
            ax, on_select,
            useblit=True,
            button=[1],  # Left mouse button only
            minspanx=5, minspany=5,
            spancoords='pixels',
            interactive=True,
            props=dict(facecolor='cyan', edgecolor='white', alpha=0.3, linewidth=1)
        )
        self._zoom_select_active = True

    def disable_zoom_select(self) -> None:
        """Disable zoom select mode."""
        if self._zoom_selector:
            self._zoom_selector.set_active(False)
            self._zoom_selector = None
        self._zoom_select_active = False
        self.fig.canvas.draw_idle()

    def _redistribute_axes(self) -> None:
        """Recalculate subplot positions to fill space with visible channels."""
        visible = sorted(self._visible_channels)
        n = len(visible)

        # Hide all axes first
        for ch, ax in self.axes.items():
            ax.set_visible(False)

        if n == 0:
            self.fig.canvas.draw_idle()
            return

        # Calculate positions for visible axes
        top = 0.93
        bottom = 0.07
        left = 0.08
        right = 0.98
        hspace = 0.08

        if self._combined_mode:
            # Remove any existing twin axes from a previous combined layout
            for twin_ax in self._combined_twin_axes.values():
                try:
                    twin_ax.remove()
                except Exception:
                    pass
            self._combined_twin_axes.clear()
            self._combined_lines.clear()

            if not visible:
                self.fig.canvas.draw_idle()
                return

            first_ch = visible[0]
            n_vis = len(visible)

            # Channel i=0 spine sits at the plot's left edge (same as normal
            # split-mode margin). Only extra axes (i>0) need additional space.
            left_adj = left + (n_vis - 1) * 0.01
            total_height = top - bottom

            # ── host axis: background, grid, x-axis only — no Y spine or data ──
            host_ax = self.axes[first_ch]
            host_ax.set_visible(True)
            host_ax.set_position([left_adj, bottom, right - left_adj, total_height])
            host_ax.set_facecolor("#0D0D0D")
            host_ax.tick_params(axis='y', left=False, labelleft=False, right=False)
            host_ax.tick_params(axis='x', labelsize=7, labelbottom=True)
            for spine in host_ax.spines.values():
                spine.set_visible(False)
            host_ax.spines['bottom'].set_visible(True)
            host_ax.spines['bottom'].set_edgecolor("#2A2A2A")
            acq = self.settings.acquisition
            host_ax.set_xlabel(self._time_label(acq.time_range),
                               color="#888888", fontsize=8)
            host_ax.set_ylabel("")

            # Clear original split-mode line data so they don't ghost on the host
            for line in self.lines.values():
                line.set_data([], [])

            # twinx() uses the SubplotSpec original position, not set_position().
            # Snap each twin to host's current bbox after creation.
            host_pos = host_ax.get_position()

            # ── one twinx per visible channel, all on the left ────────────────
            for i, ch in enumerate(visible):
                twin_ax = host_ax.twinx()
                twin_ax.set_position(host_pos)

                cs    = self.settings.channels.get(ch, ChannelSettings(number=ch))
                color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
                label = cs.label if cs.label else f"CH{ch}"
                _, unit_ch = self._display_unit(cs)
                self._display_units[ch] = unit_ch

                twin_ax.yaxis.set_label_position('left')
                twin_ax.yaxis.set_ticks_position('left')
                twin_ax.spines['left'].set_position(('outward', i * 30))
                twin_ax.spines['left'].set_edgecolor(color)
                twin_ax.spines['left'].set_visible(True)
                for s in ('right', 'top', 'bottom'):
                    twin_ax.spines[s].set_visible(False)

                twin_ax.set_ylabel("")
                twin_ax.tick_params(axis='y', labelsize=7, colors=color,
                                    left=True, labelleft=True, right=False, labelright=False)
                twin_ax.set_facecolor('none')
                twin_ax.patch.set_visible(False)
                twin_ax.grid(False)

                line, = twin_ax.plot([], [], color=color, linewidth=0.9, aa=True)
                self._combined_twin_axes[ch] = twin_ax
                self._combined_lines[ch] = line

            # Build legend on the host axis using each channel's line and unit
            if hasattr(self, '_legend') and self._legend:
                try:
                    self._legend.remove()
                except Exception:
                    pass
            handles, labels_leg = [], []
            for ch in visible:
                if ch not in self._combined_lines:
                    continue
                cs  = self.settings.channels.get(ch, ChannelSettings(number=ch))
                lbl = cs.label if cs.label else f"CH{ch}"
                _, unit_ch = self._display_unit(cs)
                handles.append(self._combined_lines[ch])
                labels_leg.append(f"{lbl}({unit_ch})")
            self._legend = host_ax.legend(
                handles, labels_leg,
                loc='upper right', fontsize=7,
                facecolor='#1a1a1a', edgecolor='#444444', framealpha=0.85,
            )
            for text, ch in zip(self._legend.get_texts(), visible):
                text.set_color(KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF"))

            # Hide all other split axes
            for ch in range(1, 5):
                if ch != first_ch:
                    self.axes[ch].set_visible(False)
        else:
            # Split mode: remove any twin axes left from combined mode
            for twin_ax in self._combined_twin_axes.values():
                try:
                    twin_ax.remove()
                except Exception:
                    pass
            self._combined_twin_axes.clear()
            self._combined_lines.clear()

            if hasattr(self, '_legend') and self._legend:
                try:
                    self._legend.remove()
                except Exception:
                    pass
                self._legend = None

            # Restore left spine colors on all split axes
            for ch, ax in self.axes.items():
                color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
                ax.spines['left'].set_edgecolor(color)
                ax.tick_params(axis='y', colors=color)

            total_height = top - bottom
            ax_height = (total_height - hspace * (n - 1)) / n

            for idx, ch in enumerate(visible):
                ax = self.axes[ch]
                ax.set_visible(True)

                ax_top = top - idx * (ax_height + hspace)
                ax_bottom = ax_top - ax_height
                ax.set_position([left, ax_bottom, right - left, ax_height])

                ax.set_facecolor("#0D0D0D")
                for spine in ax.spines.values():
                    spine.set_visible(True)
                    spine.set_edgecolor("#2A2A2A")

                cs = self.settings.channels.get(ch, ChannelSettings(number=ch))
                color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
                label = cs.label if cs.label else f"CH{ch}"
                _, unit_label = self._display_unit(cs)
                self._display_units[ch] = unit_label
                ax.set_ylabel(f"{label}({unit_label})", color=color,
                              fontsize=8, labelpad=4)
                ax.spines['left'].set_edgecolor(color)
                ax.tick_params(axis='y', labelsize=7, colors=color, labelleft=True)
                ax.tick_params(labelbottom=(idx == n - 1))

                if idx == n - 1:
                    acq = self.settings.acquisition
                    ax.set_xlabel(self._time_label(acq.time_range),
                                 color="#888888", fontsize=8)
                else:
                    ax.set_xlabel("")

        self.fig.canvas.draw_idle()

    # ── helpers ───────────────────────────────────────────────────────────────
    @staticmethod
    def _display_unit(cs: ChannelSettings) -> tuple[float, str]:
        """Return (scale_factor, unit_label) for a channel's V/div or A/div.

        Picks an SI prefix so Y-axis ticks read in mV/mA rather than raw V/A:
          5  mV/div → (1e3, "mV")   1 V/div → (1, "V")   50 mA/div → (1e3, "mA")
        """
        sym = {"VOLT": "V", "AMP": "A"}.get(cs.units.upper(), cs.units)
        s = cs.scale
        if s < 1e-3:
            return 1e6, f"μ{sym}"
        elif s < 1.0:
            return 1e3, f"m{sym}"
        else:
            return 1.0, sym

    @staticmethod
    def _time_label(total_s: float) -> str:
        if total_s < 1e-6:
            return "Time (ns)"
        if total_s < 1e-3:
            return "Time (μs)"
        if total_s < 1.0:
            return "Time (ms)"
        return "Time (s)"

    @staticmethod
    def _time_scale(total_s: float) -> float:
        if total_s < 1e-6:
            return 1e9
        if total_s < 1e-3:
            return 1e6
        if total_s < 1.0:
            return 1e3
        return 1.0

    def _format_time_axis(self, x_range: float) -> None:
        scale = self._time_scale(x_range)
        for ax in self.axes.values():
            ax.set_xlim(0, x_range * scale)

    def update_timebase(self) -> None:
        """Update time axis after timebase change."""
        acq = self.settings.acquisition
        self._format_time_axis(acq.time_range)
        # Update x-axis label on visible bottom axis
        visible = sorted(self._visible_channels)
        if visible:
            self.axes[visible[-1]].set_xlabel(
                self._time_label(acq.time_range), color="#888888", fontsize=8
            )

    # ── animation callback ────────────────────────────────────────────────────
    def update(self, _frame=None):
        """Update plot with latest waveform data. Called by animation or manually."""
        # drain queue, keep only most recent per channel
        new_data = False
        try:
            while True:
                wf = self.data_queue.get_nowait()
                self._waveforms[wf.channel] = wf
                new_data = True
        except queue.Empty:
            pass

        # Cap draw rate at 30 fps; skip if no new data and <33ms since last draw
        now = time.monotonic()
        if not new_data and (now - self._last_draw_time) < 0.033:
            return []
        self._last_draw_time = now

        changed = []
        acq     = self.settings.acquisition
        scale   = self._time_scale(acq.time_range)

        if self._combined_mode:
            # Each channel has its own independent Y scale and unit.
            vis = sorted(self._visible_channels)
            if not vis:
                return changed
            first_ch = vis[0]
            host_ax  = self.axes[first_ch]
            t_ref    = None

            for ch, wf in self._waveforms.items():
                if ch not in self._visible_channels or ch not in self._combined_twin_axes:
                    continue
                ax   = self._combined_twin_axes[ch]
                line = self._combined_lines[ch]
                cs   = self.settings.channels.get(ch, ChannelSettings(number=ch))
                sf, unit_label = self._display_unit(cs)

                # Track unit changes; legend will be rebuilt below if anything changed
                if self._display_units.get(ch) != unit_label:
                    self._display_units[ch] = unit_label

                t_scaled = wf.time * scale
                if ch == first_ch:
                    t_ref = t_scaled
                line.set_data(t_scaled, wf.voltage * sf)

                if self._autoscale:
                    half_range = (self.YDIVS / 2) * cs.scale * sf
                    y_ctr      = cs.offset * sf
                    ax.set_ylim(y_ctr - half_range * 1.05, y_ctr + half_range * 1.05)
                changed.append(line)

            if self._autoscale and t_ref is not None:
                host_ax.set_xlim(t_ref[0], t_ref[-1])
            elif self._manual_x_limits:
                host_ax.set_xlim(*self._manual_x_limits)

            # Rebuild legend if any channel's unit label changed this frame
            legend_labels = [
                f"{(self.settings.channels.get(ch, ChannelSettings(number=ch)).label or f'CH{ch}')}({self._display_units.get(ch, '')})"
                for ch in vis if ch in self._combined_lines
            ]
            existing = [t.get_text() for t in self._legend.get_texts()] if self._legend else []
            if legend_labels != existing:
                if self._legend:
                    try:
                        self._legend.remove()
                    except Exception:
                        pass
                handles = [self._combined_lines[ch] for ch in vis if ch in self._combined_lines]
                self._legend = host_ax.legend(
                    handles, legend_labels,
                    loc='upper right', fontsize=7,
                    facecolor='#1a1a1a', edgecolor='#444444', framealpha=0.85,
                )
                for text, ch in zip(self._legend.get_texts(), vis):
                    text.set_color(KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF"))
        else:
            # Split mode: each channel uses its own display unit and Y range
            for ch, wf in self._waveforms.items():
                if ch not in self.lines or ch not in self._visible_channels:
                    continue
                ax   = self.axes[ch]
                line = self.lines[ch]
                cs   = self.settings.channels.get(ch, ChannelSettings(number=ch))
                sf, unit_label = self._display_unit(cs)

                # Refresh Y label when SI prefix changes
                if self._display_units.get(ch) != unit_label:
                    self._display_units[ch] = unit_label
                    color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
                    lbl   = cs.label if cs.label else f"CH{ch}"
                    ax.set_ylabel(f"{lbl}({unit_label})", color=color,
                                  fontsize=8, labelpad=4)

                t_scaled = wf.time * scale
                line.set_data(t_scaled, wf.voltage * sf)

                if self._autoscale:
                    half_range = (self.YDIVS / 2) * cs.scale * sf
                    y_ctr      = cs.offset * sf
                    ax.set_ylim(y_ctr - half_range * 1.05, y_ctr + half_range * 1.05)
                    ax.set_xlim(t_scaled[0], t_scaled[-1])
                else:
                    if self._manual_y_limits:
                        ax.set_ylim(*self._manual_y_limits)
                    if self._manual_x_limits:
                        ax.set_xlim(*self._manual_x_limits)
                changed.append(line)

        return changed


# ──────────────────────────────────────────────────────────────────────────────
# Collapsible Frame Widget
# ──────────────────────────────────────────────────────────────────────────────
class CollapsibleFrame(ttk.Frame):
    """A frame that can be collapsed/expanded by clicking on its header."""

    def __init__(self, parent, title: str, collapsed: bool = True, **kwargs):
        super().__init__(parent, **kwargs)

        self._collapsed = collapsed
        self._title = title

        # Header frame with toggle button
        self.header = ttk.Frame(self)
        self.header.pack(fill="x")

        # Toggle indicator and title
        self._indicator = "▶" if collapsed else "▼"
        self.toggle_btn = ttk.Label(
            self.header,
            text=f"{self._indicator} {title}",
            font=("Consolas", 9, "bold"),
            foreground="#00BFFF",
            cursor="hand2"
        )
        self.toggle_btn.pack(side="left", padx=5, pady=3)
        self.toggle_btn.bind("<Button-1>", self._toggle)

        # Content frame (hidden when collapsed)
        self.content = ttk.Frame(self)
        if not collapsed:
            self.content.pack(fill="x", padx=5, pady=(0, 5))

    def _toggle(self, event=None) -> None:
        """Toggle collapsed/expanded state."""
        self._collapsed = not self._collapsed
        self._indicator = "▶" if self._collapsed else "▼"
        self.toggle_btn.configure(text=f"{self._indicator} {self._title}")

        if self._collapsed:
            self.content.pack_forget()
        else:
            self.content.pack(fill="x", padx=5, pady=(0, 5))

    def expand(self) -> None:
        """Expand the frame."""
        if self._collapsed:
            self._toggle()

    def collapse(self) -> None:
        """Collapse the frame."""
        if not self._collapsed:
            self._toggle()


# ──────────────────────────────────────────────────────────────────────────────
# Single-Window Scope Interface
# ──────────────────────────────────────────────────────────────────────────────
class ScopeWindow:
    """Single Tk window with embedded matplotlib plot and control panel."""

    CONTROL_WIDTH = 280  # Fixed width for control panel

    def __init__(self, ctrl: ControlThread, data_thread: DataThread,
                 settings: ScopeSettings, data_queue: queue.Queue):
        self.ctrl = ctrl
        self.data_thread = data_thread
        self.settings = settings
        self.data_queue = data_queue

        # Create main Tk window
        self.root = tk.Tk()
        self.root.title("Keysight MSO-X 3104T Live Oscilloscope")
        self.root.configure(bg="#1a1a1a")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # Set minimum window size
        self.root.minsize(1000, 600)

        # Start in fullscreen mode (press Escape to exit fullscreen)
        self.root.attributes("-fullscreen", True)
        self.root.bind("<Escape>", lambda e: self.root.attributes("-fullscreen", False))

        # Configure dark theme
        self._setup_styles()

        # Create main layout: plot (left) + controls (right)
        self._create_layout()

        # Animation timer ID
        self._anim_id = None
        self._running = True

        # Register for state change callbacks
        self.data_thread.add_state_callback(self._on_state_change)

        # Register for control thread polling callbacks (scope button changes)
        self.ctrl.add_change_callback(self._on_scope_change)

        # Register for data thread settings callbacks (scale/offset from preamble)
        self.data_thread.add_settings_callback(self._on_scope_change)

    def _setup_styles(self) -> None:
        """Configure ttk dark theme styles."""
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", background="#1a1a1a", foreground="#cccccc",
                        fieldbackground="#2a2a2a", font=("Consolas", 9))
        style.configure("TFrame", background="#1a1a1a")
        style.configure("TLabel", background="#1a1a1a", foreground="#cccccc")
        style.configure("TLabelframe", background="#1a1a1a", foreground="#00BFFF")
        style.configure("TLabelframe.Label", background="#1a1a1a", foreground="#00BFFF",
                        font=("Consolas", 9, "bold"))
        style.configure("TButton", background="#333333", foreground="#cccccc", padding=4)
        style.map("TButton", background=[("active", "#444444"), ("pressed", "#555555")])
        style.configure("TCheckbutton", background="#1a1a1a", foreground="#cccccc")
        style.map("TCheckbutton", background=[("active", "#1a1a1a")])

        # Combobox styling - match Entry widget appearance
        style.configure("TCombobox",
                        fieldbackground="#2a2a2a",
                        background="#2a2a2a",
                        foreground="#cccccc",
                        arrowcolor="#cccccc",
                        selectbackground="#444444",
                        selectforeground="#ffffff")
        style.map("TCombobox",
                  fieldbackground=[("readonly", "#2a2a2a"), ("disabled", "#1a1a1a")],
                  foreground=[("readonly", "#cccccc"), ("disabled", "#666666")],
                  background=[("readonly", "#2a2a2a")])

        # Configure the dropdown listbox colors (requires option_add)
        self.root.option_add("*TCombobox*Listbox.background", "#2a2a2a")
        self.root.option_add("*TCombobox*Listbox.foreground", "#cccccc")
        self.root.option_add("*TCombobox*Listbox.selectBackground", "#444444")
        self.root.option_add("*TCombobox*Listbox.selectForeground", "#ffffff")

        # Entry styling
        style.configure("TEntry", fieldbackground="#2a2a2a", foreground="#cccccc")

        style.configure("TScale", background="#1a1a1a", troughcolor="#2a2a2a")

        # Custom button styles for Run/Stop
        style.configure("Run.TButton", background="#004400", foreground="#00ff00", padding=8)
        style.map("Run.TButton", background=[("active", "#006600"), ("pressed", "#008800")])
        style.configure("Stop.TButton", background="#440000", foreground="#ff4444", padding=8)
        style.map("Stop.TButton", background=[("active", "#660000"), ("pressed", "#880000")])
        style.configure("Single.TButton", background="#444400", foreground="#ffff00", padding=8)
        style.map("Single.TButton", background=[("active", "#666600"), ("pressed", "#888800")])

    def _create_layout(self) -> None:
        """Create the main layout with plot and controls."""
        # Main container
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill="both", expand=True)

        # Left: Plot area
        self.plot_frame = ttk.Frame(main_frame)
        self.plot_frame.pack(side="left", fill="both", expand=True)

        # Right: Control panel (fixed width)
        self.control_frame = ttk.Frame(main_frame, width=self.CONTROL_WIDTH)
        self.control_frame.pack(side="right", fill="y")
        self.control_frame.pack_propagate(False)

        # Create matplotlib figure
        self._create_plot()

        # Create control panel widgets
        self._create_controls()

    def _create_plot(self) -> None:
        """Create embedded matplotlib figure with FigureCanvasTkAgg."""
        matplotlib.rcParams.update({
            "figure.facecolor": "#0A0A0A",
            "axes.facecolor":   "#111111",
            "axes.edgecolor":   "#333333",
            "grid.color":       "#222222",
            "text.color":       "#CCCCCC",
            "xtick.color":      "#888888",
            "ytick.color":      "#888888",
            "font.family":      "monospace",
        })

        self.fig = plt.Figure(figsize=(10, 6), facecolor="#0A0A0A")

        # Create LivePlot with the figure
        self.live_plot = LivePlot(self.settings, self.data_queue, self.fig)

        # Embed in Tk
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.plot_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def _typing_active(self) -> bool:
        """Return True if keyboard focus is on a writable text widget."""
        w = self.root.focus_get()
        if isinstance(w, ttk.Combobox):
            return str(w.cget("state")) != "readonly"
        return isinstance(w, (tk.Entry, tk.Text))

    def _kb(self, fn) -> callable:
        """Wrap a hotkey callback to be a no-op when a text widget has focus."""
        return lambda e: None if self._typing_active() else fn()

    def _create_controls(self) -> None:
        """Create the control panel widgets."""
        # Scrollable frame for controls
        # Create dark-themed scrollbar using ttk style
        style = ttk.Style()
        style.configure("Dark.Vertical.TScrollbar",
                        background="#2a2a2a",
                        troughcolor="#1a1a1a",
                        arrowcolor="#666666",
                        bordercolor="#1a1a1a",
                        lightcolor="#1a1a1a",
                        darkcolor="#1a1a1a")
        style.map("Dark.Vertical.TScrollbar",
                  background=[("active", "#3a3a3a"), ("pressed", "#444444")])

        self._scrollbar = ttk.Scrollbar(self.control_frame, orient="vertical",
                                         style="Dark.Vertical.TScrollbar")
        self._scrollbar.pack(side="right", fill="y")

        self._ctrl_canvas = tk.Canvas(self.control_frame, bg="#1a1a1a", highlightthickness=0,
                                       yscrollcommand=self._scrollbar.set)
        self._ctrl_canvas.pack(side="left", fill="both", expand=True)

        self._scrollbar.configure(command=self._ctrl_canvas.yview)

        self.controls_inner = ttk.Frame(self._ctrl_canvas)

        # Update scroll region when content changes
        self.controls_inner.bind(
            "<Configure>",
            lambda e: self._ctrl_canvas.configure(scrollregion=self._ctrl_canvas.bbox("all"))
        )

        # Create window and bind width to canvas
        self._ctrl_canvas_window = self._ctrl_canvas.create_window((0, 0), window=self.controls_inner, anchor="nw")

        # Bind canvas width to inner frame width
        self._ctrl_canvas.bind("<Configure>", self._on_canvas_configure)

        # Enable mousewheel scrolling (works on Windows/Linux, not macOS trackpad)
        self.root.bind_all("<MouseWheel>", self._on_mousewheel)  # Windows/Mac mouse
        self.root.bind_all("<Button-4>", self._on_mousewheel)    # Linux scroll up
        self.root.bind_all("<Button-5>", self._on_mousewheel)    # Linux scroll down

        # Page Up/Down for scrolling the control panel
        self._ctrl_canvas.configure(takefocus=True)
        self._ctrl_canvas.bind("<Prior>", lambda e: self._ctrl_canvas.yview_scroll(-5, "units"))  # Page Up
        self._ctrl_canvas.bind("<Next>", lambda e: self._ctrl_canvas.yview_scroll(5, "units"))    # Page Down

        # Click on canvas to focus it (enables keyboard scrolling)
        self._ctrl_canvas.bind("<Button-1>", lambda e: self._ctrl_canvas.focus_set())

        # Arrow keys for zoom/pan — guarded so they don't fire while typing
        self.root.bind_all("<Left>",        self._kb(lambda: self._zoom_plot('x', 1.25)))
        self.root.bind_all("<Right>",       self._kb(lambda: self._zoom_plot('x', 0.8)))
        self.root.bind_all("<Up>",          self._kb(lambda: self._zoom_plot('y', 0.8)))
        self.root.bind_all("<Down>",        self._kb(lambda: self._zoom_plot('y', 1.25)))
        self.root.bind_all("<Shift-Left>",  self._kb(lambda: self._pan_plot('x', 0.1)))
        self.root.bind_all("<Shift-Right>", self._kb(lambda: self._pan_plot('x', -0.1)))
        self.root.bind_all("<Shift-Up>",    self._kb(lambda: self._pan_plot('y', -0.1)))
        self.root.bind_all("<Shift-Down>",  self._kb(lambda: self._pan_plot('y', 0.1)))
        self.root.bind_all("r",             self._kb(self._reset_plot_view))
        self.root.bind_all("v",             self._kb(self._toggle_plot_mode))
        self.root.bind_all("<space>",       self._kb(self._toggle_run_stop))
        self.root.bind_all("z",             self._kb(self._toggle_zoom_select))
        self.root.bind_all("s",             self._kb(self._single))
        self.root.bind_all("a",             self._kb(self._autoscale))
        self.root.bind_all("1",             self._kb(lambda: self._toggle_ch_section(1)))
        self.root.bind_all("2",             self._kb(lambda: self._toggle_ch_section(2)))
        self.root.bind_all("3",             self._kb(lambda: self._toggle_ch_section(3)))
        self.root.bind_all("4",             self._kb(lambda: self._toggle_ch_section(4)))
        self.root.bind_all("!",             self._kb(lambda: self._toggle_ch_enable(1)))
        self.root.bind_all("@",             self._kb(lambda: self._toggle_ch_enable(2)))
        self.root.bind_all("#",             self._kb(lambda: self._toggle_ch_enable(3)))
        self.root.bind_all("$",             self._kb(lambda: self._toggle_ch_enable(4)))

        # Build control sections in order:
        # Acquisition, Horizontal (collapsible, starts expanded)
        # Channels (collapsible, starts expanded)
        # Trigger, Measure, Plotting, Waveform, Tools, Files (collapsible, start collapsed)

        self._create_acquisition_controls()
        self._create_horizontal_controls()
        self._create_channel_controls()
        self._create_trigger_controls()
        self._create_measure_controls()
        self._create_plotting_controls()
        self._create_waveform_controls()
        self._create_tools_controls()
        self._create_files_controls()

        # Force scroll region update after all controls are created
        self.root.after(100, self._update_scroll_region)

    def _update_scroll_region(self) -> None:
        """Update the scroll region after controls are fully laid out."""
        self.controls_inner.update_idletasks()
        self._ctrl_canvas.configure(scrollregion=self._ctrl_canvas.bbox("all"))

    def _create_acquisition_controls(self) -> None:
        """Create ACQUISITION section with Run/Stop, Single, and Autoscale buttons."""
        self._acquisition_frame = CollapsibleFrame(
            self.controls_inner, "ACQUISITION", collapsed=False  # Starts expanded
        )
        self._acquisition_frame.pack(fill="x", padx=5, pady=2)
        frame = self._acquisition_frame.content

        # Button row - use grid for even spacing
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill="x", pady=2)
        btn_row.columnconfigure(0, weight=1)
        btn_row.columnconfigure(1, weight=1)

        # Determine initial state from control thread (read from scope at startup)
        initial_run_state = self.ctrl._run_state
        is_running = initial_run_state == "RUN"
        self._acq_state = tk.StringVar(value="RUNNING" if is_running else "STOPPED")

        # RUN/STOP button - text and color indicate current state
        self.run_stop_btn = ttk.Button(
            btn_row, text="RUNNING" if is_running else "STOPPED",
            style="Run.TButton" if is_running else "Stop.TButton",
            command=self._toggle_run_stop
        )
        self.run_stop_btn.grid(row=0, column=0, padx=2, pady=2, sticky="ew")

        self.single_btn = ttk.Button(btn_row, text="SINGLE",
                                     style="Single.TButton", command=self._single)
        self.single_btn.grid(row=0, column=1, padx=2, pady=2, sticky="ew")

        # Autoscale button (moved from HORIZONTAL section)
        row2 = ttk.Frame(frame)
        row2.pack(fill="x", pady=(8, 2))

        self._autoscale_btn = ttk.Button(row2, text="AUTOSCALE", command=self._autoscale)
        self._autoscale_btn.pack(fill="x", padx=2)

    def _create_channel_controls(self) -> None:
        """Create CHANNELS section with collapsible per-channel controls."""
        self._channels_frame = CollapsibleFrame(
            self.controls_inner, "CHANNELS", collapsed=False  # Starts expanded
        )
        self._channels_frame.pack(fill="x", padx=5, pady=2)

        self._ch_vars: dict[int, dict] = {}
        self._ch_frames: dict[int, CollapsibleFrame] = {}

        for ch in range(1, 5):
            self._create_channel_section(self._channels_frame.content, ch)

    def _create_channel_section(self, parent: ttk.Frame, ch: int) -> None:
        """Create collapsible section for a single channel with all settings."""
        cs = self.settings.channels.get(ch, ChannelSettings(number=ch))
        color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")

        # Create collapsible frame for this channel
        ch_frame = CollapsibleFrame(parent, f"CH{ch}", collapsed=True)
        ch_frame.pack(fill="x", pady=1)
        self._ch_frames[ch] = ch_frame

        # Update header color to match channel color
        ch_frame.toggle_btn.configure(foreground=color)

        frame = ch_frame.content

        # Row 1: Enable checkbox with color dot
        row1 = ttk.Frame(frame)
        row1.pack(fill="x", pady=2)
        enable_var = tk.BooleanVar(value=cs.enabled)
        chk = ttk.Checkbutton(row1, text="Enable",
                              variable=enable_var,
                              command=lambda c=ch, v=enable_var: self._toggle_channel(c, v))
        chk.pack(side="left")
        dot = ttk.Label(row1, text="●", foreground=color, font=("Consolas", 12))
        dot.pack(side="left", padx=(5, 0))

        # Row 2: Scale
        row2 = ttk.Frame(frame)
        row2.pack(fill="x", pady=2)
        ttk.Label(row2, text="Scale:", width=8).pack(side="left")
        scale_str = self._volts_to_scale_str(cs.scale)
        scale_var = tk.StringVar(value=scale_str)
        scale_cb = ttk.Combobox(row2, textvariable=scale_var,
                                values=SCALE_OPTIONS, width=8, state="readonly")
        scale_cb.pack(side="left", padx=2)
        scale_cb.bind("<<ComboboxSelected>>",
                      lambda _e, c=ch, v=scale_var: self._set_scale(c, v))

        # Row 3: Coupling
        row3 = ttk.Frame(frame)
        row3.pack(fill="x", pady=2)
        ttk.Label(row3, text="Coupling:", width=8).pack(side="left")
        coupling_var = tk.StringVar(value=cs.coupling.upper())
        coupling_cb = ttk.Combobox(row3, textvariable=coupling_var,
                                   values=["AC", "DC"], width=8, state="readonly")
        coupling_cb.pack(side="left", padx=2)
        coupling_cb.bind("<<ComboboxSelected>>",
                         lambda _e, c=ch, v=coupling_var: self._set_coupling(c, v))

        # Row 4: Offset (editable)
        row4 = ttk.Frame(frame)
        row4.pack(fill="x", pady=2)
        ttk.Label(row4, text="Offset:", width=8).pack(side="left")
        offset_var = tk.StringVar(value=f"{cs.offset:.3f}")
        offset_entry = ttk.Entry(row4, textvariable=offset_var, width=10)
        offset_entry.pack(side="left", padx=2)
        ttk.Label(row4, text="V").pack(side="left")
        offset_entry.bind("<Return>", lambda _e, c=ch, v=offset_var: self._set_offset(c, v))
        offset_entry.bind("<FocusOut>", lambda _e, c=ch, v=offset_var: self._set_offset(c, v))

        # Row 5: Label
        row5 = ttk.Frame(frame)
        row5.pack(fill="x", pady=2)
        ttk.Label(row5, text="Label:", width=8).pack(side="left")
        label_var = tk.StringVar(value=cs.label)
        label_entry = ttk.Entry(row5, textvariable=label_var, width=12)
        label_entry.pack(side="left", padx=2)
        label_entry.bind("<Return>", lambda _e, c=ch, v=label_var: self._set_label(c, v))
        label_entry.bind("<FocusOut>", lambda _e, c=ch, v=label_var: self._set_label(c, v))

        self._ch_vars[ch] = {
            "enable": enable_var,
            "scale": scale_var,
            "coupling": coupling_var,
            "label": label_var,
            "offset": offset_var,
        }

    def _create_horizontal_controls(self) -> None:
        """Create HORIZONTAL section with timebase and delay controls."""
        self._horizontal_frame = CollapsibleFrame(
            self.controls_inner, "HORIZONTAL", collapsed=False  # Starts expanded
        )
        self._horizontal_frame.pack(fill="x", padx=5, pady=2)
        frame = self._horizontal_frame.content

        # Time/div row
        row1 = ttk.Frame(frame)
        row1.pack(fill="x", pady=2)

        ttk.Label(row1, text="Time/div:").pack(side="left", padx=(0, 5))

        # Find current timebase
        timebase_str = self._seconds_to_timebase_str(self.settings.acquisition.time_scale)
        self._timebase_var = tk.StringVar(value=timebase_str)
        timebase_cb = ttk.Combobox(row1, textvariable=self._timebase_var,
                                   values=TIMEBASE_OPTIONS, width=10, state="readonly")
        timebase_cb.pack(side="left", padx=2)
        timebase_cb.bind("<<ComboboxSelected>>", self._set_timebase)

        # Delay row
        row2 = ttk.Frame(frame)
        row2.pack(fill="x", pady=2)

        ttk.Label(row2, text="Delay:").pack(side="left", padx=(0, 5))

        # Current delay (time_offset)
        delay_val = self.settings.acquisition.time_offset
        self._delay_var = tk.StringVar(value=f"{delay_val*1e6:.3f}")  # Display in microseconds
        delay_entry = ttk.Entry(row2, textvariable=self._delay_var, width=10)
        delay_entry.pack(side="left", padx=2)
        delay_entry.bind("<Return>", self._set_delay)
        delay_entry.bind("<FocusOut>", self._set_delay)

        ttk.Label(row2, text="us").pack(side="left")

    def _create_trigger_controls(self) -> None:
        """Create TRIGGER section with source, type, slope, level, coupling, mode."""
        self._trigger_frame = CollapsibleFrame(
            self.controls_inner, "TRIGGER", collapsed=True  # Starts collapsed
        )
        self._trigger_frame.pack(fill="x", padx=5, pady=2)
        frame = self._trigger_frame.content

        trig = self.settings.trigger

        # Source row
        row1 = ttk.Frame(frame)
        row1.pack(fill="x", pady=2)
        ttk.Label(row1, text="Source:").pack(side="left", padx=(0, 5))
        self._trig_source_var = tk.StringVar(value=trig.source)
        src_cb = ttk.Combobox(row1, textvariable=self._trig_source_var,
                              values=TRIGGER_SOURCES, width=6, state="readonly")
        src_cb.pack(side="left", padx=2)
        src_cb.bind("<<ComboboxSelected>>", self._set_trigger_source)

        # Type row
        row2 = ttk.Frame(frame)
        row2.pack(fill="x", pady=2)
        ttk.Label(row2, text="Type:").pack(side="left", padx=(0, 5))
        self._trig_type_var = tk.StringVar(value=trig.mode)
        type_cb = ttk.Combobox(row2, textvariable=self._trig_type_var,
                               values=TRIGGER_TYPES, width=8, state="readonly")
        type_cb.pack(side="left", padx=2)
        type_cb.bind("<<ComboboxSelected>>", self._set_trigger_type)

        # Slope row
        row3 = ttk.Frame(frame)
        row3.pack(fill="x", pady=2)
        ttk.Label(row3, text="Slope:").pack(side="left", padx=(0, 5))
        self._trig_slope_var = tk.StringVar(value=trig.edge_slope)
        slope_cb = ttk.Combobox(row3, textvariable=self._trig_slope_var,
                                values=TRIGGER_SLOPES, width=8, state="readonly")
        slope_cb.pack(side="left", padx=2)
        slope_cb.bind("<<ComboboxSelected>>", self._set_trigger_slope)

        # Level row (entry + slider)
        row4 = ttk.Frame(frame)
        row4.pack(fill="x", pady=2)
        ttk.Label(row4, text="Level:").pack(side="left", padx=(0, 5))

        self._trig_level_var = tk.DoubleVar(value=trig.edge_level)
        level_entry = ttk.Entry(row4, textvariable=self._trig_level_var, width=8)
        level_entry.pack(side="left", padx=2)
        level_entry.bind("<Return>", self._set_trigger_level)
        level_entry.bind("<FocusOut>", self._set_trigger_level)

        ttk.Label(row4, text="V").pack(side="left")

        # Level slider
        row4b = ttk.Frame(frame)
        row4b.pack(fill="x", pady=2)
        self._trig_level_slider = ttk.Scale(
            row4b, from_=-10.0, to=10.0, orient="horizontal",
            variable=self._trig_level_var, command=self._set_trigger_level_slider
        )
        self._trig_level_slider.pack(fill="x", padx=5)

        # Coupling row
        row5 = ttk.Frame(frame)
        row5.pack(fill="x", pady=2)
        ttk.Label(row5, text="Coupling:").pack(side="left", padx=(0, 5))
        self._trig_coupling_var = tk.StringVar(value=trig.coupling)
        coup_cb = ttk.Combobox(row5, textvariable=self._trig_coupling_var,
                               values=TRIGGER_COUPLINGS, width=10, state="readonly")
        coup_cb.pack(side="left", padx=2)
        coup_cb.bind("<<ComboboxSelected>>", self._set_trigger_coupling)

        # Mode row (sweep: AUTO/NORMAL)
        row6 = ttk.Frame(frame)
        row6.pack(fill="x", pady=2)
        ttk.Label(row6, text="Mode:").pack(side="left", padx=(0, 5))
        self._trig_mode_var = tk.StringVar(value=trig.sweep)
        mode_cb = ttk.Combobox(row6, textvariable=self._trig_mode_var,
                               values=TRIGGER_MODES, width=8, state="readonly")
        mode_cb.pack(side="left", padx=2)
        mode_cb.bind("<<ComboboxSelected>>", self._set_trigger_mode)

        # Force trigger button
        row7 = ttk.Frame(frame)
        row7.pack(fill="x", pady=(8, 2))
        ttk.Button(row7, text="FORCE TRIGGER", command=self._force).pack(fill="x", padx=2)

    def _create_measure_controls(self) -> None:
        """Create MEASURE section with measurement results display."""
        self._measure_frame = CollapsibleFrame(
            self.controls_inner, "MEASURE", collapsed=True
        )
        self._measure_frame.pack(fill="x", padx=5, pady=2)
        frame = self._measure_frame.content

        # Measurement results display
        ttk.Label(frame, text="Measurement Results:",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        self._meas_results_text = tk.Text(frame, height=6, width=30,
                                           bg="#2a2a2a", fg="#00ff00",
                                           font=("Consolas", 9), wrap="word",
                                           state="disabled")
        self._meas_results_text.pack(fill="x", pady=2)

        # Button row
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill="x", pady=2)

        ttk.Button(btn_row, text="REFRESH", width=10,
                   command=self._refresh_measurements).pack(side="left", padx=2)
        ttk.Button(btn_row, text="CLEAR ALL", width=10,
                   command=self._clear_measurements).pack(side="left", padx=2)

        # Auto-update checkbox on its own row
        auto_row = ttk.Frame(frame)
        auto_row.pack(fill="x", pady=2)
        self._meas_auto_update = tk.BooleanVar(value=False)
        ttk.Checkbutton(auto_row, text="Auto-refresh", variable=self._meas_auto_update,
                        command=self._toggle_meas_auto_update).pack(side="left", padx=2)

        self._meas_update_id = None

        # --- ADD MEASUREMENT subsection ---
        ttk.Separator(frame, orient="horizontal").pack(fill="x", pady=8)
        ttk.Label(frame, text="Add Measurement:",
                  foreground="#888888").pack(anchor="w", pady=(0, 2))

        add_row = ttk.Frame(frame)
        add_row.pack(fill="x", pady=2)

        # Measurement type dropdown
        self._meas_types = [
            "Frequency", "Period", "Amplitude", "Average", "Maximum",
            "Minimum", "Peak-Peak", "RiseTime", "FallTime", "PosWidth",
            "NegWidth", "PosDuty", "NegDuty", "RMS"
        ]
        self._meas_type_var = tk.StringVar(value="Frequency")
        meas_type_cb = ttk.Combobox(add_row, textvariable=self._meas_type_var,
                                     values=self._meas_types, width=10, state="readonly")
        meas_type_cb.pack(side="left", padx=2)

        # Channel dropdown
        self._meas_ch_var = tk.StringVar(value="CH1")
        meas_ch_cb = ttk.Combobox(add_row, textvariable=self._meas_ch_var,
                                   values=["CH1", "CH2", "CH3", "CH4"], width=5, state="readonly")
        meas_ch_cb.pack(side="left", padx=2)

        # Add button
        ttk.Button(add_row, text="ADD", width=5,
                   command=self._add_measurement).pack(side="left", padx=2)

        # --- CURSORS subsection ---
        ttk.Separator(frame, orient="horizontal").pack(fill="x", pady=8)
        ttk.Label(frame, text="Cursors:",
                  foreground="#888888").pack(anchor="w", pady=(0, 2))

        cursor_row = ttk.Frame(frame)
        cursor_row.pack(fill="x", pady=2)

        # Cursor mode dropdown
        self._cursor_mode_var = tk.StringVar(value="OFF")
        cursor_modes = ["OFF", "MANual", "TRACk", "WAVeform"]
        cursor_mode_cb = ttk.Combobox(cursor_row, textvariable=self._cursor_mode_var,
                                       values=cursor_modes, width=10, state="readonly")
        cursor_mode_cb.pack(side="left", padx=2)
        cursor_mode_cb.bind("<<ComboboxSelected>>", self._set_cursor_mode)

        # Cursor source dropdown
        ttk.Label(cursor_row, text="Src:").pack(side="left", padx=(5, 2))
        self._cursor_src_var = tk.StringVar(value="CH1")
        cursor_src_cb = ttk.Combobox(cursor_row, textvariable=self._cursor_src_var,
                                      values=["CH1", "CH2", "CH3", "CH4"], width=5, state="readonly")
        cursor_src_cb.pack(side="left", padx=2)
        cursor_src_cb.bind("<<ComboboxSelected>>", self._set_cursor_source)

        # Cursor readout
        self._cursor_readout = ttk.Label(frame, text="", foreground="#00BFFF", font=("Consolas", 8))
        self._cursor_readout.pack(anchor="w", pady=(5, 0))

    def _create_plotting_controls(self) -> None:
        """Create PLOTTING section with view mode, zoom select, axis controls, zoom and pan."""
        self._plotting_frame = CollapsibleFrame(
            self.controls_inner, "PLOTTING", collapsed=True  # Starts collapsed
        )
        self._plotting_frame.pack(fill="x", padx=5, pady=2)
        frame = self._plotting_frame.content

        # --- VIEW MODE (v) ---
        ttk.Label(frame, text="View Mode (v):",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        self._plot_mode_combined = tk.BooleanVar(value=False)  # False = split (default)
        self._plot_mode_btn = ttk.Button(
            frame, text="COMBINED VIEW",  # Shows what clicking will do
            command=self._toggle_plot_mode
        )
        self._plot_mode_btn.pack(fill="x", padx=2, pady=2)

        # --- ZOOM SELECT (z) ---
        ttk.Label(frame, text="Zoom Select (z):",
                  foreground="#888888").pack(anchor="w", pady=(8, 2))

        self._zoom_select_active = tk.BooleanVar(value=False)
        self._zoom_select_btn = ttk.Button(
            frame, text="ZOOM SELECT: OFF",
            command=self._toggle_zoom_select
        )
        self._zoom_select_btn.pack(fill="x", padx=2, pady=2)

        # Reset view button (r)
        ttk.Button(frame, text="RESET VIEW (r)", command=self._reset_plot_view).pack(fill="x", padx=2, pady=(8, 2))

        # --- AXIS LIMITS (collapsible) ---
        axis_frame = CollapsibleFrame(frame, "Axis Limits", collapsed=True)
        axis_frame.pack(fill="x", pady=4)
        axis_content = axis_frame.content

        # Auto-scale checkbox
        self._plot_autoscale = tk.BooleanVar(value=True)
        ttk.Checkbutton(axis_content, text="Auto-scale axes", variable=self._plot_autoscale,
                        command=self._toggle_plot_autoscale).pack(anchor="w", padx=2)

        # X-axis limits
        x_row = ttk.Frame(axis_content)
        x_row.pack(fill="x", pady=2)
        ttk.Label(x_row, text="X:", width=3).pack(side="left")
        self._plot_x_min = tk.StringVar(value="0")
        self._plot_x_max = tk.StringVar(value="10")
        ttk.Entry(x_row, textvariable=self._plot_x_min, width=8).pack(side="left", padx=2)
        ttk.Label(x_row, text="to").pack(side="left")
        ttk.Entry(x_row, textvariable=self._plot_x_max, width=8).pack(side="left", padx=2)
        ttk.Button(x_row, text="Set", width=4,
                   command=self._set_plot_x_limits).pack(side="left", padx=2)

        # Y-axis limits
        y_row = ttk.Frame(axis_content)
        y_row.pack(fill="x", pady=2)
        ttk.Label(y_row, text="Y:", width=3).pack(side="left")
        self._plot_y_min = tk.StringVar(value="-5")
        self._plot_y_max = tk.StringVar(value="5")
        ttk.Entry(y_row, textvariable=self._plot_y_min, width=8).pack(side="left", padx=2)
        ttk.Label(y_row, text="to").pack(side="left")
        ttk.Entry(y_row, textvariable=self._plot_y_max, width=8).pack(side="left", padx=2)
        ttk.Button(y_row, text="Set", width=4,
                   command=self._set_plot_y_limits).pack(side="left", padx=2)

        # --- ZOOM & PAN (collapsible) ---
        zp_frame = CollapsibleFrame(frame, "Zoom & Pan", collapsed=True)
        zp_frame.pack(fill="x", pady=4)
        zp_content = zp_frame.content

        # Zoom buttons
        ttk.Label(zp_content, text="Zoom (Arrows):",
                  foreground="#888888").pack(anchor="w", pady=(2, 2))

        zoom_row = ttk.Frame(zp_content)
        zoom_row.pack(fill="x", pady=2)
        zoom_row.columnconfigure(0, weight=1)
        zoom_row.columnconfigure(1, weight=1)
        zoom_row.columnconfigure(2, weight=1)
        zoom_row.columnconfigure(3, weight=1)

        ttk.Button(zoom_row, text="X+", width=4,
                   command=lambda: self._zoom_plot('x', 0.8)).grid(row=0, column=0, padx=1, pady=1)
        ttk.Button(zoom_row, text="X-", width=4,
                   command=lambda: self._zoom_plot('x', 1.25)).grid(row=0, column=1, padx=1, pady=1)
        ttk.Button(zoom_row, text="Y+", width=4,
                   command=lambda: self._zoom_plot('y', 0.8)).grid(row=0, column=2, padx=1, pady=1)
        ttk.Button(zoom_row, text="Y-", width=4,
                   command=lambda: self._zoom_plot('y', 1.25)).grid(row=0, column=3, padx=1, pady=1)

        # Pan buttons
        ttk.Label(zp_content, text="Pan (Shift+Arrows):",
                  foreground="#888888").pack(anchor="w", pady=(8, 2))

        pan_row = ttk.Frame(zp_content)
        pan_row.pack(fill="x", pady=2)
        pan_row.columnconfigure(0, weight=1)
        pan_row.columnconfigure(1, weight=1)
        pan_row.columnconfigure(2, weight=1)
        pan_row.columnconfigure(3, weight=1)

        ttk.Button(pan_row, text="←", width=4,
                   command=lambda: self._pan_plot('x', -0.1)).grid(row=0, column=0, padx=1, pady=1)
        ttk.Button(pan_row, text="→", width=4,
                   command=lambda: self._pan_plot('x', 0.1)).grid(row=0, column=1, padx=1, pady=1)
        ttk.Button(pan_row, text="↑", width=4,
                   command=lambda: self._pan_plot('y', 0.1)).grid(row=0, column=2, padx=1, pady=1)
        ttk.Button(pan_row, text="↓", width=4,
                   command=lambda: self._pan_plot('y', -0.1)).grid(row=0, column=3, padx=1, pady=1)

        # --- KEYBOARD SHORTCUTS (collapsible) ---
        kb_frame = CollapsibleFrame(frame, "Keyboard Shortcuts", collapsed=True)
        kb_frame.pack(fill="x", pady=4)
        kb_frame.toggle_btn.configure(foreground="#888888")  # Grey like others
        kb_content = kb_frame.content

        shortcuts = [
            ("Space", "Run/Stop"),
            ("s", "Single acquisition"),
            ("a", "Autoscale"),
            ("1-4", "Expand/collapse CH section"),
            ("Shift+1-4", "Toggle CH on/off"),
            ("v", "Toggle Combined/Split view"),
            ("z", "Toggle Zoom Select"),
            ("r", "Reset View"),
            ("←→↑↓", "Zoom"),
            ("Shift+←→↑↓", "Pan"),
            ("PgUp/PgDn", "Scroll panel"),
        ]

        for key, desc in shortcuts:
            row = ttk.Frame(kb_content)
            row.pack(fill="x", pady=1)
            ttk.Label(row, text=key, foreground="#00BFFF", font=("Consolas", 8), width=12).pack(side="left")
            ttk.Label(row, text=desc, foreground="#888888", font=("Consolas", 8)).pack(side="left")

        # Set subsection header colors to grey
        axis_frame.toggle_btn.configure(foreground="#888888")
        zp_frame.toggle_btn.configure(foreground="#888888")

    def _create_waveform_controls(self) -> None:
        """Create WAVEFORM section (placeholder for waveform math, FFT, etc.)."""
        self._waveform_frame = CollapsibleFrame(
            self.controls_inner, "WAVEFORM", collapsed=True
        )
        self._waveform_frame.pack(fill="x", padx=5, pady=2)
        frame = self._waveform_frame.content

        ttk.Label(frame, text="Waveform math coming soon...",
                  foreground="#666666").pack(pady=10)

    def _create_tools_controls(self) -> None:
        """Create TOOLS section with SCPI console, error reporting, and status monitoring."""
        self._tools_frame = CollapsibleFrame(
            self.controls_inner, "TOOLS", collapsed=True
        )
        self._tools_frame.pack(fill="x", padx=5, pady=2)
        frame = self._tools_frame.content

        # --- SCPI COMMAND CONSOLE ---
        ttk.Label(frame, text="SCPI Command:",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        # Command entry
        cmd_row = ttk.Frame(frame)
        cmd_row.pack(fill="x", pady=2)

        self._scpi_cmd_var = tk.StringVar()
        self._scpi_entry = ttk.Entry(cmd_row, textvariable=self._scpi_cmd_var, width=25)
        self._scpi_entry.pack(side="left", fill="x", expand=True, padx=(0, 2))
        self._scpi_entry.bind("<Return>", self._send_scpi_command)

        ttk.Button(cmd_row, text="SEND", width=6,
                   command=self._send_scpi_command).pack(side="right")

        # Response display
        ttk.Label(frame, text="Response:",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        self._scpi_response = tk.Text(frame, height=3, width=30,
                                       bg="#2a2a2a", fg="#00ff00",
                                       font=("Consolas", 9), wrap="word",
                                       state="disabled")
        self._scpi_response.pack(fill="x", pady=2)

        # --- STATUS REGISTER MONITORING ---
        ttk.Separator(frame, orient="horizontal").pack(fill="x", pady=8)
        ttk.Label(frame, text="Status Register (ESR):",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        # Status indicators frame
        status_frame = ttk.Frame(frame)
        status_frame.pack(fill="x", pady=2)

        # ESR bit indicators (show relevant bits)
        self._esr_labels = {}
        esr_bits = [
            ("OPC", 0, "Operation Complete"),
            ("QYE", 2, "Query Error"),
            ("DDE", 3, "Device Error"),
            ("EXE", 4, "Execution Error"),
            ("CME", 5, "Command Error"),
            ("URQ", 6, "User Request (Front Panel)"),
            ("PON", 7, "Power On"),
        ]

        for i, (name, bit, tooltip) in enumerate(esr_bits):
            lbl = ttk.Label(status_frame, text=name, foreground="#666666",
                           font=("Consolas", 8))
            lbl.grid(row=i // 4, column=i % 4, padx=3, pady=1)
            self._esr_labels[bit] = lbl

        # ESR raw value display
        self._esr_value_var = tk.StringVar(value="ESR: 0x00")
        ttk.Label(frame, textvariable=self._esr_value_var,
                  foreground="#00BFFF", font=("Consolas", 8)).pack(anchor="w", pady=2)

        # --- ERROR QUEUE ---
        ttk.Separator(frame, orient="horizontal").pack(fill="x", pady=8)
        ttk.Label(frame, text="Error Queue:",
                  foreground="#888888").pack(anchor="w", pady=(0, 2))

        # Error count indicator
        self._error_count_var = tk.StringVar(value="No errors")
        self._error_count_lbl = ttk.Label(frame, textvariable=self._error_count_var,
                                           foreground="#00ff00", font=("Consolas", 9))
        self._error_count_lbl.pack(anchor="w")

        # Error list (scrollable text widget)
        error_frame = ttk.Frame(frame)
        error_frame.pack(fill="x", pady=2)

        self._error_text = tk.Text(error_frame, height=4, width=30,
                                    bg="#2a2a2a", fg="#ff6666",
                                    font=("Consolas", 8), wrap="word",
                                    state="disabled")
        error_scrollbar = ttk.Scrollbar(error_frame, orient="vertical",
                                         command=self._error_text.yview)
        self._error_text.configure(yscrollcommand=error_scrollbar.set)
        self._error_text.pack(side="left", fill="x", expand=True)
        error_scrollbar.pack(side="right", fill="y")

        # Button row
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill="x", pady=(5, 2))

        ttk.Button(btn_row, text="READ ERRORS", width=12,
                   command=self._read_all_errors).pack(side="left", padx=2)
        ttk.Button(btn_row, text="CLEAR", width=8,
                   command=self._clear_errors).pack(side="left", padx=2)

        # Initialize error tracking
        self._error_list: list[str] = []
        self._last_esr = 0

        # Configure ESE to enable all error bits and user request
        # Bits: 2 (QYE) + 3 (DDE) + 4 (EXE) + 5 (CME) + 6 (URQ) = 124
        self.ctrl.send_command("*ESE 124")

        # ESR and error updates come via _on_scope_change callback from ControlThread

    def _create_files_controls(self) -> None:
        """Create SAVE DATA section for saving waveforms."""
        self._files_frame = CollapsibleFrame(
            self.controls_inner, "SAVE DATA", collapsed=True
        )
        self._files_frame.pack(fill="x", padx=5, pady=2)
        frame = self._files_frame.content

        # --- SAVE (MAX resolution) ---
        ttk.Label(frame, text="Save MAX Resolution:",
                  foreground="#888888").pack(anchor="w", pady=(5, 2))

        # Save path (shared by CSV and screenshot)
        save_row = ttk.Frame(frame)
        save_row.pack(fill="x", pady=2)

        self._save_path_var = tk.StringVar(value="./WAVEFORMS")
        save_entry = ttk.Entry(save_row, textvariable=self._save_path_var)
        save_entry.pack(side="left", fill="x", expand=True, padx=(0, 2))

        ttk.Button(save_row, text="...", width=3,
                   command=self._browse_save_path).pack(side="right")

        # Auto-save on SINGLE checkbox
        self._auto_save_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text="Auto-save CSV on SINGLE",
                        variable=self._auto_save_var).pack(anchor="w", pady=(2, 0))

        # Save buttons row
        btn_row = ttk.Frame(frame)
        btn_row.pack(fill="x", pady=4)

        # CSV save button (enabled only when stopped)
        self._save_btn = ttk.Button(btn_row, text="SAVE CSV", command=self._save_waveform)
        self._save_btn.pack(side="left", fill="x", expand=True, padx=(0, 2))

        # Screenshot button (always enabled)
        ttk.Button(btn_row, text="SAVE PNG",
                   command=self._save_screenshot).pack(side="right", fill="x", expand=True)

        # Save status label
        self._save_status = ttk.Label(frame, text="", foreground="#666666")
        self._save_status.pack(anchor="w", pady=(0, 2))

        # --- STREAM (continuous) ---
        ttk.Separator(frame, orient="horizontal").pack(fill="x", pady=10)
        ttk.Label(frame, text="Stream Data:",
                  foreground="#888888").pack(anchor="w", pady=(0, 2))

        # Stream toggle button
        self._streaming = False
        self._stream_btn = ttk.Button(frame, text="START STREAM",
                                       command=self._toggle_stream)
        self._stream_btn.pack(fill="x", pady=2)

        # Stream path
        stream_row = ttk.Frame(frame)
        stream_row.pack(fill="x", pady=2)

        self._stream_path_var = tk.StringVar(value="./STREAM")
        stream_entry = ttk.Entry(stream_row, textvariable=self._stream_path_var)
        stream_entry.pack(side="left", fill="x", expand=True, padx=(0, 2))

        ttk.Button(stream_row, text="...", width=3,
                   command=self._browse_stream_path).pack(side="right")

        # Stream status
        self._stream_status = ttk.Label(frame, text="", foreground="#666666")
        self._stream_status.pack(anchor="w", pady=(5, 0))

        # Update save button state based on acquisition state
        self._update_save_button_state()

    def _update_save_button_state(self) -> None:
        """Enable/disable save button based on acquisition state."""
        state = self.data_thread.state
        if state == AcquisitionState.STOPPED:
            self._save_btn.configure(state="normal")
        else:
            self._save_btn.configure(state="disabled")

    def _browse_save_path(self) -> None:
        """Open directory browser for save path."""
        from tkinter import filedialog
        path = filedialog.askdirectory(
            initialdir=self._save_path_var.get(),
            title="Select Save Directory"
        )
        if path:
            self._save_path_var.set(path)

    def _browse_stream_path(self) -> None:
        """Open directory browser for stream path."""
        from tkinter import filedialog
        path = filedialog.askdirectory(
            initialdir=self._stream_path_var.get(),
            title="Select Stream Directory"
        )
        if path:
            self._stream_path_var.set(path)

    def _save_waveform(self) -> None:
        """Save all enabled channels to a single multi-column CSV."""
        import os
        from datetime import datetime

        save_dir = self._save_path_var.get()
        os.makedirs(save_dir, exist_ok=True)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        waveforms = dict(self.live_plot._waveforms)
        if not waveforms:
            self._set_save_status("No waveform data to save.", "#ff6666")
            return

        channels = sorted(waveforms.keys())
        # Build column headers using channel label if set
        col_headers = ["Time(s)"]
        for ch in channels:
            cs = self.settings.channels.get(ch)
            lbl = (cs.label if cs and cs.label else f"CH{ch}")
            col_headers.append(f"{lbl}(V)")

        # Use the first channel's time vector as the reference timebase
        time_ref = waveforms[channels[0]].time

        filename = os.path.join(save_dir, f"scope_{timestamp}.csv")
        try:
            with open(filename, 'w') as f:
                f.write(",".join(col_headers) + "\n")
                for i, t in enumerate(time_ref):
                    row = [f"{t:.9e}"]
                    for ch in channels:
                        wf = waveforms[ch]
                        v = wf.voltage[i] if i < len(wf.voltage) else 0.0
                        row.append(f"{v:.6e}")
                    f.write(",".join(row) + "\n")
            pts = len(time_ref)
            print(f"[SAVE] Saved {filename} ({len(channels)} ch, {pts} pts)")
            self._set_save_status(f"Saved: scope_{timestamp}.csv", "#00ff00")
        except Exception as e:
            print(f"[SAVE] Error saving {filename}: {e}")
            self._set_save_status(f"Save error: {e}", "#ff6666")

    def _save_screenshot(self) -> None:
        """Save current plot view as a PNG screenshot."""
        import os
        from datetime import datetime

        save_dir = self._save_path_var.get()
        os.makedirs(save_dir, exist_ok=True)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = os.path.join(save_dir, f"scope_{timestamp}.png")
        try:
            self.live_plot.fig.savefig(
                filename, dpi=150, bbox_inches='tight', facecolor='#0D0D0D'
            )
            print(f"[SAVE] Screenshot saved: {filename}")
            self._set_save_status(f"Saved: scope_{timestamp}.png", "#00ff00")
        except Exception as e:
            print(f"[SAVE] Screenshot error: {e}")
            self._set_save_status(f"Screenshot error: {e}", "#ff6666")

    def _set_save_status(self, msg: str, color: str = "#666666") -> None:
        """Show a status message in the save section, auto-clear after 3 s."""
        self._save_status.configure(text=msg, foreground=color)
        self.root.after(3000, lambda: self._save_status.configure(text="", foreground="#666666"))

    def _toggle_stream(self) -> None:
        """Toggle streaming data save on/off."""
        import os
        from datetime import datetime

        self._streaming = not self._streaming

        if self._streaming:
            # Start streaming
            stream_dir = self._stream_path_var.get()
            os.makedirs(stream_dir, exist_ok=True)

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self._stream_files = {}
            self._stream_count = 0

            # Open files for each channel
            for ch in range(1, 5):
                filename = os.path.join(stream_dir, f"CH{ch}_stream_{timestamp}.csv")
                self._stream_files[ch] = open(filename, 'w')
                self._stream_files[ch].write("Time(s),Voltage(V)\n")

            # Set callback
            self.data_thread.set_stream_callback(self._stream_data_callback)

            self._stream_btn.configure(text="STOP STREAM")
            self._stream_status.configure(text="Streaming...", foreground="#00ff00")
            print(f"[STREAM] Started streaming to {stream_dir}")
        else:
            # Stop streaming
            self.data_thread.set_stream_callback(None)

            # Close files
            for ch, f in self._stream_files.items():
                f.close()

            self._stream_btn.configure(text="START STREAM")
            self._stream_status.configure(
                text=f"Stopped. {self._stream_count} frames saved.",
                foreground="#888888"
            )
            print(f"[STREAM] Stopped. {self._stream_count} frames saved.")

    def _stream_data_callback(self, wf: WaveformData) -> None:
        """Called when new waveform data is received during streaming."""
        if not self._streaming:
            return

        ch = wf.channel
        if ch in self._stream_files:
            f = self._stream_files[ch]
            for t, v in zip(wf.time, wf.voltage):
                f.write(f"{t:.9e},{v:.6e}\n")
            f.flush()  # Ensure data is written
            self._stream_count += 1

    # ── Helper methods ────────────────────────────────────────────────────────

    @staticmethod
    def _volts_to_scale_str(volts: float) -> str:
        """Convert voltage value to nearest scale string."""
        best = "1V"
        best_diff = float("inf")
        for s, v in SCALE_VALUES.items():
            diff = abs(v - volts)
            if diff < best_diff:
                best_diff = diff
                best = s
        return best

    @staticmethod
    def _seconds_to_timebase_str(seconds: float) -> str:
        """Convert seconds to nearest timebase string."""
        best = "1ms"
        best_diff = float("inf")
        for s, v in TIMEBASE_VALUES.items():
            diff = abs(v - seconds)
            if diff < best_diff:
                best_diff = diff
                best = s
        return best

    def _on_canvas_configure(self, event) -> None:
        """Update the inner frame width when canvas is resized."""
        self._ctrl_canvas.itemconfig(self._ctrl_canvas_window, width=event.width)

    def _on_mousewheel_scroll(self, event) -> None:
        """Handle mousewheel scrolling (called when mouse is over control panel)."""
        if event.num == 4:  # Linux scroll up
            self._ctrl_canvas.yview_scroll(-1, "units")
        elif event.num == 5:  # Linux scroll down
            self._ctrl_canvas.yview_scroll(1, "units")
        else:  # Windows/Mac
            # macOS trackpad: delta is small (-1, 1, etc.)
            # Windows mouse wheel: delta is multiples of 120
            if abs(event.delta) < 10:
                # macOS trackpad - use delta directly
                self._ctrl_canvas.yview_scroll(-event.delta, "units")
            else:
                # Windows mouse wheel
                self._ctrl_canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

    def _on_mousewheel(self, event) -> None:
        """Handle mousewheel scrolling for the control panel."""
        try:

            # Get the widget under the mouse
            x, y = self.root.winfo_pointerxy()
            target = self.root.winfo_containing(x, y)
            if not target:
                return

            # Check if mouse is over the control panel by walking up the widget tree
            widget = target
            is_over_controls = False
            while widget:
                if widget == self._ctrl_canvas or widget == self.control_frame or widget == self.controls_inner:
                    is_over_controls = True
                    break
                try:
                    widget = widget.master
                except AttributeError:
                    break

            if is_over_controls:
                if event.num == 4:  # Linux scroll up
                    self._ctrl_canvas.yview_scroll(-1, "units")
                elif event.num == 5:  # Linux scroll down
                    self._ctrl_canvas.yview_scroll(1, "units")
                elif hasattr(event, 'delta'):  # Windows/Mac
                    # macOS trackpad: delta is small (-1 to -3, 1 to 3)
                    # Windows mouse wheel: delta is multiples of 120
                    delta = event.delta
                    if delta == 0:
                        return
                    if abs(delta) >= 120:
                        # Windows-style large delta
                        scroll_amount = int(-delta / 120)
                    else:
                        # macOS trackpad - small delta values
                        scroll_amount = -delta
                    self._ctrl_canvas.yview_scroll(scroll_amount, "units")
        except Exception as e:
            print(f"[UI] Scroll error: {e}")

    # ── Acquisition callbacks ─────────────────────────────────────────────────

    def _on_state_change(self, state: AcquisitionState) -> None:
        """Called when acquisition state changes (from data thread)."""
        # Schedule UI update on main thread
        self.root.after(0, lambda: self._update_state_ui(state))

    def _on_scope_change(self, change_type: str, data: dict) -> None:
        """Called when scope settings change (from control thread polling).

        Handles changes made via physical scope buttons/knobs.
        """
        # Schedule UI update on main thread (callbacks come from control thread)
        self.root.after(0, lambda: self._handle_scope_change(change_type, data))

    def _handle_scope_change(self, change_type: str, data: dict) -> None:
        """Process scope setting changes and update UI accordingly."""
        if change_type == "run_state":
            self._handle_run_state_change(data)
        elif change_type == "timebase":
            self._handle_timebase_change(data)
        elif change_type == "delay":
            self._handle_delay_change(data)
        elif change_type == "trigger":
            self._handle_trigger_change(data)
        elif change_type == "channel":
            self._handle_channel_change(data)
        elif change_type == "esr":
            self._handle_esr_update(data)
        elif change_type == "errors":
            self._handle_errors_update(data)
        elif change_type == "connection":
            self._handle_connection_change(data)

    def _handle_connection_change(self, data: dict) -> None:
        """Show a banner when the scope disconnects or reconnects."""
        state = data.get("state", "")
        if state == "disconnected":
            self.run_stop_btn.configure(text="DISCONNECTED", style="Stop.TButton")
        elif state == "connected":
            self.run_stop_btn.configure(text="STOPPED", style="Stop.TButton")

    def _handle_run_state_change(self, data: dict) -> None:
        """Handle run state change from scope buttons (button text and color)."""
        state = data.get("state", "RUN")
        if state == "RUN":
            self.run_stop_btn.configure(text="RUNNING", style="Run.TButton")
            # Sync data thread state (don't send command back to scope)
            with self.data_thread._state_lock:
                self.data_thread._state = AcquisitionState.RUNNING
                self.data_thread._run_event.set()
        elif state == "STOP":
            self.run_stop_btn.configure(text="STOPPED", style="Stop.TButton")
            with self.data_thread._state_lock:
                self.data_thread._state = AcquisitionState.STOPPED
                self.data_thread._run_event.clear()
        elif state == "SING":
            self.run_stop_btn.configure(text="RUNNING", style="Single.TButton")
            with self.data_thread._state_lock:
                self.data_thread._state = AcquisitionState.SINGLE
                self.data_thread._run_event.set()

        # Update waveform points based on new state
        self.data_thread.update_points_for_state()

        # Update save button state (enabled only when stopped)
        self._update_save_button_state()

    def _handle_timebase_change(self, data: dict) -> None:
        """Handle timebase change from scope knob."""
        scale = data.get("scale")
        if scale is not None:
            # Update UI combobox
            timebase_str = self._seconds_to_timebase_str(scale)
            self._timebase_var.set(timebase_str)
            # Update plot
            self.live_plot.update_timebase()

    def _handle_trigger_change(self, data: dict) -> None:
        """Handle trigger setting changes from scope."""
        if "level" in data:
            self._trig_level_var.set(data["level"])
        if "source" in data:
            self._trig_source_var.set(data["source"])
        if "slope" in data:
            self._trig_slope_var.set(data["slope"])
        if "sweep" in data:
            self._trig_mode_var.set(data["sweep"])
        if "coupling" in data:
            self._trig_coupling_var.set(data["coupling"])

    def _handle_channel_change(self, data: dict) -> None:
        """Handle channel setting changes from scope."""
        ch = data.get("channel")
        if ch is None or ch not in self._ch_vars:
            return

        ch_vars = self._ch_vars[ch]

        if "enabled" in data:
            ch_vars["enable"].set(data["enabled"])
            # Update plot visibility
            self.live_plot.set_channel_visible(ch, data["enabled"])

        if "scale" in data:
            scale_str = self._volts_to_scale_str(data["scale"])
            ch_vars["scale"].set(scale_str)

        if "coupling" in data:
            ch_vars["coupling"].set(data["coupling"].upper())

        if "offset" in data and "offset" in ch_vars:
            ch_vars["offset"].set(f"{data['offset']:.3f}")

    def _handle_delay_change(self, data: dict) -> None:
        """Handle delay (time position) change from scope."""
        offset = data.get("offset")
        if offset is not None:
            # Update delay entry (displayed in microseconds)
            self._delay_var.set(f"{offset*1e6:.3f}")

    def _handle_esr_update(self, data: dict) -> None:
        """Handle ESR update from control thread."""
        esr = data.get("value", 0)
        self._update_esr_display(esr)

    def _handle_errors_update(self, data: dict) -> None:
        """Handle errors update from control thread."""
        errors = data.get("errors", [])
        if errors:
            self._error_list.extend(errors)
            # Keep only last 50 errors
            self._error_list = self._error_list[-50:]
            self._update_error_display()

    def _update_state_ui(self, state: AcquisitionState) -> None:
        """Update UI to reflect acquisition state (button text and color)."""
        prev = getattr(self, '_last_acq_state', None)
        self._last_acq_state = state

        if state == AcquisitionState.RUNNING:
            self.run_stop_btn.configure(text="RUNNING", style="Run.TButton")
        elif state == AcquisitionState.STOPPED:
            self.run_stop_btn.configure(text="STOPPED", style="Stop.TButton")
        elif state == AcquisitionState.SINGLE:
            self.run_stop_btn.configure(text="RUNNING", style="Single.TButton")

        # Auto-save CSV when a SINGLE acquisition completes (SINGLE → STOPPED)
        if (state == AcquisitionState.STOPPED
                and prev == AcquisitionState.SINGLE
                and getattr(self, '_auto_save_var', None)
                and self._auto_save_var.get()):
            self._save_waveform()

        # Update save button state (enabled only when stopped)
        self._update_save_button_state()

    def _toggle_run_stop(self) -> None:
        """Toggle between RUNNING and STOPPED states."""
        current = self.data_thread.state
        if current == AcquisitionState.RUNNING:
            self.data_thread.set_stopped()
        else:
            self.data_thread.set_running()

    def _single(self) -> None:
        """Trigger single acquisition."""
        self.data_thread.set_single()

    def _force(self) -> None:
        """Force trigger."""
        self.ctrl.send_command(":TRIGger:FORCe")

    def _toggle_plot_mode(self) -> None:
        """Toggle between combined and split plot views."""
        combined = not self._plot_mode_combined.get()
        self._plot_mode_combined.set(combined)

        if combined:
            # Now in combined mode, button shows option to switch to split
            self._plot_mode_btn.configure(text="SPLIT VIEW")
            self.live_plot.set_combined_mode(True)
        else:
            # Now in split mode, button shows option to switch to combined
            self._plot_mode_btn.configure(text="COMBINED VIEW")
            self.live_plot.set_combined_mode(False)

    def _toggle_plot_autoscale(self) -> None:
        """Toggle auto-scaling of plot axes."""
        autoscale = self._plot_autoscale.get()
        self.live_plot.set_autoscale(autoscale)

    def _set_plot_x_limits(self) -> None:
        """Set X-axis limits from entry fields."""
        try:
            x_min = float(self._plot_x_min.get())
            x_max = float(self._plot_x_max.get())
            if x_min >= x_max:
                return
            self._plot_autoscale.set(False)
            self.live_plot.set_autoscale(False)
            self.live_plot.set_x_limits(x_min, x_max)
        except ValueError:
            pass

    def _set_plot_y_limits(self) -> None:
        """Set Y-axis limits from entry fields."""
        try:
            y_min = float(self._plot_y_min.get())
            y_max = float(self._plot_y_max.get())
            if y_min >= y_max:
                return
            self._plot_autoscale.set(False)
            self.live_plot.set_autoscale(False)
            self.live_plot.set_y_limits(y_min, y_max)
        except ValueError:
            pass

    def _zoom_plot(self, axis: str, factor: float) -> None:
        """Zoom plot on specified axis by factor (< 1 = zoom in, > 1 = zoom out)."""
        self._plot_autoscale.set(False)
        self.live_plot.set_autoscale(False)
        self.live_plot.zoom(axis, factor)

    def _pan_plot(self, axis: str, fraction: float) -> None:
        """Pan plot on specified axis by fraction of current range."""
        self._plot_autoscale.set(False)
        self.live_plot.set_autoscale(False)
        self.live_plot.pan(axis, fraction)

    def _reset_plot_view(self) -> None:
        """Reset plot view to auto-scale mode."""
        self._plot_autoscale.set(True)
        self.live_plot.set_autoscale(True)
        self.live_plot.reset_view()

    def _toggle_zoom_select(self) -> None:
        """Toggle zoom select mode on/off."""
        active = not self._zoom_select_active.get()
        self._zoom_select_active.set(active)

        if active:
            self._zoom_select_btn.configure(text="ZOOM SELECT: ON")
            self.live_plot.enable_zoom_select()
        else:
            self._zoom_select_btn.configure(text="ZOOM SELECT: OFF")
            self.live_plot.disable_zoom_select()

    # ── Async command helper ──────────────────────────────────────────────────

    def _async_setting(self, set_cmd: str, query_cmd: str, on_complete) -> None:
        """Run send_and_verify asynchronously to avoid UI freeze.

        Args:
            set_cmd: SCPI command to send (e.g., ":CHANnel1:SCALe 1.0")
            query_cmd: SCPI query to verify (e.g., ":CHANnel1:SCALe")
            on_complete: Callback(result: str) called on main thread with response
        """
        def async_worker():
            try:
                result = self.ctrl.send_and_verify(set_cmd, query_cmd)
            except Exception as e:
                print(f"[UI] Async command error: {e}")
                result = ""
            # Schedule callback on main thread
            self.root.after(0, lambda: on_complete(result))

        threading.Thread(target=async_worker, daemon=True).start()

    # ── Channel callbacks ─────────────────────────────────────────────────────

    def _toggle_channel(self, ch: int, var: tk.BooleanVar) -> None:
        """Toggle channel display on scope and plot."""
        enabled = var.get()
        val = "ON" if enabled else "OFF"
        print(f"[UI] CH{ch} display toggle: {val}")

        def on_complete(actual: str):
            actual_enabled = actual in ("1", "ON")
            print(f"[UI] CH{ch} display: requested={val}, actual={actual}")
            if ch in self.settings.channels:
                self.settings.channels[ch].enabled = actual_enabled
            self.live_plot.set_channel_visible(ch, actual_enabled)
            if actual_enabled != enabled:
                var.set(actual_enabled)

        self._async_setting(
            f":CHANnel{ch}:DISPlay {val}",
            f":CHANnel{ch}:DISPlay",
            on_complete
        )

    def _toggle_ch_section(self, ch: int) -> None:
        """Expand or collapse the channel subsection in the control panel."""
        if ch in self._ch_frames:
            self._ch_frames[ch]._toggle()
            self.root.after(50, self._update_scroll_region)

    def _toggle_ch_enable(self, ch: int) -> None:
        """Toggle channel on/off via keyboard shortcut."""
        if ch not in self._ch_vars:
            return
        var = self._ch_vars[ch]["enable"]
        var.set(not var.get())
        self._toggle_channel(ch, var)

    def _set_scale(self, ch: int, var: tk.StringVar) -> None:
        """Set channel vertical scale."""
        scale_str = var.get()
        volts = SCALE_VALUES.get(scale_str, 1.0)
        print(f"[UI] CH{ch} scale: {scale_str} ({volts}V)")

        def on_complete(actual: str):
            try:
                actual_volts = float(actual) if actual else volts
                print(f"[UI] CH{ch} scale: requested={volts}, actual={actual_volts}")
                if ch in self.settings.channels:
                    self.settings.channels[ch].scale = actual_volts
                actual_str = self._volts_to_scale_str(actual_volts)
                if actual_str != scale_str:
                    var.set(actual_str)
            except ValueError:
                print(f"[UI] CH{ch} scale: invalid response '{actual}'")

        self._async_setting(
            f":CHANnel{ch}:SCALe {volts:.6e}",
            f":CHANnel{ch}:SCALe",
            on_complete
        )

    def _set_coupling(self, ch: int, var: tk.StringVar) -> None:
        """Set channel coupling."""
        coupling = var.get()
        print(f"[UI] CH{ch} coupling: {coupling}")

        def on_complete(actual: str):
            print(f"[UI] CH{ch} coupling: requested={coupling}, actual={actual}")
            if ch in self.settings.channels:
                self.settings.channels[ch].coupling = actual.upper() if actual else coupling
            if actual and actual.upper() != coupling.upper():
                var.set(actual.upper())

        self._async_setting(
            f":CHANnel{ch}:COUPling {coupling}",
            f":CHANnel{ch}:COUPling",
            on_complete
        )

    def _set_label(self, ch: int, var: tk.StringVar) -> None:
        """Set channel label on scope and plot (async)."""
        label = var.get()
        label_short = label[:10] if label else ""

        def async_set():
            try:
                self.ctrl.send_command(f':CHANnel{ch}:LABel "{label_short}"')
                if label:
                    self.ctrl.send_command(":DISPlay:LABel ON")
            except Exception as e:
                print(f"[CTRL] CH{ch} label error: {e}")

            def on_done():
                if ch in self.settings.channels:
                    self.settings.channels[ch].label = label
                self.live_plot.set_channel_label(ch, label if label else f"CH{ch}")

            self.root.after(0, on_done)

        threading.Thread(target=async_set, daemon=True).start()

    def _set_offset(self, ch: int, var: tk.StringVar) -> None:
        """Set channel offset (vertical position)."""
        try:
            offset_v = float(var.get())
        except ValueError:
            print(f"[UI] CH{ch} offset: invalid value '{var.get()}'")
            return

        print(f"[UI] CH{ch} offset: {offset_v}V")

        def on_complete(actual: str):
            try:
                actual_offset = float(actual) if actual else offset_v
                print(f"[UI] CH{ch} offset: requested={offset_v}, actual={actual_offset}")
                if ch in self.settings.channels:
                    self.settings.channels[ch].offset = actual_offset
                var.set(f"{actual_offset:.3f}")
            except ValueError:
                print(f"[UI] CH{ch} offset: invalid response '{actual}'")

        self._async_setting(
            f":CHANnel{ch}:OFFSet {offset_v:.6e}",
            f":CHANnel{ch}:OFFSet",
            on_complete
        )

    # ── Horizontal callbacks ──────────────────────────────────────────────────

    def _set_timebase(self, _event=None) -> None:
        """Set horizontal timebase."""
        timebase_str = self._timebase_var.get()
        seconds = TIMEBASE_VALUES.get(timebase_str, 1e-3)
        print(f"[UI] Timebase: {timebase_str} ({seconds}s)")

        def on_complete(actual: str):
            try:
                actual_seconds = float(actual) if actual else seconds
                print(f"[UI] Timebase: requested={seconds}, actual={actual_seconds}")
                self.settings.acquisition.time_scale = actual_seconds
                self.settings.acquisition.time_range = actual_seconds * 10
                self.live_plot.update_timebase()
                actual_str = self._seconds_to_timebase_str(actual_seconds)
                if actual_str != timebase_str:
                    self._timebase_var.set(actual_str)
            except ValueError:
                print(f"[UI] Timebase: invalid response '{actual}'")

        self._async_setting(
            f":TIMebase:SCALe {seconds:.6e}",
            ":TIMebase:SCALe",
            on_complete
        )

    def _set_delay(self, _event=None) -> None:
        """Set horizontal delay (position)."""
        try:
            # Input is in microseconds, convert to seconds
            delay_us = float(self._delay_var.get())
            delay_s = delay_us * 1e-6
        except ValueError:
            print(f"[UI] Delay: invalid value")
            return

        print(f"[UI] Delay: {delay_us}us ({delay_s}s)")

        def on_complete(actual: str):
            try:
                actual_s = float(actual) if actual else delay_s
                print(f"[UI] Delay: requested={delay_s}, actual={actual_s}")
                self.settings.acquisition.time_offset = actual_s
                self._delay_var.set(f"{actual_s*1e6:.3f}")
            except ValueError:
                print(f"[UI] Delay: invalid response '{actual}'")

        self._async_setting(
            f":TIMebase:POSition {delay_s:.9e}",
            ":TIMebase:POSition",
            on_complete
        )

    def _autoscale(self) -> None:
        """Trigger autoscale on scope atomically.

        Uses the atomic do_autoscale() which sends :AUToscale;*OPC? to block
        until the scope finishes, then re-reads all settings and notifies the UI.
        """
        print("[UI] Autoscale triggered...")
        # Disable button while autoscale is in progress
        self._autoscale_btn.configure(state="disabled", text="AUTOSCALING...")

        # Run in background thread to not block UI
        def do_autoscale_async():
            success = self.ctrl.do_autoscale(timeout=15.0)
            # Schedule UI refresh on main thread
            self.root.after(0, lambda: self._on_autoscale_complete(success))

        threading.Thread(target=do_autoscale_async, daemon=True).start()

    def _on_autoscale_complete(self, success: bool) -> None:
        """Called when autoscale completes."""
        # Re-enable button
        self._autoscale_btn.configure(state="normal", text="AUTOSCALE")

        if success:
            print("[UI] Autoscale completed successfully")
            self._refresh_ui_from_settings()
        else:
            print("[UI] Autoscale failed or timed out")

    def _refresh_ui_from_settings(self) -> None:
        """Refresh all UI elements from current settings after autoscale or similar."""
        # Update timebase
        self._timebase_var.set(self._seconds_to_timebase_str(
            self.settings.acquisition.time_scale))
        # Update delay
        self._delay_var.set(f"{self.settings.acquisition.time_offset*1e6:.3f}")
        # Update channel states
        for ch in range(1, 5):
            cs = self.settings.channels.get(ch)
            if cs and ch in self._ch_vars:
                self._ch_vars[ch]["enable"].set(cs.enabled)
                self._ch_vars[ch]["scale"].set(self._volts_to_scale_str(cs.scale))
                self._ch_vars[ch]["coupling"].set(cs.coupling.upper())
                self.live_plot.set_channel_visible(ch, cs.enabled)
        # Update plot
        self.live_plot.update_timebase()
        print("[CTRL] UI refreshed from settings")

    # ── Measurement callbacks ──────────────────────────────────────────────────

    def _refresh_measurements(self) -> None:
        """Refresh measurement results from scope."""
        def fetch_async():
            try:
                results = self.ctrl.query(":MEASure:RESults")
                self.root.after(0, lambda: self._display_measurement_results(results))
            except Exception as e:
                self.root.after(0, lambda: self._display_measurement_results(f"Error: {e}"))

        threading.Thread(target=fetch_async, daemon=True).start()

    def _display_measurement_results(self, results: str) -> None:
        """Parse and display measurement results with channel labels and colors."""
        self._meas_results_text.configure(state="normal")
        self._meas_results_text.delete(1.0, "end")

        if not results or results.startswith("Error"):
            self._meas_results_text.insert("end", results if results else "No measurements")
            self._meas_results_text.configure(state="disabled")
            return

        # Configure color tags for each channel
        for ch, color in KEYSIGHT_COLORS_DARK.items():
            self._meas_results_text.tag_configure(f"ch{ch}", foreground=color)
        self._meas_results_text.tag_configure("default", foreground="#00ff00")

        # Parse results: "Name(Source),Current,Mean,Min,Max,StdDev,Count,Name(Source),..."
        # Each measurement has 7 values: name(source), current, mean, min, max, stddev, count
        parts = results.split(",")

        i = 0
        while i < len(parts):
            part = parts[i].strip()

            # Look for measurement name pattern: letters followed by (source)
            if "(" in part and ")" in part and not part.startswith(("+", "-", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9")):
                # This is a measurement name like "Frequency(1)" or "Amplitude(CHAN1)"
                meas_name = part[:part.index("(")]
                source = part[part.index("(") + 1:part.index(")")]

                # Determine channel number and get label
                ch_num = self._parse_channel_source(source)
                ch_label = self._get_channel_label(ch_num) if ch_num else source

                # Get the current value (next item)
                if i + 1 < len(parts):
                    value_str = parts[i + 1].strip()
                    try:
                        value = float(value_str)
                        formatted_value = self._format_measurement_value(value, meas_name)
                    except ValueError:
                        formatted_value = value_str
                else:
                    formatted_value = "---"

                # Insert with color based on channel
                tag = f"ch{ch_num}" if ch_num and ch_num in KEYSIGHT_COLORS_DARK else "default"
                self._meas_results_text.insert("end", f"{meas_name}({ch_label}): {formatted_value}\n", tag)

                # Skip to next measurement (7 values per measurement)
                i += 7
            else:
                # Not a measurement name, skip
                i += 1

        # Remove trailing newline
        content = self._meas_results_text.get(1.0, "end-1c")
        if not content.strip():
            self._meas_results_text.insert("end", "No measurements")

        self._meas_results_text.configure(state="disabled")

    def _parse_channel_source(self, source: str) -> Optional[int]:
        """Parse a channel source string to get channel number."""
        source_upper = source.upper()
        # Handle various formats: "1", "CHAN1", "CHANNEL1", "CH1"
        if source_upper.isdigit():
            return int(source_upper)
        for prefix in ["CHANNEL", "CHAN", "CH"]:
            if source_upper.startswith(prefix):
                try:
                    return int(source_upper[len(prefix):])
                except ValueError:
                    pass
        return None

    def _get_channel_label(self, ch_num: int) -> str:
        """Get the label for a channel number."""
        if ch_num in self.settings.channels:
            label = self.settings.channels[ch_num].label
            if label and label != f"CH{ch_num}":
                return label
        return f"CH{ch_num}"

    def _toggle_meas_auto_update(self) -> None:
        """Toggle auto-update of measurements."""
        if self._meas_auto_update.get():
            self._auto_update_measurements()
        else:
            if self._meas_update_id:
                self.root.after_cancel(self._meas_update_id)
                self._meas_update_id = None

    def _auto_update_measurements(self) -> None:
        """Auto-update measurement results."""
        if not self._meas_auto_update.get():
            self._meas_update_id = None
            return

        self._refresh_measurements()
        self._meas_update_id = self.root.after(500, self._auto_update_measurements)

    def _clear_measurements(self) -> None:
        """Clear all measurements on scope (async)."""
        # Stop auto-update first
        self._meas_auto_update.set(False)
        if self._meas_update_id:
            self.root.after_cancel(self._meas_update_id)
            self._meas_update_id = None

        def async_clear():
            try:
                self.ctrl.send_command(":MEASure:CLEar")
            except Exception as e:
                print(f"[CTRL] Clear measurements error: {e}")

            def on_done():
                self._meas_results_text.configure(state="normal")
                self._meas_results_text.delete(1.0, "end")
                self._meas_results_text.insert("end", "Measurements cleared")
                self._meas_results_text.configure(state="disabled")

            self.root.after(0, on_done)

        threading.Thread(target=async_clear, daemon=True).start()

    def _add_measurement(self) -> None:
        """Add a measurement to the scope (async)."""
        meas_type = self._meas_type_var.get()
        ch_str = self._meas_ch_var.get()
        ch_num = int(ch_str[2])  # "CH1" -> 1

        # Map measurement type to SCPI command
        meas_scpi = {
            "Frequency": "FREQuency", "Period": "PERiod", "Amplitude": "VAMPlitude",
            "Average": "VAVerage", "Maximum": "VMAX", "Minimum": "VMIN",
            "Peak-Peak": "VPP", "RiseTime": "RISetime", "FallTime": "FALLtime",
            "PosWidth": "PWIDth", "NegWidth": "NWIDth", "PosDuty": "DUTYcycle",
            "NegDuty": "NDUTy", "RMS": "VRMS"
        }.get(meas_type, "FREQuency")

        def async_add():
            try:
                self.ctrl.send_command(f":MEASure:{meas_scpi} CHANnel{ch_num}")
            except Exception as e:
                print(f"[CTRL] Add measurement error: {e}")
            # Refresh results to show the new measurement
            self.root.after(200, self._refresh_measurements)

        threading.Thread(target=async_add, daemon=True).start()

    def _format_measurement_value(self, value: float, meas_type: str) -> str:
        """Format a measurement value with appropriate units."""
        # Check for invalid reading (scope returns 9.9E+37 for no signal)
        if abs(value) > 1e30:
            return "---"

        # Normalize measurement type for comparison
        meas_upper = meas_type.upper()

        # Frequency measurements
        if "FREQ" in meas_upper:
            if abs(value) >= 1e9:
                return f"{value/1e9:.3f} GHz"
            elif abs(value) >= 1e6:
                return f"{value/1e6:.3f} MHz"
            elif abs(value) >= 1e3:
                return f"{value/1e3:.3f} kHz"
            else:
                return f"{value:.3f} Hz"

        # Time measurements
        elif any(t in meas_upper for t in ["PER", "RISE", "FALL", "WIDT", "DEL"]):
            if abs(value) >= 1:
                return f"{value:.3f} s"
            elif abs(value) >= 1e-3:
                return f"{value*1e3:.3f} ms"
            elif abs(value) >= 1e-6:
                return f"{value*1e6:.3f} us"
            elif abs(value) >= 1e-9:
                return f"{value*1e9:.3f} ns"
            else:
                return f"{value:.3e} s"

        # Duty cycle (percentage)
        elif "DUT" in meas_upper:
            return f"{value:.1f}%"

        # Voltage measurements (default)
        else:
            if abs(value) >= 1:
                return f"{value:.3f} V"
            elif abs(value) >= 1e-3:
                return f"{value*1e3:.3f} mV"
            elif abs(value) >= 1e-6:
                return f"{value*1e6:.3f} uV"
            else:
                return f"{value:.3e} V"

    # ── Cursor callbacks ───────────────────────────────────────────────────────

    def _set_cursor_mode(self, _event=None) -> None:
        """Set cursor mode (async)."""
        mode = self._cursor_mode_var.get()

        def async_set():
            try:
                self.ctrl.send_command(f":MARKer:MODE {mode}")
            except Exception as e:
                print(f"[CTRL] Cursor mode error: {e}")

            def on_done():
                if mode != "OFF":
                    self._update_cursor_readout()
                else:
                    self._cursor_readout.configure(text="")

            self.root.after(0, on_done)

        threading.Thread(target=async_set, daemon=True).start()

    def _set_cursor_source(self, _event=None) -> None:
        """Set cursor source channel (async)."""
        src = self._cursor_src_var.get()
        ch_num = int(src[2])

        def async_set():
            try:
                self.ctrl.send_command(f":MARKer:X1Y1source CHANnel{ch_num}")
                self.ctrl.send_command(f":MARKer:X2Y2source CHANnel{ch_num}")
            except Exception as e:
                print(f"[CTRL] Cursor source error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _update_cursor_readout(self) -> None:
        """Kick off one async cursor readout fetch. Reschedules only after fetch completes."""
        if self._cursor_mode_var.get() == "OFF":
            return

        def fetch():
            try:
                x1 = self.ctrl.query(":MARKer:X1Position")
                x2 = self.ctrl.query(":MARKer:X2Position")
                y1 = self.ctrl.query(":MARKer:Y1Position")
                y2 = self.ctrl.query(":MARKer:Y2Position")
            except Exception:
                x1 = x2 = y1 = y2 = None
            # Reschedule only after this fetch finishes to prevent thread pile-up.
            self.root.after(0, lambda: self._apply_cursor_readout(x1, x2, y1, y2))

        threading.Thread(target=fetch, daemon=True).start()

    def _apply_cursor_readout(self, x1, x2, y1, y2) -> None:
        """Apply fetched cursor values and schedule the next poll."""
        try:
            if x1 and x2 and y1 and y2:
                x1_f, x2_f = float(x1), float(x2)
                y1_f, y2_f = float(y1), float(y2)
                dx = x2_f - x1_f
                dy = y2_f - y1_f
                self._cursor_readout.configure(
                    text=f"dX: {dx*1e6:.3f}us  dY: {dy:.3f}V"
                )
        except ValueError:
            pass
        # Only reschedule if cursors are still active.
        if self._cursor_mode_var.get() != "OFF":
            self.root.after(200, self._update_cursor_readout)

    # ── SCPI console callback ─────────────────────────────────────────────────

    def _send_scpi_command(self, _event=None) -> None:
        """Send a manual SCPI command and display the response."""
        cmd = self._scpi_cmd_var.get().strip()
        if not cmd:
            return

        # Update response display
        self._scpi_response.configure(state="normal")
        self._scpi_response.delete(1.0, "end")
        self._scpi_response.insert("end", "Sending...\n")
        self._scpi_response.configure(state="disabled")
        self.root.update_idletasks()

        def send_async():
            try:
                if cmd.endswith("?"):
                    # Query command - expect response
                    response = self.ctrl.query(cmd.rstrip("?"))
                    result = response if response else "(no response)"
                else:
                    # Write command - no response expected
                    self.ctrl.send_command(cmd)
                    result = "(command sent)"
            except Exception as e:
                result = f"ERROR: {e}"

            # Update UI on main thread
            self.root.after(0, lambda: self._show_scpi_response(cmd, result))

        threading.Thread(target=send_async, daemon=True).start()

    def _show_scpi_response(self, cmd: str, response: str) -> None:
        """Display the SCPI command response."""
        self._scpi_response.configure(state="normal")
        self._scpi_response.delete(1.0, "end")
        self._scpi_response.insert("end", f"> {cmd}\n{response}")
        self._scpi_response.configure(state="disabled")
        print(f"[SCPI] {cmd} -> {response}")

    # ── Error tracking callbacks ───────────────────────────────────────────────
    # Note: ESR polling is done by ControlThread, updates arrive via _on_scope_change

    def _update_esr_display(self, esr: int) -> None:
        """Update the ESR bit indicators."""
        self._esr_value_var.set(f"ESR: 0x{esr:02X} ({esr})")

        # Update individual bit indicators
        bit_colors = {
            0: ("#00ff00" if esr & 0x01 else "#666666"),  # OPC
            2: ("#ff6666" if esr & 0x04 else "#666666"),  # QYE (error)
            3: ("#ff6666" if esr & 0x08 else "#666666"),  # DDE (error)
            4: ("#ff6666" if esr & 0x10 else "#666666"),  # EXE (error)
            5: ("#ff6666" if esr & 0x20 else "#666666"),  # CME (error)
            6: ("#ffff00" if esr & 0x40 else "#666666"),  # URQ (front panel)
            7: ("#00bfff" if esr & 0x80 else "#666666"),  # PON
        }

        for bit, color in bit_colors.items():
            if bit in self._esr_labels:
                self._esr_labels[bit].configure(foreground=color)

        self._last_esr = esr

    def _read_all_errors(self) -> None:
        """Read all errors from the error queue (async to avoid blocking the main thread)."""
        def fetch():
            errors = []
            for _ in range(20):
                try:
                    err = self.ctrl.query(":SYSTem:ERRor")
                    if not err or err.startswith("0,") or err.startswith("+0,"):
                        break
                    errors.append(err)
                except Exception:
                    break
            self.root.after(0, lambda: self._apply_errors(errors))

        threading.Thread(target=fetch, daemon=True).start()

    def _apply_errors(self, errors: list) -> None:
        if errors:
            self._error_list.extend(errors)
            self._error_list = self._error_list[-50:]
        self._update_error_display()

    def _update_error_display(self) -> None:
        """Update the error text display."""
        if not self._error_list:
            self._error_count_var.set("No errors")
            self._error_count_lbl.configure(foreground="#00ff00")
            self._error_text.configure(state="normal")
            self._error_text.delete(1.0, "end")
            self._error_text.configure(state="disabled")
        else:
            count = len(self._error_list)
            self._error_count_var.set(f"{count} error(s)")
            self._error_count_lbl.configure(foreground="#ff6666")

            self._error_text.configure(state="normal")
            self._error_text.delete(1.0, "end")
            for err in self._error_list:
                self._error_text.insert("end", f"{err}\n")
            self._error_text.see("end")  # Scroll to bottom
            self._error_text.configure(state="disabled")

            # Print to console as well
            for err in self._error_list[-5:]:  # Last 5
                print(f"[ERROR] {err}")

    def _clear_errors(self) -> None:
        """Clear error queue and status registers."""
        # Clear status registers and error queue
        self.ctrl.send_command("*CLS")
        # Clear local error list
        self._error_list.clear()
        # Update display
        self._update_error_display()
        # Reset ESR display
        self._update_esr_display(0)
        print("[STATUS] Errors and status cleared")

    # ── Trigger callbacks ─────────────────────────────────────────────────────

    def _set_trigger_source(self, _event=None) -> None:
        """Set trigger source (async)."""
        source = self._trig_source_var.get()
        scpi_src = TRIGGER_SOURCE_SCPI.get(source, "CHANnel1")

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:EDGE:SOURce {scpi_src}")
                self.settings.trigger.source = source
            except Exception as e:
                print(f"[CTRL] Trigger source error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _set_trigger_type(self, _event=None) -> None:
        """Set trigger type/mode (async)."""
        ttype = self._trig_type_var.get()
        scpi_type = TRIGGER_TYPE_SCPI.get(ttype, "EDGE")

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:MODE {scpi_type}")
                self.settings.trigger.mode = ttype
            except Exception as e:
                print(f"[CTRL] Trigger type error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _set_trigger_slope(self, _event=None) -> None:
        """Set trigger edge slope (async)."""
        slope = self._trig_slope_var.get()
        scpi_slope = TRIGGER_SLOPE_SCPI.get(slope, "POSitive")

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:EDGE:SLOPe {scpi_slope}")
                self.settings.trigger.edge_slope = slope
            except Exception as e:
                print(f"[CTRL] Trigger slope error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _set_trigger_level(self, _event=None) -> None:
        """Set trigger level from entry (async)."""
        try:
            level = float(self._trig_level_var.get())
        except ValueError:
            return

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:EDGE:LEVel {level:.6e}")
                self.settings.trigger.edge_level = level
            except Exception as e:
                print(f"[CTRL] Trigger level error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _set_trigger_level_slider(self, value) -> None:
        """Set trigger level from slider with 150ms debounce to reduce SCPI traffic."""
        try:
            level = float(value)
        except ValueError:
            return

        # Cancel any pending debounce and reschedule
        if hasattr(self, '_trigger_debounce_id') and self._trigger_debounce_id is not None:
            self.root.after_cancel(self._trigger_debounce_id)

        def _commit():
            self._trigger_debounce_id = None
            self.ctrl.send_command(f":TRIGger:EDGE:LEVel {level:.6e}")
            self.settings.trigger.edge_level = level

        self._trigger_debounce_id = self.root.after(150, _commit)

    def _set_trigger_coupling(self, _event=None) -> None:
        """Set trigger coupling (async)."""
        coupling = self._trig_coupling_var.get()
        scpi_coup = TRIGGER_COUPLING_SCPI.get(coupling, "DC")

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:COUPling {scpi_coup}")
                self.settings.trigger.coupling = coupling
            except Exception as e:
                print(f"[CTRL] Trigger coupling error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    def _set_trigger_mode(self, _event=None) -> None:
        """Set trigger sweep mode (AUTO/NORMAL) (async)."""
        mode = self._trig_mode_var.get()
        scpi_mode = TRIGGER_MODE_SCPI.get(mode, "AUTO")

        def async_set():
            try:
                self.ctrl.send_command(f":TRIGger:SWEep {scpi_mode}")
                self.settings.trigger.sweep = mode
            except Exception as e:
                print(f"[CTRL] Trigger mode error: {e}")

        threading.Thread(target=async_set, daemon=True).start()

    # ── Animation ─────────────────────────────────────────────────────────────

    def _animate(self) -> None:
        """Animation callback using Tk after()."""
        if not self._running:
            return

        # Update the plot
        self.live_plot.update()
        self.canvas.draw_idle()

        # Schedule next frame (~12 fps = 80ms)
        self._anim_id = self.root.after(80, self._animate)

    def _on_close(self) -> None:
        """Handle window close."""
        self._running = False
        # Cancel all scheduled callbacks
        if self._anim_id:
            self.root.after_cancel(self._anim_id)
        if hasattr(self, '_meas_update_id') and self._meas_update_id:
            self.root.after_cancel(self._meas_update_id)
        self.root.quit()
        self.root.destroy()

    def run(self) -> None:
        """Start the main event loop."""
        # Start animation
        self._animate()
        # Run Tk main loop
        self.root.mainloop()


# ──────────────────────────────────────────────────────────────────────────────
# Orchestrator
# ──────────────────────────────────────────────────────────────────────────────
class ScopeApp:
    def __init__(self,
                 resource_data:    str = RESOURCE_DATA,
                 resource_control: str = RESOURCE_CONTROL,
                 fps:              float = 10.0,
                 queue_depth:      int   = 8):
        self._settings_ready = threading.Event()
        self._data_queue: queue.Queue[WaveformData] = queue.Queue(maxsize=queue_depth)

        self.ctrl = ControlThread(resource_control, self._settings_ready)
        self.ctrl.start()

        # wait for settings before starting data thread
        print("[MAIN] Waiting for scope settings …")
        self._settings_ready.wait(timeout=15.0)

        self.data = DataThread(
            resource_data,
            self._data_queue,
            self.ctrl.settings,
            self._settings_ready,
            self.ctrl,  # Pass control thread for initial state
            target_fps=fps,
        )
        self.data.start()

        # Single window interface (replaces separate ControlPanel + LivePlot)
        self.window: Optional[ScopeWindow] = None

    def run(self) -> None:
        settings = self.ctrl.settings
        self.window = ScopeWindow(
            self.ctrl, self.data, settings, self._data_queue
        )
        try:
            self.window.run()
        except KeyboardInterrupt:
            pass
        finally:
            print("[MAIN] Shutting down …")
            self.ctrl.stop()
            self.data.stop()
            self.ctrl.join(timeout=3)
            self.data.join(timeout=3)
            print("[MAIN] Done.")

    # ── convenience wrappers ──────────────────────────────────────────────────
    def set_timebase(self, scale_s_per_div: float) -> None:
        self.ctrl.send_command(f":TIMebase:SCALe {scale_s_per_div:.6e}")
        self.ctrl.settings.acquisition.time_scale = scale_s_per_div
        self.ctrl.settings.acquisition.time_range = scale_s_per_div * 10

    def set_channel_scale(self, ch: int, volts_per_div: float) -> None:
        self.ctrl.send_command(f":CHANnel{ch}:SCALe {volts_per_div:.6e}")
        if ch in self.ctrl.settings.channels:
            self.ctrl.settings.channels[ch].scale = volts_per_div

    def enable_channel(self, ch: int, enable: bool = True) -> None:
        val = "ON" if enable else "OFF"
        self.ctrl.send_command(f":CHANnel{ch}:DISPlay {val}")
        if ch in self.ctrl.settings.channels:
            self.ctrl.settings.channels[ch].enabled = enable

    def autoscale(self) -> None:
        """Perform autoscale using atomic operation."""
        self.ctrl.do_autoscale(timeout=15.0)


# ──────────────────────────────────────────────────────────────────────────────
# Entry point
# ──────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    app = ScopeApp(
        resource_data    = RESOURCE_DATA,
        resource_control = RESOURCE_CONTROL,
        fps              = 10.0,
    )
    app.run()
