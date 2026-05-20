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
import sys
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.gridspec import GridSpec
from dataclasses import dataclass, field
from typing import Optional
import pyvisa

# ──────────────────────────────────────────────────────────────────────────────
# Resource strings
# ──────────────────────────────────────────────────────────────────────────────
RESOURCE_DATA    = "TCPIP::msox.local::hislip0::INSTR"   # streaming / waveform
RESOURCE_CONTROL = "TCPIP::msox.local::inst0::INSTR"     # settings R/W
# RESOURCE_SOCKET = "TCPIP::msox.local::5025::SOCKET"    # raw socket fallback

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
# Data structures
# ──────────────────────────────────────────────────────────────────────────────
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
    """Dedicated thread for SCPI settings commands."""

    def __init__(self, resource_string: str, settings_ready: threading.Event):
        super().__init__(name="ControlThread", daemon=True)
        self.resource_string = resource_string
        self.settings_ready  = settings_ready
        self.settings        = ScopeSettings()
        self._cmd_queue: queue.Queue[tuple[str, Optional[queue.Queue]]] = queue.Queue()
        self._stop_event = threading.Event()
        self.instrument: Optional[pyvisa.resources.Resource] = None
        self._lock = threading.Lock()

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

    def stop(self) -> None:
        self._stop_event.set()

    # ── thread body ────────────────────────────────────────────────────────────
    def run(self) -> None:
        rm = pyvisa.ResourceManager()
        try:
            self.instrument = rm.open_resource(self.resource_string)
            self.instrument.timeout = 10_000          # ms
            self.instrument.write_termination  = "\n"
            self.instrument.read_termination   = "\n"

            print(f"[CTRL] Connected: {self.resource_string}")
            self._read_all_settings()
            self.settings_ready.set()

            # command dispatch loop
            while not self._stop_event.is_set():
                try:
                    scpi, resp_q = self._cmd_queue.get(timeout=0.1)
                except queue.Empty:
                    continue

                with self._lock:
                    try:
                        if resp_q is not None:
                            response = self.instrument.query(scpi)
                            resp_q.put(response.strip())
                        else:
                            self.instrument.write(scpi)
                    except Exception as e:
                        print(f"[CTRL] Command error '{scpi}': {e}")
                        if resp_q:
                            resp_q.put("")

        except Exception as e:
            print(f"[CTRL] Connection failed: {e}")
            self.settings_ready.set()   # unblock main thread
        finally:
            if self.instrument:
                self.instrument.close()
            rm.close()
            print("[CTRL] Disconnected.")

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

        # acquisition
        self._read_acquisition()

        # channels
        for ch in range(1, self.settings.num_channels + 1):
            self._read_channel(ch)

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
                 target_fps:       float = 10.0):
        super().__init__(name="DataThread", daemon=True)
        self.resource_string = resource_string
        self.data_queue      = data_queue
        self.settings        = settings
        self.settings_ready  = settings_ready
        self.target_fps      = target_fps
        self._stop_event     = threading.Event()
        self.instrument: Optional[pyvisa.resources.Resource] = None

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        # wait for control thread to finish reading settings
        self.settings_ready.wait(timeout=15.0)

        rm = pyvisa.ResourceManager()
        try:
            self.instrument = rm.open_resource(self.resource_string)
            self.instrument.timeout = 15_000
            self.instrument.write_termination = "\n"
            self.instrument.read_termination  = "\n"

            print(f"[DATA] Connected: {self.resource_string}")
            self._configure_waveform_transfer()

            frame_period = 1.0 / self.target_fps
            while not self._stop_event.is_set():
                t0 = time.perf_counter()
                self._acquire_all_channels()
                elapsed = time.perf_counter() - t0
                sleep   = frame_period - elapsed
                if sleep > 0:
                    time.sleep(sleep)

        except Exception as e:
            print(f"[DATA] Connection failed: {e}")
        finally:
            if self.instrument:
                self.instrument.close()
            rm.close()
            print("[DATA] Disconnected.")

    def _w(self, cmd: str) -> None:
        self.instrument.write(cmd)

    def _q(self, cmd: str) -> str:
        try:
            return self.instrument.query(cmd).strip()
        except Exception:
            return ""

    def _configure_waveform_transfer(self) -> None:
        """Set up fast binary waveform transfer (WORD = 16-bit signed)."""
        self._w(":WAVeform:FORMat WORD")       # 16-bit signed integers
        self._w(":WAVeform:BYTeorder LSBFirst") # little-endian
        self._w(":WAVeform:UNSigned 0")        # signed
        self._w(":WAVeform:POINts:MODE RAW")   # all acquired points
        depth = self.settings.acquisition.depth
        self._w(f":WAVeform:POINts {depth}")
        print(f"[DATA] Waveform transfer configured  ({depth} points, WORD LE)")

    def _acquire_all_channels(self) -> None:
        enabled_channels = [
            ch for ch, cs in self.settings.channels.items() if cs.enabled
        ]
        if not enabled_channels:
            time.sleep(0.1)
            return

        # trigger a single acquisition and wait
        self._w(":DIGitize " + ",".join(f"CHANnel{c}" for c in enabled_channels))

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
            # drop oldest frame if queue full (non-blocking, keep fresh data)
            if self.data_queue.full():
                try:
                    self.data_queue.get_nowait()
                except queue.Empty:
                    pass
            self.data_queue.put_nowait(wf)


# ──────────────────────────────────────────────────────────────────────────────
# Live Plot
# ──────────────────────────────────────────────────────────────────────────────
class LivePlot:
    """Animated matplotlib plot; one subplot per enabled channel."""

    XDIVS = 10      # horizontal divisions on a Keysight scope
    YDIVS = 8       # vertical divisions

    def __init__(self, settings: ScopeSettings, data_queue: queue.Queue):
        self.settings   = settings
        self.data_queue = data_queue
        self._waveforms: dict[int, WaveformData] = {}

        enabled = [ch for ch, cs in settings.channels.items() if cs.enabled]
        if not enabled:
            enabled = list(settings.channels.keys())   # show all if none reported enabled
        self.enabled = enabled

        matplotlib.rcParams.update({
            "toolbar":       "None",
            "figure.facecolor": "#0A0A0A",
            "axes.facecolor":   "#111111",
            "axes.edgecolor":   "#333333",
            "grid.color":       "#222222",
            "text.color":       "#CCCCCC",
            "xtick.color":      "#888888",
            "ytick.color":      "#888888",
            "font.family":      "monospace",
        })

        n = len(self.enabled)
        fig_h = max(4, 2.5 * n)
        self.fig = plt.figure(figsize=(14, fig_h), facecolor="#0A0A0A")
        self.fig.canvas.manager.set_window_title("Keysight MSO-X 3104T – Live")

        gs = GridSpec(n, 1, figure=self.fig, hspace=0.08,
                      left=0.07, right=0.97, top=0.93, bottom=0.07)

        self.axes: dict[int, plt.Axes] = {}
        self.lines: dict[int, plt.Line2D] = {}

        for idx, ch in enumerate(self.enabled):
            cs    = settings.channels.get(ch, ChannelSettings(number=ch))
            color = KEYSIGHT_COLORS_DARK.get(ch, "#FFFFFF")
            ax    = self.fig.add_subplot(gs[idx])
            label = cs.label if cs.label else f"CH{ch}"

            line, = ax.plot([], [], color=color, linewidth=0.9, aa=True)
            ax.set_ylabel(f"{label}\n({cs.units}/div)", color=color,
                          fontsize=8, labelpad=4)
            ax.yaxis.label.set_color(color)
            ax.tick_params(axis="y", labelsize=7, colors=color)
            ax.tick_params(axis="x", labelsize=7)
            ax.grid(True, which="both", alpha=0.4)
            ax.minorticks_on()
            ax.set_facecolor("#0D0D0D")
            for spine in ax.spines.values():
                spine.set_edgecolor("#2A2A2A")

            # x axis only on bottom panel
            if idx < n - 1:
                ax.tick_params(labelbottom=False)

            self.axes[ch]  = ax
            self.lines[ch] = line

        acq = settings.acquisition
        x_range = acq.time_range
        self._format_time_axis(x_range)

        self.fig.suptitle(
            f"{settings.model}  ·  {acq.time_scale*1e3:.3g} ms/div  ·  "
            f"{acq.sample_rate/1e6:.2g} MSa/s",
            color="#AAAAAA", fontsize=9, x=0.5,
        )

        self.axes[self.enabled[-1]].set_xlabel(
            self._time_label(acq.time_range), color="#888888", fontsize=8
        )

    # ── helpers ───────────────────────────────────────────────────────────────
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

    # ── animation callback ────────────────────────────────────────────────────
    def _update(self, _frame):
        # drain queue, keep only most recent per channel
        try:
            while True:
                wf = self.data_queue.get_nowait()
                self._waveforms[wf.channel] = wf
        except queue.Empty:
            pass

        changed = []
        acq     = self.settings.acquisition
        scale   = self._time_scale(acq.time_range)

        for ch, wf in self._waveforms.items():
            if ch not in self.lines:
                continue
            ax   = self.axes[ch]
            line = self.lines[ch]
            cs   = self.settings.channels.get(ch, ChannelSettings(number=ch))

            t_scaled = wf.time * scale
            line.set_data(t_scaled, wf.voltage)

            # auto-scale y to ±(YDIVS/2) * scale_per_div with some padding
            half_range = (self.YDIVS / 2) * cs.scale
            y_ctr      = cs.offset
            ax.set_ylim(y_ctr - half_range * 1.05, y_ctr + half_range * 1.05)
            ax.set_xlim(t_scaled[0], t_scaled[-1])
            changed.append(line)

        return changed

    def start(self, interval_ms: int = 80) -> None:
        self._anim = animation.FuncAnimation(
            self.fig, self._update, interval=interval_ms,
            blit=True, cache_frame_data=False,
        )
        plt.show()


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
            target_fps=fps,
        )
        self.data.start()

    def run(self) -> None:
        settings = self.ctrl.settings
        plot     = LivePlot(settings, self._data_queue)
        try:
            plot.start()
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
        self.ctrl.send_command(":AUToscale")
        time.sleep(2.5)
        self.ctrl.refresh_settings()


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
