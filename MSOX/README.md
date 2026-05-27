# scope_stream

A live-streaming oscilloscope UI for the **Keysight MSO-X 3104T**, built in Python with PyVISA and Matplotlib. Streams waveforms continuously over HiSLIP, controls all scope settings via SCPI, and displays everything in a dark-themed Tk window — no Keysight software required.

---

## Requirements

```
Python 3.10+
pip install pyvisa pyvisa-py matplotlib numpy
```


## Quick Start

1. Connect the scope to your network (or USB).
2. Set the two resource strings near the top of `scope_stream.py`:

```python
RESOURCE_DATA    = "TCPIP::msox.local::hislip0::INSTR"   # waveform streaming
RESOURCE_CONTROL = "TCPIP::msox.local::inst0::INSTR"      # settings R/W
```

Replace `msox.local` with your scope's mDNS hostname or IP address.

3. Run:

```bash
python scope_stream.py
```

The app connects, reads all current scope settings, and starts streaming immediately.

---

## Architecture

The app uses **two dedicated VISA connections** running in background threads:

```
┌─────────────────────┐     callbacks      ┌──────────────────────────┐
│   ControlThread     │ ─────────────────► │      ScopeWindow (Tk)    │
│  inst0 (SCPI R/W)   │                    │  + LivePlot (Matplotlib)  │
│  ESR polling 0.5s   │                    └──────────────────────────┘
│  ATOMIC compound    │                                ▲
│  queries            │                                │ callbacks
└─────────────────────┘                    ┌──────────────────────────┐
                                           │     DataThread           │
                                           │   hislip0 (HiSLIP)       │
                                           │  2000-pt live streaming  │
                                           │  MAX-res on STOP/SINGLE  │
                                           └──────────────────────────┘
```

**ControlThread** (`inst0`) — handles all settings read/write. Uses a command queue so the UI never blocks. Supports *ATOMIC compound queries* (`set_cmd;query_cmd?` in one message) to eliminate race conditions. Polls the ESR register every 500 ms to detect front-panel changes.

**DataThread** (`hislip0`) — streams waveforms over HiSLIP. State machine: `RUNNING` (2000-point continuous loop) → `STOPPED` (MAX-resolution single capture) → `SINGLE` (one shot, auto-STOP). Parses preamble for per-channel scale/offset and notifies the UI when settings drift.

**LivePlot** — Matplotlib figure embedded in Tk. Pre-creates 4 axes; redistributes layout dynamically as channels are toggled. Two display modes: Split (stacked per-channel) and Combined (twinx overlay with independent Y scales).

---

## Features

| Section | Controls |
|---------|----------|
| **Acquisition** | RUN / STOP / SINGLE buttons · AUTOSCALE |
| **Horizontal** | Time/div (2 ns – 1 s, 26 steps) · Delay offset |
| **Channels 1–4** | Enable · V/div · Coupling · Offset · Label · Probe ratio · BW limit |
| **Trigger** | Source · Type (EDGE / GLITCH / PATTERN) · Slope · Level (slider + entry) · Coupling · Mode · Force Trigger |
| **Measure** | 14 measurement types · 7-value stats (current / mean / min / max / stddev / count) · 2 s auto-refresh · Cursors (OFF / MANual / TRACk / WAVeform) |
| **Plotting** | Split ↔ Combined view · Rectangle zoom select · Zoom / Pan buttons · Manual X/Y limits |
| **Tools** | SCPI command console · ESR bit monitor · Error queue reader |
| **Save Data** | MAX-resolution multi-channel CSV snapshot · Continuous stream CSV · PNG screenshot |

---

## Keyboard Shortcuts

All hotkeys are suppressed when a text entry widget has focus.

| Key | Action |
|-----|--------|
| `Space` | Toggle RUN ↔ STOP |
| `s` | Single acquisition |
| `a` | Autoscale |
| `v` | Toggle Split ↔ Combined view |
| `z` | Toggle rectangle zoom select |
| `r` | Reset view (return to autoscale) |
| `1` `2` `3` `4` | Expand / collapse CH1–CH4 section |
| `Shift+1` `Shift+2` `Shift+3` `Shift+4` | Toggle CH1–CH4 on / off |
| `←` `→` | Zoom X out / in |
| `↑` `↓` | Zoom Y in / out |
| `Shift+←` `Shift+→` | Pan X left / right |
| `Shift+↑` `Shift+↓` | Pan Y up / down |
| `PgUp` / `PgDn` | Scroll control panel |
| Mouse wheel | Scroll control panel |

---

## Plot Modes

**Split mode** (default) — each channel occupies its own horizontal strip. Y-axis is scaled and labeled independently (mV / V / μV / mA / A based on V/div setting). X-axis is shared.

**Combined mode** (`v` key or PLOTTING section button) — all channels overlaid on one plot area. Each channel gets its own `twinx()` axis with a color-coded left spine (stacked outward at 30 pt intervals). Y scales are independent. A legend in the upper-right identifies each channel with its unit.

---

## Save & Export

**CSV snapshot** — saves all enabled channels to a single CSV file (`scope_YYYYMMDD_HHMMSS.csv`) with columns `Time(s), CH1(V), CH2(V), ...`. Available when STOPPED.

**Auto-save on SINGLE** — optional checkbox; automatically saves a CSV each time a SINGLE acquisition completes.

**PNG screenshot** — saves the current plot view to `scope_YYYYMMDD_HHMMSS.png` at 150 DPI with the dark background preserved.

**Stream CSV** — continuously appends waveform frames to per-channel CSV files while running. Useful for long-duration captures.

All files go to a configurable directory (default: `./WAVEFORMS`).

---

## Configuration

At the top of `scope_stream.py`:

| Constant | Default | Description |
|----------|---------|-------------|
| `RESOURCE_DATA` | `TCPIP::msox.local::hislip0::INSTR` | VISA address for waveform streaming |
| `RESOURCE_CONTROL` | `TCPIP::msox.local::inst0::INSTR` | VISA address for settings R/W |
| `CONTROL_POLL_INTERVAL` | `0.5` s | How often to poll ESR for front-panel changes |
| `STREAMING_POINTS` | `2000` | Waveform points in RUN mode (lower = faster updates) |

---

## v1.1 Roadmap

- Trigger level slider debounce (reduce SCPI traffic during slider drag)
- ATOMIC command deduplication (drop stale settings commands when UI changes rapidly)
- VISA disconnect/reconnect recovery
- 30 fps animation cap (reduce CPU when scope is idle)
