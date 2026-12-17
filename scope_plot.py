#!/usr/bin/env python3
"""
scope_plot.py — PC-side plotter for scope-lite (NUCLEO-G431KB)

Frame format (all little-endian):
  0xAA 0x55 | N:u16 | fs:u32 | trig:u16 | vdiv:u16 | N×u16 samples | chk:u16
  chk = sum(samples) % 65536

Controls:
  [ / ]        zoom time window in/out
  ← / →        pan (enters pause)
  space        pause / resume
  Sample rate  hardware pot on PB1

Usage:
  python scope_plot.py --port COM3          # Windows ST-LINK VCP
  python scope_plot.py --port /dev/ttyACM0  # Linux
  python scope_plot.py --simulate           # test without board
  python scope_plot.py --port COM3 --csv out.csv
"""

import argparse
import struct
import sys
import math
import csv
from datetime import datetime

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation

ADC_VREF   = 3.3
ADC_BITS   = 12
ADC_COUNTS = (1 << ADC_BITS) - 1   # 4095


# ---------------------------------------------------------------------------
# Frame I/O
# ---------------------------------------------------------------------------

def read_frame(port):
    """
    Read one valid frame from `port` without blocking the UI.
    Returns (samples_V: ndarray, fs_hz: int) or None if no frame ready.
    """
    # Resync: scan for magic — give up after 4096 bytes with no frame
    prev = 0x00
    for _ in range(4096):
        if port.in_waiting == 0:
            return None           # no data right now; let the event loop breathe
        b = port.read(1)
        if not b:
            return None
        cur = b[0]
        if prev == 0xAA and cur == 0x55:
            break
        prev = cur
    else:
        return None               # never found magic in 4096 bytes

    # Read the rest of the frame with a generous wall-clock timeout
    deadline = 3.0   # seconds; one frame at 115200 takes ~0.36 s
    import time
    def tread(n_bytes):
        buf = bytearray()
        t0 = time.monotonic()
        while len(buf) < n_bytes:
            if time.monotonic() - t0 > deadline:
                return None
            chunk = port.read(n_bytes - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)

    hdr = tread(10)              # N:u16 + fs:u32 + trig:u16 + vdiv:u16
    if hdr is None or len(hdr) < 10:
        return None
    n, fs, trig_raw, vdiv_and_flags = struct.unpack_from('<HIHH', hdr)
    if n == 0 or n > 65535:
        return None
    edge_rising = not bool(vdiv_and_flags & 0x8000)
    snap_flag   = bool(vdiv_and_flags & 0x4000)
    vdiv_raw    = vdiv_and_flags & 0x3FFF

    raw = tread(n * 2)
    if raw is None or len(raw) < n * 2:
        return None

    chk_raw = tread(2)
    if chk_raw is None or len(chk_raw) < 2:
        return None

    samples = struct.unpack_from('<' + 'H' * n, raw)
    expected = sum(samples) & 0xFFFF
    received = struct.unpack_from('<H', chk_raw)[0]
    if expected != received:
        print(f'[warn] chk {received:#06x} != expected {expected:#06x}', file=sys.stderr)
        return None

    v = np.array(samples, dtype=np.float32) * (ADC_VREF / ADC_COUNTS)
    trig_v = trig_raw * (ADC_VREF / ADC_COUNTS)
    return v, int(fs), trig_v, vdiv_raw, edge_rising, snap_flag


def simulate_frame(n=2048, fs=340000, sim_freq=1000.0, frame_num=0):
    """Synthetic 1 kHz sine, ~3 Vpp, with a small phase advance per frame."""
    t = np.arange(n) / fs
    phase = frame_num * 0.15
    v = 1.5 + 1.4 * np.sin(2.0 * math.pi * sim_freq * t + phase)
    v += np.random.normal(0, 0.01, n).astype(np.float32)
    return v.astype(np.float32), fs, 1.65, 2048, True, False


# ---------------------------------------------------------------------------
# Measurements
# ---------------------------------------------------------------------------

def compute_stats(v, fs):
    vmax = float(v.max())
    vmin = float(v.min())
    vpp  = vmax - vmin
    vmean = float(v.mean())
    vrms  = float(np.sqrt(np.mean(v.astype(np.float64) ** 2)))

    # Frequency via zero-crossings of AC-coupled signal
    ac = v - vmean
    signs = np.sign(ac)
    signs[signs == 0] = 1          # treat exactly-zero as positive
    crossings = np.where(np.diff(signs) != 0)[0]
    if len(crossings) >= 2:
        # each half-period spans two successive crossings
        half_periods = np.diff(crossings).astype(np.float64) / fs
        freq_hz = 1.0 / (2.0 * float(np.median(half_periods)))
    else:
        freq_hz = 0.0

    mid = (vmax + vmin) / 2.0
    duty = float(np.mean(v > mid)) * 100.0

    return vpp, vmean, vrms, freq_hz, duty


# ---------------------------------------------------------------------------
# CSV helper
# ---------------------------------------------------------------------------

class CsvSink:
    def __init__(self, path):
        self._f = open(path, 'w', newline='')
        self._w = csv.writer(self._f)
        self._w.writerow(['frame', 'timestamp', 'fs_hz', 'index', 'voltage_V'])

    def write(self, frame_num, fs, v):
        ts = datetime.now().isoformat()
        for i, val in enumerate(v):
            self._w.writerow([frame_num, ts, fs, i, f'{float(val):.5f}'])

    def close(self):
        self._f.close()


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def parse_args():
    p = argparse.ArgumentParser(description='scope-lite PC plotter')
    p.add_argument('--port',     default=None,  help='Serial port (COM3, /dev/ttyACM0 …)')
    p.add_argument('--baud',     type=int, default=921600)
    p.add_argument('--simulate', action='store_true', help='Run without board')
    p.add_argument('--csv',      default=None,  help='Append frames to CSV file')
    p.add_argument('--sim-freq', type=float, default=1000.0,
                   help='Simulated signal frequency in Hz (default 1000)')
    return p.parse_args()


def main():
    args = parse_args()

    if not args.simulate and args.port is None:
        print('error: supply --port or --simulate', file=sys.stderr)
        sys.exit(1)

    port = None
    if not args.simulate:
        import serial
        port = serial.Serial(args.port, args.baud, timeout=2.0,
                             dsrdtr=False, rtscts=False)
        port.dtr = False   # prevent ST-LINK from resetting the target on port open
        print(f'Opened {args.port} @ {args.baud} baud')

    sink = CsvSink(args.csv) if args.csv else None

    # --- build figure ---
    matplotlib.rcParams['toolbar'] = 'toolbar2'
    fig, axes = plt.subplots(2, 1, figsize=(11, 7),
                             gridspec_kw={'height_ratios': [4, 1]})
    fig.patch.set_facecolor('#1a1a1a')
    ax, ax_txt = axes

    for a in axes:
        a.set_facecolor('#111111')
        for sp in a.spines.values():
            sp.set_color('#444444')
        a.tick_params(colors='#aaaaaa')

    ax.set_xlabel('Time (ms)', color='#aaaaaa')
    ax.set_ylabel('Voltage (V)', color='#aaaaaa')
    ax.set_ylim(-0.1, 3.4)
    ax.set_xlim(0, 6.0)          # ~6 ms for 2048 @ 340 kS/s
    ax.yaxis.set_major_locator(matplotlib.ticker.MultipleLocator(0.5))
    ax.grid(color='#2a2a2a', linewidth=0.5)
    ax_txt.axis('off')

    line, = ax.plot([], [], color='#00ff88', linewidth=0.9)
    stats_text = ax_txt.text(
        0.01, 0.5, '',
        transform=ax_txt.transAxes,
        fontfamily='monospace', fontsize=9,
        color='#cccccc', verticalalignment='center'
    )

    # trigger level line
    trig_line = ax.axhline(y=1.65, color='#ff8800', linestyle='--', linewidth=1.0, visible=True)

    # crosshair cursors
    vline = ax.axvline(x=0, color='#00cfff', linestyle='--', linewidth=0.8, visible=False)
    hline = ax.axhline(y=0, color='#ffff00', linestyle='--', linewidth=0.8, visible=False)
    cur_label = ax.text(
        0.01, 0.97, '', transform=ax.transAxes,
        fontsize=8, color='#ffffff', verticalalignment='top',
        fontfamily='monospace',
        bbox=dict(facecolor='#1a1a1a', alpha=0.7, pad=2, edgecolor='none')
    )

    state = {'frame': 0, 'dropped': 0, 'n_disp': None,
             't_offset': 0, 'paused': False, 'last_frame': None,
             'edge_rising': True, 'center': 1.65}

    def on_key_press(event):
        n_max = 1024
        cur   = state['n_disp'] or n_max
        step  = max(1, cur // 8)
        if event.key == ']':
            state['n_disp']   = min(n_max, cur * 2)
            state['t_offset'] = 0
        elif event.key == '[':
            state['n_disp']   = max(8, cur // 2)
            state['t_offset'] = 0
        elif event.key == 'right':
            state['t_offset'] += step
            state['paused']    = True
        elif event.key == 'left':
            state['t_offset']  = max(0, state['t_offset'] - step)
            state['paused']    = True
        elif event.key == ' ':
            state['paused'] = not state['paused']
            if not state['paused']:
                state['t_offset'] = 0

    fig.canvas.mpl_connect('key_press_event', on_key_press)

    def on_mouse_move(event):
        if event.inaxes is not ax or event.xdata is None:
            vline.set_visible(False)
            hline.set_visible(False)
            cur_label.set_text('')
        else:
            vline.set_xdata([event.xdata])
            hline.set_ydata([event.ydata])
            vline.set_visible(True)
            hline.set_visible(True)
            cur_label.set_text(f't = {event.xdata:.4f} ms    V = {event.ydata:.4f} V')
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect('motion_notify_event', on_mouse_move)

    def update(_):
        if not state['paused']:
            if args.simulate:
                result = simulate_frame(frame_num=state['frame'],
                                        sim_freq=args.sim_freq)
            else:
                result = read_frame(port)

            if result is not None:
                state['last_frame'] = result
                state['edge_rising'] = result[4]
                state['frame'] += 1
                if state['frame'] == 1:               # auto-center on first frame
                    state['center'] = float(result[0].mean())
                elif result[5]:                       # button: snap to trigger level
                    state['center'] = float(result[2])
            else:
                state['dropped'] += 1
        else:
            # Keep draining serial buffer so firmware never blocks on TX
            if port and port.in_waiting:
                port.read(port.in_waiting)

        if state['last_frame'] is None:
            return

        v_full, fs, trig_v, vdiv_raw, _, _snap = state['last_frame']
        n_disp  = state['n_disp'] or len(v_full)
        n_disp  = min(n_disp, len(v_full))
        t_off   = max(0, min(state['t_offset'], len(v_full) - n_disp))
        v  = v_full[t_off : t_off + n_disp]
        n  = len(v)
        t_ms = (np.arange(n, dtype=np.float32) + t_off) / fs * 1000.0

        line.set_data(t_ms, v)
        line.set_marker('o' if n_disp <= 64 else '')
        line.set_markersize(4)
        ax.set_xlim(float(t_ms[0]), float(t_ms[-1]))
        fig.suptitle('scope-lite  [PAUSED]' if state['paused'] else 'scope-lite',
                     color='#ffffff', fontsize=11)
        trig_line.set_ydata([trig_v])

        # V/div: exponential — pot CCW = ±0.1V (zoomed in), CW = ±1.65V (full range)
        half_span = 0.1 * (1.65 / 0.1) ** (vdiv_raw / 4095.0)
        half_span = max(0.1, min(1.65, half_span))
        center = state['center']        # snapped to signal mean via BTN_EDGE
        ax.set_ylim(center - half_span, center + half_span)

        if sink:
            sink.write(state['frame'], fs, v)

        vpp, vmean, vrms, freq_hz, duty = compute_stats(v, fs)
        freq_str = f'{freq_hz:.1f}Hz' if freq_hz > 0 else '---'
        win_us   = n_disp / fs * 1e6
        win_str  = f'{win_us:.0f}µs' if win_us < 1000 else f'{win_us/1000:.2f}ms'
        stats_text.set_text(
            f'  Vpp={vpp:.3f}V  '
            f'f={freq_str}  '
            f'duty={duty:.1f}%  '
            f'Vrms={vrms:.3f}V  '
            f'fs={fs/1000:.0f}kS/s  '
            f'win={win_str}  '
            f'zoom=±{half_span:.2f}V  '
            f'#{state["frame"]}  drop={state["dropped"]}'
        )
        fig.canvas.draw_idle()

    # ~50 ms interval matches the ~45 ms frame transmission time
    ani = animation.FuncAnimation(fig, update, interval=50,
                                  blit=False, cache_frame_data=False)

    fig.suptitle('scope-lite', color='#ffffff', fontsize=11)
    plt.tight_layout(rect=[0, 0, 1, 0.97])

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if sink:
            sink.close()
        if port:
            port.close()
        print(f'\nTotal frames: {state["frame"]}, dropped: {state["dropped"]}')


if __name__ == '__main__':
    main()
