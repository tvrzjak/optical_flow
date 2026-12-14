"""Živý prohlížeč SparkFun OTOS na PC: přijímá UDP z otos_forwarder.py (RPi) a kreslí rychlosti
v rámci senzoru, ω, trajektorii a stav.

    python otos_view.py [--port 12347] [--rpi 192.168.20.33] [--window 20] [--csv otos.csv]

Tlačítka: Reset (vynulovat polohu na senzoru), Kalibrace (IMU, senzor musí stát), Vymazat grafy.
"""
import argparse
import collections
import csv
import math
import os
import socket
import sys
import threading
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import otos_protocol as P  # noqa: E402

FIELDS = ['t', 'seq', 'status', 'x', 'y', 'h', 'vx', 'vy', 'w', 'vx_b', 'vy_b', 'ax', 'ay', 'alpha', 'i2c_errors']


class Receiver(threading.Thread):
    def __init__(self, port, keep, csv_path):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('', port))
        self.data = collections.deque(maxlen=keep)
        self.lock = threading.Lock()
        self.n = self.gaps = 0
        self.last_seq = None
        self.arrivals = collections.deque(maxlen=200)
        self.csv = None
        if csv_path:
            f = open(csv_path, 'w', newline='')
            self.csv = (f, csv.writer(f))
            self.csv[1].writerow(['t_pc'] + FIELDS)

    def run(self):
        while True:
            p, _ = self.sock.recvfrom(256)
            d = P.unpack(p)
            if d is None:
                continue
            now = time.time()
            with self.lock:
                if self.last_seq is not None and d['seq'] != (self.last_seq + 1) & 0xFFFFFFFF:
                    self.gaps += 1
                self.last_seq = d['seq']
                self.n += 1
                self.data.append(d)
                self.arrivals.append(now)
            if self.csv:
                self.csv[1].writerow([f'{now:.6f}'] + [d[k] for k in FIELDS])

    def snapshot(self):
        with self.lock:
            return list(self.data), list(self.arrivals), self.n, self.gaps

    def clear(self):
        with self.lock:
            self.data.clear()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=12347)
    ap.add_argument('--rpi', default='192.168.20.33', help='kam posílat příkazy reset / calib')
    ap.add_argument('--cmd-port', type=int, default=12348)
    ap.add_argument('--window', type=float, default=20.0, help='délka zobrazené historie [s]')
    ap.add_argument('--csv', help='zároveň ukládat všechny vzorky do CSV')
    a = ap.parse_args()

    rx = Receiver(a.port, keep=int(a.window * 400) + 1000, csv_path=a.csv)
    rx.start()
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    fig = plt.figure(figsize=(14, 8.5))
    fig.canvas.manager.set_window_title('OTOS – živě')
    gs = fig.add_gridspec(3, 2, width_ratios=[2.2, 1], hspace=0.35, wspace=0.18, left=0.06, right=0.98, top=0.93, bottom=0.12)
    ax_v, ax_w, ax_a = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[2, 0])
    ax_xy = fig.add_subplot(gs[:, 1])
    lines = {
        'vx_b': ax_v.plot([], [], color='#2a78d6', lw=1.2, label='vx (rámec senzoru)')[0],
        'vy_b': ax_v.plot([], [], color='#eb6834', lw=1.2, label='vy (rámec senzoru)')[0],
        'w': ax_w.plot([], [], color='#1baf7a', lw=1.2, label='ω')[0],
        'ax': ax_a.plot([], [], color='#2a78d6', lw=0.9, label='ax')[0],
        'ay': ax_a.plot([], [], color='#eb6834', lw=0.9, label='ay')[0],
    }
    path, = ax_xy.plot([], [], color='#2a78d6', lw=1.2)
    head, = ax_xy.plot([], [], color='#e34948', lw=2.5)
    for ax, lab in ((ax_v, 'rychlost [m/s]'), (ax_w, 'ω [rad/s]'), (ax_a, 'zrychlení [m/s²]')):
        ax.set_ylabel(lab, fontsize=9)
        ax.grid(True, color='#e6e6e6')
        ax.legend(loc='upper left', fontsize=8)
    ax_a.set_xlabel('čas [s]', fontsize=9)
    ax_xy.set_title('trajektorie (od posledního resetu)', fontsize=9)
    ax_xy.set_aspect('equal', adjustable='datalim')
    ax_xy.grid(True, color='#e6e6e6')
    info = fig.text(0.06, 0.965, 'čekám na data…', fontsize=10, family='monospace')

    def send(c):
        cmd.sendto(c, (a.rpi, a.cmd_port))

    buttons = []
    for i, (lab, fn) in enumerate((('Reset polohy', lambda e: send(b'reset')),
                                   ('Kalibrace IMU', lambda e: send(b'calib')),
                                   ('Vymazat grafy', lambda e: rx.clear()))):
        b = Button(fig.add_axes([0.06 + 0.13 * i, 0.02, 0.12, 0.045]), lab)
        b.on_clicked(fn)
        buttons.append(b)

    def update(_):
        data, arr, n, gaps = rx.snapshot()
        if not data:
            return []
        t_end = data[-1]['t']
        sel = [d for d in data if d['t'] >= t_end - a.window]
        t = [d['t'] - t_end for d in sel]
        for k, ln in lines.items():
            ln.set_data(t, [d[k] for d in sel])
        for ax in (ax_v, ax_w, ax_a):
            ax.set_xlim(-a.window, 0)
            ax.relim()
            ax.autoscale_view(scalex=False)
        xs, ys = [d['x'] for d in data], [d['y'] for d in data]
        path.set_data(xs, ys)
        d = data[-1]
        L = 0.05 + 0.1 * max(1e-3, max(max(xs) - min(xs), max(ys) - min(ys)))
        head.set_data([d['x'], d['x'] + L * math.cos(d['h'])], [d['y'], d['y'] + L * math.sin(d['h'])])
        ax_xy.relim()
        ax_xy.autoscale_view()
        rate = (len(arr) - 1) / (arr[-1] - arr[0]) if len(arr) > 1 and arr[-1] > arr[0] else 0.0
        info.set_text(f'{rate:5.1f} Hz  přijato {n}  mezery {gaps}  I2C chyb {d["i2c_errors"]}  | '
                      f'x {d["x"]:+.3f} y {d["y"]:+.3f} m  h {math.degrees(d["h"]):+6.1f}°  | '
                      f'v {d["vx_b"]:+.3f} {d["vy_b"]:+.3f} m/s  ω {d["w"]:+.3f} rad/s  | status: {P.status_text(d["status"])}')
        return []

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()


if __name__ == '__main__':
    main()
