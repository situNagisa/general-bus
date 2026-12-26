import argparse
from collections import deque
import queue
import sys
import threading
import time

from transport import ImuBuffer, provision, receive, run_async


class PlotSeries:
    """Stores raw scaled IMU samples over a sliding time window; no filtering."""

    def __init__(self, seconds: float):
        self.seconds = seconds
        self.t_us = deque()
        self.ax = deque()
        self.ay = deque()
        self.az = deque()
        self.gx = deque()
        self.gy = deque()
        self.gz = deque()
        self.hx = deque()
        self.hy = deque()
        self.hz = deque()
        self.roll = deque()
        self.pitch = deque()
        self.yaw = deque()
        self.last_t_us = None
        self.latest = None

    def clear(self):
        for name in ("t_us", "ax", "ay", "az", "gx", "gy", "gz", "hx", "hy", "hz", "roll", "pitch", "yaw"):
            getattr(self, name).clear()
        self.last_t_us = None
        self.latest = None

    def append_nan(self, t_us: int):
        nan = float("nan")
        self.t_us.append(t_us)
        self.ax.append(nan)
        self.ay.append(nan)
        self.az.append(nan)
        self.gx.append(nan)
        self.gy.append(nan)
        self.gz.append(nan)
        self.hx.append(nan)
        self.hy.append(nan)
        self.hz.append(nan)
        self.roll.append(nan)
        self.pitch.append(nan)
        self.yaw.append(nan)

    def push(self, sample):
        # Reset window on board reboot / timestamp wrap backwards.
        if self.last_t_us is not None and sample.timestamp_us < self.last_t_us:
            self.clear()
        if sample.gap_before > 0 and self.last_t_us is not None:
            self.append_nan(self.last_t_us)
        self.t_us.append(sample.timestamp_us)
        self.ax.append(sample.ax)
        self.ay.append(sample.ay)
        self.az.append(sample.az)
        self.gx.append(sample.gx)
        self.gy.append(sample.gy)
        self.gz.append(sample.gz)
        self.hx.append(sample.hx)
        self.hy.append(sample.hy)
        self.hz.append(sample.hz)
        self.roll.append(sample.roll)
        self.pitch.append(sample.pitch)
        self.yaw.append(sample.yaw)
        self.last_t_us = sample.timestamp_us
        self.latest = sample

        cutoff = sample.timestamp_us - int(self.seconds * 1_000_000)
        while self.t_us and self.t_us[0] < cutoff:
            for name in ("t_us", "ax", "ay", "az", "gx", "gy", "gz", "hx", "hy", "hz", "roll", "pitch", "yaw"):
                getattr(self, name).popleft()

    def relative_times(self):
        import numpy as np
        if not self.t_us:
            return np.empty(0, dtype=np.float64)
        newest = self.t_us[-1]
        return (np.asarray(self.t_us, dtype=np.float64) - newest) * 1e-6


def _expand_limits(values, floor_min: float, floor_max: float):
    import numpy as np
    if len(values) == 0:
        return floor_min, floor_max
    arr = np.asarray(values, dtype=np.float64)
    finite = arr[np.isfinite(arr)]
    if finite.size == 0:
        return floor_min, floor_max
    lo = min(floor_min, float(finite.min()))
    hi = max(floor_max, float(finite.max()))
    pad = (hi - lo) * 0.05 if hi > lo else 1.0
    if lo < floor_min:
        lo -= pad
    if hi > floor_max:
        hi += pad
    return lo, hi


def create_figure(seconds: float, show_mag: bool):
    import matplotlib.pyplot as plt

    rows = 4 if show_mag else 3
    fig, axes = plt.subplots(rows, 1, sharex=True, figsize=(10, 2.6 * rows))
    fig.suptitle("JY901B Real-Time IMU (Raw WIT scaling, no extra filtering)")

    ax_acc, ax_gyro, ax_rpy = axes[0], axes[1], axes[2]
    colors = ("#d62728", "#2ca02c", "#1f77b4")

    acc_lines = [ax_acc.plot([], [], color=c, linewidth=1.1, label=lbl)[0] for c, lbl in zip(colors, ("Ax", "Ay", "Az"))]
    ax_acc.set_ylabel("Accel (g)")
    ax_acc.set_ylim(-2.5, 2.5)
    ax_acc.grid(True, alpha=0.3)
    ax_acc.legend(loc="upper left", ncol=3, fontsize=8)

    gyro_lines = [ax_gyro.plot([], [], color=c, linewidth=1.1, label=lbl)[0] for c, lbl in zip(colors, ("Gx", "Gy", "Gz"))]
    ax_gyro.set_ylabel("Gyro (deg/s)")
    ax_gyro.set_ylim(-250.0, 250.0)
    ax_gyro.grid(True, alpha=0.3)
    ax_gyro.legend(loc="upper left", ncol=3, fontsize=8)

    rpy_lines = [ax_rpy.plot([], [], color=c, linewidth=1.1, label=lbl)[0] for c, lbl in zip(colors, ("Roll", "Pitch", "Yaw"))]
    ax_rpy.set_ylabel("Euler (deg)")
    ax_rpy.set_ylim(-185.0, 185.0)
    ax_rpy.grid(True, alpha=0.3)
    ax_rpy.legend(loc="upper left", ncol=3, fontsize=8)

    mag_lines = None
    ax_mag = None
    if show_mag:
        ax_mag = axes[3]
        mag_lines = [ax_mag.plot([], [], color=c, linewidth=1.1, label=lbl)[0] for c, lbl in zip(colors, ("Hx", "Hy", "Hz"))]
        ax_mag.set_ylabel("Mag (LSB)")
        ax_mag.set_ylim(-1000.0, 1000.0)
        ax_mag.grid(True, alpha=0.3)
        ax_mag.legend(loc="upper left", ncol=3, fontsize=8)

    axes[-1].set_xlabel("Time relative to newest sample (s)")
    axes[-1].set_xlim(-seconds, 0.0)
    fig.tight_layout(rect=(0, 0, 1, 0.96))

    return {
        "fig": fig,
        "axes": axes,
        "ax_acc": ax_acc,
        "ax_gyro": ax_gyro,
        "ax_rpy": ax_rpy,
        "ax_mag": ax_mag,
        "acc_lines": acc_lines,
        "gyro_lines": gyro_lines,
        "rpy_lines": rpy_lines,
        "mag_lines": mag_lines,
    }


def update_figure(ui, series: PlotSeries, buffer: ImuBuffer):
    t = series.relative_times()
    if len(t) > 0:
        for line, data in zip(ui["acc_lines"], (series.ax, series.ay, series.az)):
            line.set_data(t, data)
        for line, data in zip(ui["gyro_lines"], (series.gx, series.gy, series.gz)):
            line.set_data(t, data)
        for line, data in zip(ui["rpy_lines"], (series.roll, series.pitch, series.yaw)):
            line.set_data(t, data)
        ui["ax_acc"].set_ylim(*_expand_limits([*series.ax, *series.ay, *series.az], -2.5, 2.5))
        ui["ax_gyro"].set_ylim(*_expand_limits([*series.gx, *series.gy, *series.gz], -250.0, 250.0))
        if ui["mag_lines"] is not None:
            for line, data in zip(ui["mag_lines"], (series.hx, series.hy, series.hz)):
                line.set_data(t, data)
            ui["ax_mag"].set_ylim(*_expand_limits([*series.hx, *series.hy, *series.hz], -1000.0, 1000.0))

    latest = series.latest
    ui["fig"].suptitle(f"JY901B [{buffer.link}]")
    if latest is not None:
        ui["ax_acc"].set_title(f"acc[g]: {latest.ax:+.3f}, {latest.ay:+.3f}, {latest.az:+.3f}", fontsize=9, loc="right")
        ui["ax_gyro"].set_title(f"gyro[deg/s]: {latest.gx:+.2f}, {latest.gy:+.2f}, {latest.gz:+.2f}", fontsize=9, loc="right")
        ui["ax_rpy"].set_title(f"RPY[deg]: {latest.roll:+.2f}, {latest.pitch:+.2f}, {latest.yaw:+.2f}", fontsize=9, loc="right")
        if ui["ax_mag"] is not None:
            ui["ax_mag"].set_title(f"mag[LSB]: {latest.hx:+d}, {latest.hy:+d}, {latest.hz:+d}", fontsize=9, loc="right")


def run_no_gui(samples, failures, stopped, show_mag: bool):
    print("Listening (no-gui). Ctrl+C to stop.", flush=True)
    while not stopped.is_set():
        if not failures.empty():
            raise failures.get()
        try:
            sample = samples.get(timeout=0.2)
        except queue.Empty:
            continue
        line = (
            f"seq={sample.seq} t={sample.timestamp_us / 1e6:.3f}s | "
            f"acc[g] {sample.ax:+.3f} {sample.ay:+.3f} {sample.az:+.3f} | "
            f"gyro[deg/s] {sample.gx:+.2f} {sample.gy:+.2f} {sample.gz:+.2f} | "
            f"RPY[deg] {sample.roll:+.2f} {sample.pitch:+.2f} {sample.yaw:+.2f}"
        )
        if show_mag:
            line += f" | mag[LSB] {sample.hx:+d} {sample.hy:+d} {sample.hz:+d}"
        print(line, flush=True)


def run_gui(samples, buffer: ImuBuffer, failures, stopped, seconds: float, show_mag: bool):
    import matplotlib.pyplot as plt

    plt.ion()
    ui = create_figure(seconds, show_mag)
    fig = ui["fig"]
    series = PlotSeries(seconds)
    plt.show(block=False)

    while plt.fignum_exists(fig.number) and not stopped.is_set():
        if not failures.empty():
            raise failures.get()
        drained = 0
        while drained < 256:
            try:
                series.push(samples.get_nowait())
                drained += 1
            except queue.Empty:
                break
        update_figure(ui, series, buffer)
        fig.canvas.draw_idle()
        fig.canvas.flush_events()
        time.sleep(0.03)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Receive and visualize live JY901B IMU data from ESP32-S3")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=3333)
    parser.add_argument("--transport", choices=("auto", "wifi", "bt"), default="auto")
    parser.add_argument("--address", help="BLE device address")
    parser.add_argument("--provision", nargs="?", const="auto", choices=("auto", "manual"),
                        help="Provision over paired BLE using Windows Mobile Hotspot or manual prompts")
    parser.add_argument("--pair-port", help="Windows USB serial port for first BLE pairing (default: detect ESP32-S3)")
    parser.add_argument("--seconds", type=float, default=10.0, help="Visible time window in seconds (1..60)")
    parser.add_argument("--mag", action="store_true", help="Show raw magnetic field subplot (0x3a..0x3c)")
    parser.add_argument("--no-gui", action="store_true", help="Print decoded values to console instead of plotting")
    args = parser.parse_args()

    if args.pair_port and (not args.provision or sys.platform != "win32"):
        parser.error("--pair-port requires --provision on Windows")
    if args.provision and args.transport == "bt":
        parser.error("--provision requires auto or wifi transport")
    if not 1.0 <= args.seconds <= 60.0:
        parser.error("--seconds must be in 1..60")

    if args.provision:
        from getpass import getpass
        from bleak.exc import BleakError
        credentials = ()
        if args.provision == "manual" or sys.platform != "win32":
            if not sys.stdin.isatty():
                parser.error("Manual provisioning requires an interactive terminal")
            credentials = (input("Hotspot SSID: "), getpass("Hotspot password: "))
        try:
            args.host = run_async(provision(args, *credentials))
        except (OSError, ValueError, BleakError, ImportError) as error:
            raise SystemExit(f"BLE provisioning failed: {error}") from error
        del credentials
        print(f"STA connected: {args.host}", flush=True)

    samples = queue.Queue(maxsize=1024)
    buffer = ImuBuffer(samples)
    failures = queue.Queue()
    stopped = threading.Event()
    receiver = threading.Thread(target=receive, args=(args, buffer, failures, stopped), daemon=True)
    receiver.start()

    try:
        if args.no_gui:
            run_no_gui(samples, failures, stopped, args.mag)
        else:
            run_gui(samples, buffer, failures, stopped, args.seconds, args.mag)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        stopped.set()
        receiver.join(timeout=8)


if __name__ == "__main__":
    main()
