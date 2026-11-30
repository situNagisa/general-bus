import argparse
import asyncio
import struct
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from bleak import BleakClient, BleakScanner

SERVICE_UUID = "67750002-48c1-4c88-9a73-754200000001"
AUDIO_UUID = "67750002-48c1-4c88-9a73-754200000002"
SAMPLE_RATE = 16000


class Waveform:
    def __init__(self, seconds):
        self.capacity = int(seconds * SAMPLE_RATE)
        self.samples = deque(maxlen=self.capacity)
        self.expected = None
        self.received = 0
        self.missing = 0
        self.invalid = 0

    def receive(self, _, data):
        if len(data) < 6 or (len(data) - 4) % 2:
            self.invalid += 1
            return
        index = struct.unpack_from("<I", data)[0]
        if self.expected is not None:
            gap = (index - self.expected) & 0xFFFFFFFF
            if gap >= 0x80000000:
                self.invalid += 1
                return
            self.missing += gap
            self.samples.extend([float("nan")] * min(gap, self.capacity))
        pcm = np.frombuffer(data, dtype="<i2", offset=4).astype(np.float32) / 32768.0
        self.samples.extend(pcm)
        self.received += len(pcm)
        self.expected = (index + len(pcm)) & 0xFFFFFFFF


async def run(args):
    waveform = Waveform(args.seconds)
    plt.ion()
    figure, axes = plt.subplots()
    line, = axes.plot([], [], linewidth=0.8)
    axes.set(xlabel="Time relative to newest sample (s)", ylabel="PCM / full scale",
             xlim=(-args.seconds, 0), ylim=(-args.scale, args.scale))
    axes.grid(True, alpha=0.3)
    axes.set_title("Scanning for INMP441...")
    plt.show(block=False)

    async def connect():
        if args.address:
            device = await BleakScanner.find_device_by_address(args.address, timeout=15)
        else:
            device = await BleakScanner.find_device_by_filter(
                lambda device, advertisement: SERVICE_UUID in advertisement.service_uuids,
                timeout=15,
            )
        if device is None:
            raise RuntimeError("INMP441 device not found")
        async with BleakClient(device) as client:
            await client.start_notify(AUDIO_UUID, waveform.receive)
            print(f"Connected: {device.address}; ATT MTU reported: {client.mtu_size}")
            try:
                while plt.fignum_exists(figure.number):
                    if not client.is_connected:
                        raise RuntimeError("BLE disconnected; restart the program to reconnect")
                    await asyncio.sleep(0.1)
            finally:
                if client.is_connected:
                    await client.stop_notify(AUDIO_UUID)

    task = asyncio.create_task(connect())
    try:
        while plt.fignum_exists(figure.number):
            if task.done():
                await task
                break
            values = np.asarray(waveform.samples, dtype=np.float32)
            x = (np.arange(len(values)) - max(0, len(values) - 1)) / SAMPLE_RATE
            line.set_data(x, values)
            axes.set_title(f"INMP441 16 kHz | received {waveform.received} | "
                           f"missing {waveform.missing} | invalid {waveform.invalid}")
            figure.canvas.draw_idle()
            figure.canvas.flush_events()
            await asyncio.sleep(0.05)
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description="Plot INMP441 PCM received over BLE")
    parser.add_argument("--address", help="Select a particular board's BLE address")
    parser.add_argument("--seconds", type=float, default=2, help="Visible window (0.1 to 10 seconds)")
    parser.add_argument("--scale", type=float, default=0.1, help="Vertical limit in normalized PCM units")
    args = parser.parse_args()
    if not 0.1 <= args.seconds <= 10 or not 0 < args.scale <= 1:
        parser.error("--seconds must be 0.1..10 and --scale must be >0 and <=1")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
