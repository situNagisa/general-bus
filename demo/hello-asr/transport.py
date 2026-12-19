import asyncio
import queue
import struct
import sys

RATE = 16000
SERVICE = "67750003-48c1-4c88-9a73-754200000001"
AUDIO = "67750003-48c1-4c88-9a73-754200000002"
WIFI_CONFIG = "67750003-48c1-4c88-9a73-754200000003"


class AudioChunks:
    def __init__(self, output, seconds):
        self.output = output
        self.size = int(seconds * RATE) * 2
        self.pending = bytearray()
        self.expected = None
        self.position = 0
        self.start = 0
        self.gaps = 0

    def reset(self):
        self.pending.clear()
        self.expected = None
        while True:
            try:
                self.output.get_nowait()
            except queue.Empty:
                break

    def feed(self, index, pcm):
        if not pcm or len(pcm) % 2:
            raise ValueError("Invalid PCM payload")
        if self.expected is not None and index != self.expected:
            gap = (index - self.expected) & 0xFFFFFFFF
            self.position += gap if gap < 0x80000000 else 0
            self.pending.clear()
            self.gaps += 1
            if self.gaps == 1 or self.gaps % 100 == 0:
                print(f"Audio discontinuity ({self.gaps}); discarding incomplete speech chunk", file=sys.stderr)
        if not self.pending:
            self.start = self.position
        self.expected = (index + len(pcm) // 2) & 0xFFFFFFFF
        self.position += len(pcm) // 2
        self.pending.extend(pcm)
        while len(self.pending) >= self.size:
            item = (self.start, bytes(self.pending[:self.size]))
            try:
                self.output.put_nowait(item)
            except queue.Full:
                try:
                    self.output.get_nowait()
                except queue.Empty:
                    pass
                self.output.put_nowait(item)
                print("Inference lag: skipped oldest queued audio", file=sys.stderr)
            del self.pending[:self.size]
            self.start += self.size // 2


async def open_wifi(args):
    reader, writer = await asyncio.wait_for(asyncio.open_connection(args.host, args.port), 2)
    try:
        header = await asyncio.wait_for(reader.readexactly(12), 2)
        if struct.unpack("<4sIHH", header) != (b"ASR1", RATE, 1, 16):
            raise ValueError("Unsupported Wi-Fi audio format")
        return reader, writer
    except BaseException:
        writer.close()
        await writer.wait_closed()
        raise


async def wifi_stream(pair, audio, stopped):
    reader, writer = pair
    audio.reset()
    print("Audio transport: Wi-Fi", flush=True)
    try:
        while not stopped.is_set():
            index, count = struct.unpack("<IH", await asyncio.wait_for(reader.readexactly(6), 3))
            if not 1 <= count <= 320:
                raise ValueError("Invalid Wi-Fi audio frame")
            audio.feed(index, await asyncio.wait_for(reader.readexactly(count * 2), 3))
    finally:
        writer.close()
        await writer.wait_closed()


async def find_microphone(args):
    from bleak import BleakScanner
    device = await BleakScanner.find_device_by_filter(
        lambda device, adv: (device.address.lower() == args.address.lower()) if args.address
        else SERVICE in adv.service_uuids, timeout=5)
    if device is None:
        raise ConnectionError("BLE microphone not found")
    return device


def windows_hotspot():
    from winrt.windows.networking.connectivity import NetworkInformation
    from winrt.windows.networking.networkoperators import NetworkOperatorTetheringManager, TetheringOperationalState

    profile = NetworkInformation.get_internet_connection_profile()
    if profile is None:
        raise ConnectionError("No active Internet connection. Use --provision manual for a different hotspot.")
    manager = NetworkOperatorTetheringManager.create_from_connection_profile(profile)
    if manager.tethering_operational_state != TetheringOperationalState.ON:
        raise ConnectionError("Turn on Windows Mobile Hotspot (2.4 GHz) or use --provision manual")
    config = manager.get_current_access_point_configuration()
    return config.ssid, config.passphrase


def pairing_port():
    from serial.tools.list_ports import comports

    ports = [p.device for p in comports() if (p.vid, p.pid) == (0x303A, 0x1001)]
    if len(ports) != 1:
        raise ConnectionError("Connect one ESP32-S3 via USB or specify --pair-port COMx")
    return ports[0]


async def pair_over_usb(pairing, port_name, level):
    import re
    import time
    import serial
    from winrt.windows.devices.enumeration import DevicePairingKinds, DevicePairingResultStatus

    custom = pairing.custom
    kind = DevicePairingKinds.PROVIDE_PIN
    with serial.Serial(port_name, 115200, timeout=0.25) as port:
        port.reset_input_buffer()

        def requested(sender, event):
            if event.pairing_kind != kind:
                return
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                line = port.readline(512)
                match = re.search(rb"hello-asr: Bluetooth pairing PIN: ([0-9]{6})\b", line)
                if match:
                    event.accept(match[1].decode("ascii"))
                    return
                if b"Pairing input rejected" in line:
                    break

        token = custom.add_pairing_requested(requested)
        try:
            print(f"Pairing over {port_name}...", flush=True)
            result = await custom.pair_async(kind, level)
            if result.status not in (DevicePairingResultStatus.PAIRED, DevicePairingResultStatus.ALREADY_PAIRED):
                raise ConnectionError(f"Bluetooth pairing failed: {result.status.name}. Check the USB port and retry.")
        finally:
            custom.remove_pairing_requested(token)


async def ensure_windows_pairing(device, port_name):
    from winrt.windows.devices.bluetooth import BluetoothLEDevice
    from winrt.windows.devices.enumeration import DevicePairingProtectionLevel

    address = int(device.address.replace(":", ""), 16)
    level = DevicePairingProtectionLevel.ENCRYPTION_AND_AUTHENTICATION
    # WinRT can report NONE on the pairing result. Reopen to verify the stored bond.
    for attempt in range(2):
        peer = await BluetoothLEDevice.from_bluetooth_address_async(address)
        if peer is None:
            raise ConnectionError("Cannot access Bluetooth device")
        try:
            pairing = peer.device_information.pairing
            if pairing.is_paired and pairing.protection_level == level:
                return
            if attempt or pairing.is_paired or peer.name != "gbus-hello-asr":
                raise ConnectionError("Cannot verify authenticated pairing. Check the device in Windows Bluetooth settings.")
            await pair_over_usb(pairing, port_name or pairing_port(), level)
        finally:
            peer.close()


async def provision(args, ssid=None, password=None):
    from bleak import BleakClient
    from ipaddress import IPv4Address

    device = await find_microphone(args)
    if sys.platform == "win32":
        await ensure_windows_pairing(device, args.pair_port)
    async with BleakClient(device) as client:
        # Verify access to the authenticated characteristic before sending credentials.
        if len(await client.read_gatt_char(WIFI_CONFIG)) != 4:
            raise ValueError("Unexpected provisioning response")
        if ssid is None:
            ssid, password = windows_hotspot()
        name, key = ssid.encode(), password.encode()
        if not 1 <= len(name) <= 32 or not 8 <= len(key) <= 63 or b"\0" in name + key:
            raise ValueError("Expected 1-32 SSID bytes and 8-63 passphrase bytes, without NUL")
        await client.write_gatt_char(WIFI_CONFIG, bytes([len(name)]) + name + key, response=True)
        for _ in range(40):
            await asyncio.sleep(0.5)
            ip = IPv4Address(bytes(await client.read_gatt_char(WIFI_CONFIG)))
            if not ip.is_unspecified:
                return str(ip)
    raise TimeoutError("No STA address received. Check the 2.4 GHz hotspot and password.")


async def ble_stream(args, audio, stopped):
    from bleak import BleakClient
    device = await find_microphone(args)
    audio.reset()
    def notify(_, data):
        if len(data) >= 6 and len(data) % 2 == 0:
            audio.feed(struct.unpack_from("<I", data)[0], data[4:])
    async with BleakClient(device) as client:
        await client.start_notify(AUDIO, notify)
        print("Audio transport: BLE (MTU 247 recommended)", flush=True)
        ticks = 0
        try:
            while not stopped.is_set() and client.is_connected:
                await asyncio.sleep(0.2)
                ticks += 1
                if args.transport == "auto" and ticks % 25 == 0:
                    try:
                        pair = await open_wifi(args)
                    except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError):
                        continue
                    await client.stop_notify(AUDIO)
                    return pair
        finally:
            if client.is_connected:
                await client.disconnect()
    return None


async def run_transport(args, output, stopped):
    audio = AudioChunks(output, args.seconds)
    pair = None
    while not stopped.is_set():
        try:
            if args.transport != "bt":
                try:
                    pair = pair or await open_wifi(args)
                except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError):
                    pair = None
                if pair:
                    current, pair = pair, None
                    try:
                        await wifi_stream(current, audio, stopped)
                    except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError) as error:
                        print(f"Wi-Fi disconnected: {error}", file=sys.stderr)
                    if stopped.is_set():
                        break
            if args.transport != "wifi":
                pair = await ble_stream(args, audio, stopped)
                if pair:
                    continue
        except Exception as error:
            print(f"Transport retry: {error}", file=sys.stderr)
        await asyncio.sleep(1)
    if pair:
        pair[1].close()
        await pair[1].wait_closed()


def receive(args, chunks, failures, stopped):
    try:
        asyncio.run(run_transport(args, chunks, stopped))
    except Exception as error:
        failures.put(error)
        stopped.set()
