import asyncio
from dataclasses import dataclass
import queue
import struct
import sys
import time

DEVICE_NAME = "gbus-hello-imu"
SERVICE = "67750004-48c1-4c88-9a73-754200000001"
IMU_DATA = "67750004-48c1-4c88-9a73-754200000002"
WIFI_CONFIG = "67750004-48c1-4c88-9a73-754200000003"

PAYLOAD_STRUCT = struct.Struct("<Q12h")
PAYLOAD_SIZE = PAYLOAD_STRUCT.size  # 32 bytes: timestamp_us + 12x int16
HEADER_STRUCT = struct.Struct("<4sIHH")
LENGTH_STRUCT = struct.Struct("<H")

ACCEL_SCALE = 16.0 / 32768.0
GYRO_SCALE = 2000.0 / 32768.0
ANGLE_SCALE = 180.0 / 32768.0


@dataclass(frozen=True, slots=True)
class ImuSample:
    seq: int
    timestamp_us: int
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    hx: int
    hy: int
    hz: int
    roll: float
    pitch: float
    yaw: float
    gap_before: int = 0


def decode_sample(seq: int, payload: bytes, gap_before: int = 0) -> ImuSample:
    if len(payload) != PAYLOAD_SIZE:
        raise ValueError(f"Invalid IMU payload length: {len(payload)}")
    ts_us, ax, ay, az, gx, gy, gz, hx, hy, hz, roll, pitch, yaw = PAYLOAD_STRUCT.unpack(payload)
    return ImuSample(
        seq=seq,
        timestamp_us=ts_us,
        ax=ax * ACCEL_SCALE,
        ay=ay * ACCEL_SCALE,
        az=az * ACCEL_SCALE,
        gx=gx * GYRO_SCALE,
        gy=gy * GYRO_SCALE,
        gz=gz * GYRO_SCALE,
        hx=hx,
        hy=hy,
        hz=hz,
        roll=roll * ANGLE_SCALE,
        pitch=pitch * ANGLE_SCALE,
        yaw=yaw * ANGLE_SCALE,
        gap_before=gap_before,
    )


class ImuBuffer:
    def __init__(self, output):
        self.output = output
        self.expected = None
        self.link = "disconnected"

    def reset(self, link: str = "disconnected"):
        self.expected = None
        self.link = link
        while True:
            try:
                self.output.get_nowait()
            except queue.Empty:
                break

    def feed(self, seq: int, payload: bytes):
        gap = 0
        if self.expected is not None and seq != self.expected:
            delta = (seq - self.expected) & 0xFFFFFFFF
            if delta < 0x80000000:
                gap = delta
        sample = decode_sample(seq, payload, gap_before=gap)
        self.expected = (seq + 1) & 0xFFFFFFFF
        try:
            self.output.put_nowait(sample)
        except queue.Full:
            try:
                self.output.get_nowait()
            except queue.Empty:
                pass
            self.output.put_nowait(sample)


async def open_wifi(args):
    reader, writer = await asyncio.wait_for(asyncio.open_connection(args.host, args.port), 2)
    try:
        header = await asyncio.wait_for(reader.readexactly(HEADER_STRUCT.size), 2)
        magic, poll_hz, channels, bits = HEADER_STRUCT.unpack(header)
        if magic != b"IMU1" or channels != 12 or bits != 16:
            raise ValueError("Unsupported Wi-Fi IMU stream format")
        return reader, writer, poll_hz
    except BaseException:
        writer.close()
        await writer.wait_closed()
        raise


async def wifi_stream(triple, buffer: ImuBuffer, stopped):
    reader, writer, poll_hz = triple
    buffer.reset("Wi-Fi")
    print(f"IMU transport: Wi-Fi ({poll_hz} Hz)", flush=True)
    try:
        while not stopped.is_set():
            (length,) = LENGTH_STRUCT.unpack(await asyncio.wait_for(reader.readexactly(LENGTH_STRUCT.size), 3))
            if length != 4 + PAYLOAD_SIZE:
                raise ValueError(f"Invalid Wi-Fi IMU frame length: {length}")
            packet = await asyncio.wait_for(reader.readexactly(length), 3)
            buffer.feed(struct.unpack_from("<I", packet)[0], packet[4:])
    finally:
        writer.close()
        await writer.wait_closed()


async def find_sensor(args):
    from bleak import BleakScanner
    device = await BleakScanner.find_device_by_filter(
        lambda device, adv: (device.address.lower() == args.address.lower()) if args.address
        else SERVICE in adv.service_uuids, timeout=5)
    if device is None:
        raise ConnectionError("BLE IMU device not found")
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
                match = re.search(rb"Bluetooth pairing PIN: ([0-9]{6})\b", line)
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
            if attempt or pairing.is_paired or peer.name != DEVICE_NAME:
                raise ConnectionError("Cannot verify authenticated pairing. Check the device in Windows Bluetooth settings.")
            await pair_over_usb(pairing, port_name or pairing_port(), level)
        finally:
            peer.close()


async def unpair_windows_device(device):
    from winrt.windows.devices.bluetooth import BluetoothLEDevice

    address = int(device.address.replace(":", ""), 16)
    peer = await BluetoothLEDevice.from_bluetooth_address_async(address)
    if peer is None:
        return False
    try:
        pairing = peer.device_information.pairing
        if not pairing.is_paired:
            return False
        result = await pairing.unpair_async()
        print(f"Cleared stale Windows Bluetooth bond: {result.status.name}", flush=True)
        return True
    finally:
        peer.close()


def _ble_client_kwargs():
    if sys.platform == "win32":
        return {"winrt": {"use_cached_services": False}}
    return {}


async def _connect_and_provision(device, ssid, password):
    from bleak import BleakClient
    from ipaddress import IPv4Address

    async with BleakClient(device, **_ble_client_kwargs()) as client:
        if client.services.get_characteristic(WIFI_CONFIG) is None:
            raise LookupError(f"Characteristic {WIFI_CONFIG} not found")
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


async def provision(args, ssid=None, password=None):
    from bleak.exc import BleakError

    device = await find_sensor(args)
    for attempt in range(2):
        if sys.platform == "win32":
            await ensure_windows_pairing(device, args.pair_port)
        try:
            return await _connect_and_provision(device, ssid, password)
        except (LookupError, OSError, BleakError) as error:
            stale_cache = isinstance(error, LookupError) or getattr(error, "winerror", None) == -2147418113
            if sys.platform == "win32" and attempt == 0 and stale_cache and await unpair_windows_device(device):
                await asyncio.sleep(1.0)
                continue
            raise


async def ble_stream(args, buffer: ImuBuffer, stopped):
    from bleak import BleakClient
    from bleak.exc import BleakError
    device = await find_sensor(args)
    buffer.reset("BLE")

    def notify(_, data):
        if len(data) == 4 + PAYLOAD_SIZE:
            buffer.feed(struct.unpack_from("<I", data)[0], bytes(data[4:]))

    for attempt in range(2):
        try:
            async with BleakClient(device, **_ble_client_kwargs()) as client:
                if client.services.get_characteristic(IMU_DATA) is None:
                    raise LookupError(f"Characteristic {IMU_DATA} not found")
                await client.start_notify(IMU_DATA, notify)
                print(f"IMU transport: BLE (ATT MTU {client.mtu_size})", flush=True)
                next_wifi = time.monotonic() + 5
                try:
                    while not stopped.is_set() and client.is_connected:
                        await asyncio.sleep(0.2)
                        if args.transport == "auto" and time.monotonic() >= next_wifi:
                            next_wifi = time.monotonic() + 5
                            try:
                                triple = await open_wifi(args)
                            except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError):
                                continue
                            await client.stop_notify(IMU_DATA)
                            return triple
                finally:
                    if client.is_connected:
                        await client.disconnect()
            return None
        except (LookupError, OSError, BleakError) as error:
            stale_cache = isinstance(error, LookupError) or getattr(error, "winerror", None) == -2147418113
            if sys.platform == "win32" and attempt == 0 and stale_cache and await unpair_windows_device(device):
                await asyncio.sleep(1.0)
                continue
            raise
    return None


async def run_transport(args, buffer: ImuBuffer, stopped):
    triple = None
    while not stopped.is_set():
        try:
            if args.transport != "bt":
                try:
                    triple = triple or await open_wifi(args)
                except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError):
                    triple = None
                if triple:
                    current, triple = triple, None
                    try:
                        await wifi_stream(current, buffer, stopped)
                    except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, ValueError) as error:
                        print(f"Wi-Fi disconnected: {error}", file=sys.stderr)
                    if stopped.is_set():
                        break
            if args.transport != "wifi":
                triple = await ble_stream(args, buffer, stopped)
                if triple:
                    continue
        except Exception as error:
            print(f"Transport retry: {error}", file=sys.stderr)
        await asyncio.sleep(1)
    if triple:
        triple[1].close()
        await triple[1].wait_closed()


def run_async(coro):
    # On Windows, ProactorEventLoop can stall on subsequent TCP reads after a write
    # under some socket/LSP stacks, and socketpair() may intermittently hit WinError 10013.
    factory = asyncio.SelectorEventLoop if sys.platform == "win32" else asyncio.new_event_loop
    last_error = None
    for _ in range(5):
        try:
            loop = factory()
            break
        except PermissionError as error:
            last_error = error
    else:
        coro.close()
        raise last_error
    try:
        asyncio.set_event_loop(loop)
        return loop.run_until_complete(coro)
    finally:
        try:
            loop.run_until_complete(loop.shutdown_asyncgens())
        finally:
            asyncio.set_event_loop(None)
            loop.close()


def receive(args, buffer: ImuBuffer, failures, stopped):
    try:
        run_async(run_transport(args, buffer, stopped))
    except Exception as error:
        failures.put(error)
        stopped.set()
