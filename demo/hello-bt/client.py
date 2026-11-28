import argparse
import asyncio

from bleak import BleakClient, BleakScanner

SERVICE_UUID = "67750000-48c1-4c88-9a73-754200000001"
ECHO_UUID = "67750000-48c1-4c88-9a73-754200000002"


async def communicate(args):
    payload = args.message.encode("utf-8")
    if len(payload) > 20:
        raise ValueError("Message must be at most 20 UTF-8 bytes")
    if args.address:
        device = await BleakScanner.find_device_by_address(args.address, timeout=15)
    else:
        device = await BleakScanner.find_device_by_filter(
            lambda device, advertisement: SERVICE_UUID in advertisement.service_uuids,
            timeout=15,
        )
    if device is None:
        raise RuntimeError("Demo not found; check board power and the computer's Bluetooth adapter")
    print(f"Connecting to {device.name} ({device.address})")
    async with BleakClient(device) as client:
        await client.write_gatt_char(ECHO_UUID, payload, response=True)
        reply = await client.read_gatt_char(ECHO_UUID)
        if reply != payload:
            raise RuntimeError(f"Echo mismatch: {reply!r}")
        print("Echo:", reply.decode("utf-8"))


def main():
    parser = argparse.ArgumentParser(description="Send UTF-8 text to the BLE echo demo")
    parser.add_argument("message", nargs="?", default="Hello from PC!")
    parser.add_argument("--address", help="Select a particular board's BLE address")
    asyncio.run(communicate(parser.parse_args()))


if __name__ == "__main__":
    main()
