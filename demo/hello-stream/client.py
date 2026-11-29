import argparse
import asyncio
import hashlib
import io
import time
from contextlib import ExitStack
from pathlib import Path

SERVICE_UUID = "67750001-48c1-4c88-9a73-754200000001"
STREAM_UUID = "67750001-48c1-4c88-9a73-754200000002"


async def transfer(source, output, exchange, chunk_size):
    digest = hashlib.sha256()
    total = 0
    started = time.monotonic()
    while chunk := source.read(chunk_size):
        reply = await exchange(chunk)
        if reply != chunk:
            raise RuntimeError(f"Echo mismatch at byte {total}")
        if output is not None:
            output.write(reply)
        digest.update(reply)
        total += len(reply)
    elapsed = time.monotonic() - started
    print(f"Verified {total} bytes in {elapsed:.2f}s ({total / max(elapsed, 0.001):.0f} B/s)")
    print(f"SHA-256: {digest.hexdigest()}")


async def wifi(args, source, output):
    reader, writer = await asyncio.wait_for(
        asyncio.open_connection(args.host, args.port), timeout=15
    )
    try:
        async def exchange(chunk):
            writer.write(chunk)
            await asyncio.wait_for(writer.drain(), timeout=15)
            return await asyncio.wait_for(reader.readexactly(len(chunk)), timeout=15)

        await transfer(source, output, exchange, 4096)
    finally:
        writer.close()
        await writer.wait_closed()


async def bt(args, source, output):
    from bleak import BleakClient, BleakScanner

    if args.address:
        device = await BleakScanner.find_device_by_address(args.address, timeout=15)
    else:
        device = await BleakScanner.find_device_by_filter(
            lambda device, advertisement: SERVICE_UUID in advertisement.service_uuids,
            timeout=15,
        )
    if device is None:
        raise RuntimeError("hello-stream not found; check board power and Bluetooth")
    replies = asyncio.Queue(maxsize=8)
    overflow = asyncio.Event()

    def receive(_, data):
        try:
            replies.put_nowait(bytes(data))
        except asyncio.QueueFull:
            overflow.set()

    async with BleakClient(device) as client:
        await client.start_notify(STREAM_UUID, receive)
        try:
            async def exchange(chunk):
                await asyncio.wait_for(
                    client.write_gatt_char(STREAM_UUID, chunk, response=True), timeout=15
                )
                reply = await asyncio.wait_for(replies.get(), timeout=15)
                if overflow.is_set():
                    raise RuntimeError("BLE receive queue overflow")
                return reply

            await transfer(source, output, exchange, 20)
        finally:
            await client.stop_notify(STREAM_UUID)


def main():
    parser = argparse.ArgumentParser(description="Transfer and verify binary data over Wi-Fi or BLE")
    parser.add_argument("transport", choices=("wifi", "bt"))
    data = parser.add_mutually_exclusive_group()
    data.add_argument("--file", type=Path, help="Stream a binary file without loading it into memory")
    data.add_argument("--text", default="Hello stream!", help="Send UTF-8 text")
    parser.add_argument("--output", type=Path, help="Save the verified echo to a new file")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=3333)
    parser.add_argument("--address", help="Select a BLE device address")
    args = parser.parse_args()
    with ExitStack() as stack:
        source = stack.enter_context(args.file.open("rb")) if args.file else io.BytesIO(args.text.encode())
        output = stack.enter_context(args.output.open("xb")) if args.output else None
        asyncio.run((wifi if args.transport == "wifi" else bt)(args, source, output))


if __name__ == "__main__":
    main()
