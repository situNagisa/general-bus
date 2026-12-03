import argparse
import queue
import socket
import struct
import threading
from pathlib import Path


RATE = 16000


def receive_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise EOFError("Audio connection closed")
        data.extend(chunk)
    return bytes(data)


def receive_audio(connection, chunks, failures, stopped, seconds):
    try:
        magic, rate, channels, bits = struct.unpack("<4sIHH", receive_exact(connection, 12))
        if (magic, rate, channels, bits) != (b"ASR1", RATE, 1, 16):
            raise ValueError("Unsupported audio stream format")
        expected = None
        pending = bytearray()
        chunk_bytes = int(seconds * RATE) * 2
        while not stopped.is_set():
            index, count = struct.unpack("<IH", receive_exact(connection, 6))
            if not 1 <= count <= 320:
                raise ValueError(f"Invalid audio frame size: {count}")
            if expected is not None and index != expected:
                raise RuntimeError("Audio samples were dropped; reconnect and check Wi-Fi throughput")
            pending.extend(receive_exact(connection, count * 2))
            expected = (index + count) & 0xFFFFFFFF
            while len(pending) >= chunk_bytes:
                try:
                    chunks.put_nowait(bytes(pending[:chunk_bytes]))
                except queue.Full:
                    raise RuntimeError("Local model cannot keep up; use a smaller model or GPU") from None
                del pending[:chunk_bytes]
    except Exception as error:
        if not stopped.is_set():
            failures.put(error)
    finally:
        stopped.set()


def main():
    parser = argparse.ArgumentParser(description="Transcribe live ESP32 audio with a local faster-whisper model")
    parser.add_argument("--model", type=Path, required=True, help="Local CTranslate2 Whisper model directory")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=3333)
    parser.add_argument("--language", default="zh", help="Whisper language code; 'auto' to detect")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--compute-type", default="int8")
    parser.add_argument("--seconds", type=float, default=3, help="Audio chunk duration, 1..10 seconds")
    args = parser.parse_args()
    if not args.model.is_dir() or not (args.model / "model.bin").is_file():
        parser.error("--model must point to a downloaded CTranslate2 Whisper model directory with model.bin")
    if not 1 <= args.seconds <= 10:
        parser.error("--seconds must be 1..10")

    import numpy as np
    from faster_whisper import WhisperModel

    print("Loading local model...", flush=True)
    model = WhisperModel(str(args.model.resolve()), device=args.device,
                         compute_type=args.compute_type, local_files_only=True)
    chunks = queue.Queue(maxsize=3)
    failures = queue.Queue()
    stopped = threading.Event()
    with socket.create_connection((args.host, args.port), timeout=10) as connection:
        connection.settimeout(5)
        receiver = threading.Thread(target=receive_audio,
                                    args=(connection, chunks, failures, stopped, args.seconds))
        receiver.start()
        print("Listening. Ctrl+C to stop. Recognition runs locally.", flush=True)
        elapsed = 0.0
        try:
            while True:
                if not failures.empty():
                    raise failures.get()
                try:
                    pcm = chunks.get(timeout=0.2)
                except queue.Empty:
                    if stopped.is_set():
                        break
                    continue
                audio = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768.0
                segments, _ = model.transcribe(
                    audio, language=None if args.language == "auto" else args.language,
                    beam_size=1, vad_filter=True, condition_on_previous_text=False,
                )
                for segment in segments:
                    text = segment.text.strip()
                    if text:
                        print(f"[{elapsed + segment.start:7.2f} - {elapsed + segment.end:7.2f}] {text}", flush=True)
                elapsed += len(audio) / RATE
        except KeyboardInterrupt:
            print("\nStopped.")
        finally:
            stopped.set()
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            receiver.join(timeout=6)


if __name__ == "__main__":
    main()
