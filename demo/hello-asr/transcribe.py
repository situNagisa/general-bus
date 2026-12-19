import argparse
import os
import sys
import queue
import threading
from pathlib import Path
from transport import provision, receive


RATE = 16000


def cuda_libraries():
    if sys.platform != "win32":
        return []
    import site
    handles = []
    for directory in site.getsitepackages():
        for package in ("cublas", "cudnn"):
            path = Path(directory) / "nvidia" / package / "bin"
            if path.is_dir():
                os.environ["PATH"] = str(path) + os.pathsep + os.environ.get("PATH", "")
                handles.append(os.add_dll_directory(str(path)))
    return handles


def main():
    parser = argparse.ArgumentParser(description="Transcribe live ESP32 audio with a local faster-whisper model")
    parser.add_argument("--model", type=Path, required=True, help="Local CTranslate2 Whisper model directory")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=3333)
    parser.add_argument("--language", default="zh", help="Whisper language code; 'auto' to detect")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--compute-type", default="int8")
    parser.add_argument("--seconds", type=float, default=3, help="Audio chunk duration, 1..10 seconds")
    parser.add_argument("--transport", choices=("auto", "wifi", "bt"), default="auto")
    parser.add_argument("--address", help="BLE device address")
    parser.add_argument("--provision", nargs="?", const="auto", choices=("auto", "manual"),
                        help="Provision over paired BLE using Windows Mobile Hotspot or manual prompts")
    parser.add_argument("--pair-port", help="Windows USB serial port for first BLE pairing (default: detect ESP32-S3)")
    args = parser.parse_args()
    if args.pair_port and (not args.provision or sys.platform != "win32"):
        parser.error("--pair-port requires --provision on Windows")
    if args.provision and args.transport == "bt":
        parser.error("--provision requires auto or wifi transport")
    if not args.model.is_dir() or not (args.model / "model.bin").is_file():
        parser.error("--model must point to a downloaded CTranslate2 Whisper model directory with model.bin")
    if not 1 <= args.seconds <= 10:
        parser.error("--seconds must be 1..10")

    if args.provision:
        import asyncio
        from getpass import getpass
        from bleak.exc import BleakError
        credentials = ()
        if args.provision == "manual" or sys.platform != "win32":
            if not sys.stdin.isatty():
                parser.error("Manual provisioning requires an interactive terminal")
            credentials = (input("Hotspot SSID: "), getpass("Hotspot password: "))
        try:
            args.host = asyncio.run(provision(args, *credentials))
        except (OSError, ValueError, BleakError, ImportError) as error:
            raise SystemExit(f"BLE provisioning failed: {error}") from error
        del credentials
        print(f"STA connected: {args.host}", flush=True)

    import numpy as np
    dll_handles = cuda_libraries() if args.device == "cuda" else []
    from faster_whisper import WhisperModel

    print("Loading local model...", flush=True)
    model = WhisperModel(str(args.model.resolve()), device=args.device,
                         compute_type=args.compute_type, local_files_only=True)
    print("Warming up model...", flush=True)
    try:
        segments, _ = model.transcribe(np.zeros(RATE, dtype=np.float32), language="zh",
                                       beam_size=1, vad_filter=False)
        list(segments)
    except RuntimeError as error:
        raise SystemExit(f"Model warm-up failed before audio connection: {error}\n"
                         "For Windows CUDA, install requirements-cuda.txt in this Python environment; "
                         "see README for CPU fallback.") from error
    chunks = queue.Queue(maxsize=3)
    failures = queue.Queue()
    stopped = threading.Event()
    receiver = threading.Thread(target=receive, args=(args, chunks, failures, stopped), daemon=True)
    receiver.start()
    print("Listening. Ctrl+C to stop. Recognition runs locally.", flush=True)
    try:
        while True:
            if not failures.empty():
                raise failures.get()
            try:
                start_sample, pcm = chunks.get(timeout=0.2)
            except queue.Empty:
                if stopped.is_set():
                    break
                continue
            elapsed = start_sample / RATE
            audio = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768.0
            segments, _ = model.transcribe(
                audio, language=None if args.language == "auto" else args.language,
                beam_size=1, vad_filter=True, condition_on_previous_text=False,
            )
            for segment in segments:
                text = segment.text.strip()
                if text:
                    print(f"[{elapsed + segment.start:7.2f} - {elapsed + segment.end:7.2f}] {text}", flush=True)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        stopped.set()
        receiver.join(timeout=8)


if __name__ == "__main__":
    main()
