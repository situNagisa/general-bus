import argparse
import socket


def main():
    parser = argparse.ArgumentParser(description="Send UTF-8 text to the Wi-Fi echo demo")
    parser.add_argument("message", nargs="?", default="Hello from PC!")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=3333)
    args = parser.parse_args()
    payload = args.message.encode("utf-8")
    with socket.create_connection((args.host, args.port), timeout=10) as connection:
        connection.sendall(payload)
        reply = bytearray()
        while len(reply) < len(payload):
            chunk = connection.recv(len(payload) - len(reply))
            if not chunk:
                raise RuntimeError("Connection closed before the complete reply arrived")
            reply.extend(chunk)
    if reply != payload:
        raise RuntimeError(f"Echo mismatch: {reply!r}")
    print("Echo:", reply.decode("utf-8"))


if __name__ == "__main__":
    main()
