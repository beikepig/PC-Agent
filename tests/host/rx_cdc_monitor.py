import argparse
import time

import serial


def main():
    parser = argparse.ArgumentParser(description="读取 ESP32 Agent RX 的 CDC 调试日志")
    parser.add_argument("port", help="例如 COM14")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--expect", help="要求日志中包含的文本")
    args = parser.parse_args()

    port = serial.Serial(args.port, 115200, timeout=0.1)
    port.dtr = True
    port.rts = True
    collected = bytearray()
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            data = port.read(512)
            if data:
                collected.extend(data)
                print(data.decode("utf-8", errors="replace"), end="", flush=True)
    finally:
        port.close()

    if args.expect and args.expect.encode() not in collected:
        raise SystemExit(f"missing expected CDC text: {args.expect}")


if __name__ == "__main__":
    main()
