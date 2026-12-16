"""Sample N10 raw frame diagnostics from the USART1 text console.

Usage (with tools/host/.deps on PYTHONPATH, pyserial installed):
    python tools/host/n10_capture.py --port COM30 --seconds 12 --out reports/n10_raw.txt
Sends `n10:raw` periodically; each response is 5 log lines:
  n10_raw_hdr:<seq>,<start_cdeg>,<end_cdeg>,<speed_us>
  n10_raw_d0 / d1:<8 distances mm>, n10_raw_i0 / i1:<8 intensities>
Only lines starting with n10_raw are written (pid_l/pid_r logs are filtered).
"""
from __future__ import annotations

import argparse
import time


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM30")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=12.0)
    parser.add_argument("--interval", type=float, default=0.12,
                        help="seconds between n10:raw requests (>=0.1 recommended)")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    import serial  # type: ignore[import-not-found]

    port = serial.Serial(args.port, args.baud, timeout=0, write_timeout=1)
    port.reset_input_buffer()
    buf = bytearray()
    lines: list[str] = []
    deadline = time.monotonic() + args.seconds
    next_send = time.monotonic()
    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                port.write(b"n10:raw\n")
                next_send = now + args.interval
            data = port.read(4096)
            if data:
                buf.extend(data)
                while b"\n" in buf:
                    line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    text = line.decode("ascii", "replace").strip()
                    if text.startswith("n10_raw"):
                        lines.append(text)
            time.sleep(0.002)
    finally:
        port.close()
    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"captured {len(lines)} lines -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
