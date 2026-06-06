#!/usr/bin/env python3
"""PRIZM 단독 시리얼 진단 (Step 2 / 후보 D 검증).

라이다 USB를 분리한 상태에서 PRIZM 포트만 열어:
  - 포트 open -> READY:PRIZM 수신까지 걸린 시간 측정
  - CMD:STOP  -> OK:STOP 응답 확인
  - REQ:SENSOR -> SENSOR,... 응답 확인
  - (선택) --drive: 바퀴를 띄운 상태에서 0.6초 짧게 전진 후 STOP

기본은 모터를 구동하지 않는다. --drive는 반드시 바퀴를 공중에 띄우고 사용할 것.

Usage (Raspberry Pi):
  python3 tools/test_prizm.py
  python3 tools/test_prizm.py --port /dev/ttyUSB1 --seconds 6
  python3 tools/test_prizm.py --drive        # DANGER: 바퀴 공중 상태에서만
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time
from pathlib import Path


def resolve_port(kind: str) -> tuple:
    """kind: 'prizm' or 'lidar'. Returns (port, source).

    Tries config.json in several likely locations, then auto-detects from
    /dev/serial/by-id (FTDI=PRIZM, CP2102/Silicon_Labs=LIDAR), then falls back.
    """
    here = Path(__file__).resolve().parent
    for cfg in (
        here.parent / "src" / "pi" / "config.json",
        here / "config.json",
        here.parent / "config.json",
        Path.cwd() / "config.json",
        Path.cwd() / "src" / "pi" / "config.json",
    ):
        try:
            if cfg.is_file():
                val = json.loads(cfg.read_text(encoding="utf-8")).get("ports", {}).get(kind)
                if isinstance(val, str) and val.strip():
                    return val, f"config({cfg})"
        except Exception:
            pass
    hints = ("FTDI", "FT232") if kind == "prizm" else ("CP2102", "Silicon_Labs", "Silabs", "CP210")
    for path in sorted(glob.glob("/dev/serial/by-id/*")):
        if any(h.lower() in os.path.basename(path).lower() for h in hints):
            return path, "autodetect(by-id)"
    return ("/dev/ttyUSB1" if kind == "prizm" else "/dev/ttyUSB0"), "fallback-default"


def main() -> int:
    ap = argparse.ArgumentParser(description="PRIZM standalone serial test")
    ap.add_argument("--port", default=None, help="PRIZM serial port (default: config.json ports.prizm)")
    ap.add_argument("--seconds", type=float, default=10.0, help="how long to wait for READY (press START during this window)")
    ap.add_argument("--drive", action="store_true", help="DANGER: briefly drive motors (wheels up!)")
    args = ap.parse_args()

    if args.port:
        port, source = args.port, "cli"
    else:
        port, source = resolve_port("prizm")
    print(f"[TEST_PRIZM] port = {port}  (source: {source})")

    try:
        import serial
    except Exception as exc:  # pragma: no cover - environment dependent
        print(f"[TEST_PRIZM] pyserial unavailable: {exc}")
        return 2

    print(f"[TEST_PRIZM] Opening {port} @9600 ...")
    t_open = time.monotonic()
    try:
        ser = serial.Serial(port, baudrate=9600, timeout=0.1, write_timeout=0.5)
    except Exception as exc:
        print(f"[TEST_PRIZM] OPEN FAILED on {port}: {exc}")
        print("[TEST_PRIZM] -> 포트가 맞는지(ls -l /dev/serial/by-id/), 다른 프로세스 점유 여부 확인")
        return 1
    print(f"[TEST_PRIZM] Opened (name={getattr(ser, 'name', port)})")

    rx_buffer = ""
    ready_at = [None]  # mutable holder for closure

    def pump() -> None:
        nonlocal rx_buffer
        try:
            waiting = getattr(ser, "in_waiting", 0)
            data = ser.read(max(1, waiting))
        except Exception as exc:
            print(f"[TEST_PRIZM] READ ERROR: {exc}")
            return
        if not data:
            return
        rx_buffer += data.decode("utf-8", "replace")
        while "\n" in rx_buffer:
            line, rx_buffer = rx_buffer.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            print(f"  RX: {line}")
            if line == "READY:PRIZM" and ready_at[0] is None:
                ready_at[0] = time.monotonic()
                print(f"[TEST_PRIZM] READY received after {ready_at[0] - t_open:.2f}s")

    def send(cmd: str) -> None:
        print(f"  TX: {cmd}")
        try:
            ser.write((cmd + "\n").encode("ascii"))
            ser.flush()
        except Exception as exc:
            print(f"[TEST_PRIZM] WRITE ERROR: {exc}")

    def wait(seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pump()
            time.sleep(0.02)

    # Phase 1: passively listen for READY:PRIZM.
    # Opening the port may reset PRIZM (FTDI DTR), which returns it to the
    # "waiting for START" state -> so START must be pressed AFTER the port is open.
    print("=" * 60)
    print("[TEST_PRIZM] >>> NOW press the green START button on PRIZM <<<")
    print(f"[TEST_PRIZM] Waiting up to {args.seconds:.0f}s for READY:PRIZM ...")
    print("=" * 60)
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline and ready_at[0] is None:
        pump()
        time.sleep(0.02)
    if ready_at[0] is None:
        print("[TEST_PRIZM] WARN: READY:PRIZM not seen yet; probing anyway")

    # Phase 2: CMD:STOP -> expect OK:STOP
    send("CMD:STOP")
    wait(1.0)

    # Phase 3: REQ:SENSOR -> expect SENSOR,...
    send("REQ:SENSOR")
    wait(1.0)

    # Phase 4 (optional): short drive, wheels up only.
    if args.drive:
        print("[TEST_PRIZM] DRIVE 0.6s (WHEELS UP!). Repeating CMD:DRIVE then CMD:STOP")
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            send("CMD:DRIVE,L:20,R:20")
            wait(0.1)
        send("CMD:STOP")
        wait(0.5)

    # Always end stopped.
    send("CMD:STOP")
    wait(0.3)

    try:
        ser.close()
    except Exception:
        pass
    print("[TEST_PRIZM] Done")
    print(f"[TEST_PRIZM] Result: ready={'yes' if ready_at[0] is not None else 'NO'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
