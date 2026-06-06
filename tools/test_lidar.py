#!/usr/bin/env python3
"""RPLIDAR 단독 진단 (Step 2 / 후보 B 검증).

PRIZM USB를 분리한 상태에서 라이다 포트만 열어:
  - get_info() / get_health() 핸드셰이크 성공 여부 (실패 시 포트가 라이다가 아닐 수 있음 = 후보 C)
  - iter_measures()로 N초간 읽으며 next() 호출당 소요시간(블로킹) 정량화
  - 첫 유효 포인트까지 걸린 시간, 초당 포인트 수, 최대 next() 지연, 예외 발생 로그

모터는 회전하지만 로봇 주행은 없다(읽기 전용).

Usage (Raspberry Pi):
  python3 tools/test_lidar.py
  python3 tools/test_lidar.py --port /dev/ttyUSB0 --seconds 8 --timeout 0.5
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
    ap = argparse.ArgumentParser(description="RPLIDAR standalone test")
    ap.add_argument("--port", default=None, help="LIDAR serial port (default: config.json ports.lidar)")
    ap.add_argument("--seconds", type=float, default=8.0, help="how long to read measures")
    ap.add_argument("--timeout", type=float, default=0.5, help="RPLidar serial timeout (sec)")
    args = ap.parse_args()

    if args.port:
        port, source = args.port, "cli"
    else:
        port, source = resolve_port("lidar")
    print(f"[TEST_LIDAR] port = {port}  (source: {source})")

    try:
        from rplidar import RPLidar
    except Exception as exc:  # pragma: no cover - environment dependent
        print(f"[TEST_LIDAR] rplidar package unavailable: {exc}")
        return 2

    print(f"[TEST_LIDAR] Opening {port} (timeout={args.timeout}s) ...")
    try:
        lidar = RPLidar(port, timeout=args.timeout)
    except Exception as exc:
        print(f"[TEST_LIDAR] OPEN FAILED on {port}: {exc}")
        return 1

    # Handshake: this is exactly what distinguishes a real LIDAR from a wrong port (e.g. PRIZM).
    try:
        info = lidar.get_info()
        print(f"[TEST_LIDAR] get_info: {info}")
        health = lidar.get_health()
        print(f"[TEST_LIDAR] get_health: {health}")
    except Exception as exc:
        print(f"[TEST_LIDAR] get_info/get_health FAILED: {type(exc).__name__}: {exc}")
        print("[TEST_LIDAR] -> 이 포트가 실제 라이다가 아닐 수 있음(PRIZM 포트와 뒤바뀜?). by-id 경로 확인")
        try:
            lidar.disconnect()
        except Exception:
            pass
        return 1

    print(f"[TEST_LIDAR] Reading measures for {args.seconds:.1f}s ...")
    t0 = time.monotonic()
    n = 0
    first_valid = None
    window_max_gap = 0.0
    overall_max_gap = 0.0
    last_report = t0
    deadline = t0 + args.seconds

    try:
        iterator = lidar.iter_measures("normal", 3000)
        while time.monotonic() < deadline:
            t_call = time.monotonic()
            new_scan, quality, angle, distance = next(iterator)
            gap = time.monotonic() - t_call
            window_max_gap = max(window_max_gap, gap)
            overall_max_gap = max(overall_max_gap, gap)
            n += 1
            if first_valid is None and distance > 0:
                first_valid = time.monotonic() - t0
                print(f"[TEST_LIDAR] first valid point after {first_valid:.2f}s")
            now = time.monotonic()
            if now - last_report >= 1.0:
                print(
                    f"  points={n} rate~{n / (now - t0):.0f}/s "
                    f"max_next_gap(this 1s)={window_max_gap * 1000:.0f}ms"
                )
                last_report = now
                window_max_gap = 0.0
    except StopIteration:
        print("[TEST_LIDAR] iterator stopped (StopIteration)")
    except Exception as exc:
        print(f"[TEST_LIDAR] READ EXCEPTION: {type(exc).__name__}: {exc}")
    finally:
        elapsed = time.monotonic() - t0
        print(
            f"[TEST_LIDAR] Done: points={n} in {elapsed:.1f}s "
            f"(rate~{n / elapsed if elapsed else 0:.0f}/s), "
            f"overall_max_next_gap={overall_max_gap * 1000:.0f}ms"
        )
        if overall_max_gap > 0.3:
            print("[TEST_LIDAR] WARN: next()가 0.3s 이상 블로킹됨 -> 단일 루프 구조에서 PRIZM을 굶길 수 있음(후보 B 확정)")
        try:
            lidar.stop()
            lidar.stop_motor()
            lidar.disconnect()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
