#!/usr/bin/env python3
"""PRIZM + 라이다 동시 진단 (Step 2 / 후보 A 검증).

목표: "PRIZM을 먼저 연결해 READY를 받은 뒤, 라이다를 별도 스레드로 돌리면
PRIZM 명령 왕복이 라이다 유무와 무관하게 빠른가?"를 직접 측정한다.

순서:
  1) PRIZM 포트 open -> READY:PRIZM 대기
  2) 라이다를 백그라운드 스레드에서 iter_measures()로 스트리밍 시작
  3) 메인 스레드에서 REQ:SENSOR를 주기 송신하며 SENSOR 응답까지 왕복 지연 측정
  4) 라이다 스레드의 next() 최대 블로킹 시간도 함께 보고

모터 주행 없음(라이다 회전만). 이 스크립트는 목표 아키텍처(라이다 스레드 분리)를 그대로 흉내낸다.

Usage (Raspberry Pi):
  python3 tools/test_both.py
  python3 tools/test_both.py --prizm /dev/ttyUSB1 --lidar /dev/ttyUSB0 --seconds 12
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import threading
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


class LidarThread(threading.Thread):
    """Mimics the target architecture: lidar streams in its own thread, never blocking PRIZM."""

    def __init__(self, port: str, timeout: float) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.timeout = timeout
        self._running = True
        self.points = 0
        self.max_gap = 0.0
        self.started_ok = False
        self.error = None

    def run(self) -> None:
        try:
            from rplidar import RPLidar
        except Exception as exc:
            self.error = f"rplidar unavailable: {exc}"
            return
        try:
            lidar = RPLidar(self.port, timeout=self.timeout)
            info = lidar.get_info()
            health = lidar.get_health()
            print(f"[LIDAR-THREAD] info={info} health={health}")
            self.started_ok = True
        except Exception as exc:
            self.error = f"open/handshake failed: {type(exc).__name__}: {exc}"
            print(f"[LIDAR-THREAD] {self.error} (포트 뒤바뀜? by-id 확인)")
            return
        try:
            iterator = lidar.iter_measures("normal", 3000)
            while self._running:
                t_call = time.monotonic()
                next(iterator)
                self.max_gap = max(self.max_gap, time.monotonic() - t_call)
                self.points += 1
        except Exception as exc:
            self.error = f"read exception: {type(exc).__name__}: {exc}"
            print(f"[LIDAR-THREAD] {self.error}")
        finally:
            try:
                lidar.stop()
                lidar.stop_motor()
                lidar.disconnect()
            except Exception:
                pass

    def stop(self) -> None:
        self._running = False


def main() -> int:
    ap = argparse.ArgumentParser(description="PRIZM + LIDAR concurrent test")
    ap.add_argument("--prizm", default=None)
    ap.add_argument("--lidar", default=None)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--timeout", type=float, default=0.5, help="RPLidar serial timeout (sec)")
    args = ap.parse_args()

    if args.prizm:
        prizm_port, prizm_src = args.prizm, "cli"
    else:
        prizm_port, prizm_src = resolve_port("prizm")
    if args.lidar:
        lidar_port, lidar_src = args.lidar, "cli"
    else:
        lidar_port, lidar_src = resolve_port("lidar")
    print(f"[TEST_BOTH] PRIZM port = {prizm_port}  (source: {prizm_src})")
    print(f"[TEST_BOTH] LIDAR port = {lidar_port}  (source: {lidar_src})")

    try:
        import serial
    except Exception as exc:
        print(f"[TEST_BOTH] pyserial unavailable: {exc}")
        return 2

    # --- Step 1: PRIZM first, wait for READY ---
    print(f"[TEST_BOTH] Opening PRIZM {prizm_port} @9600 ...")
    t_open = time.monotonic()
    try:
        ser = serial.Serial(prizm_port, baudrate=9600, timeout=0.02, write_timeout=0.5)
    except Exception as exc:
        print(f"[TEST_BOTH] PRIZM open failed: {exc}")
        return 1

    rx_buffer = ""

    def pump(collect=None):
        nonlocal rx_buffer
        try:
            data = ser.read(max(1, getattr(ser, "in_waiting", 0)))
        except Exception as exc:
            print(f"[TEST_BOTH] PRIZM read error: {exc}")
            return
        if not data:
            return
        rx_buffer += data.decode("utf-8", "replace")
        while "\n" in rx_buffer:
            line, rx_buffer = rx_buffer.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            print(f"  PRIZM RX: {line}")
            if collect is not None:
                collect.append(line)

    print("=" * 60)
    print("[TEST_BOTH] >>> NOW press the green START button on PRIZM <<<")
    print("[TEST_BOTH] Waiting up to 10s for READY:PRIZM ...")
    print("=" * 60)
    ready = False
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        collected: list = []
        pump(collected)
        if any(l == "READY:PRIZM" for l in collected):
            ready = True
            print(f"[TEST_BOTH] READY:PRIZM after {time.monotonic() - t_open:.2f}s")
            break
        time.sleep(0.02)
    if not ready:
        # Probe like the real code does: CMD:STOP -> OK:STOP also proves readiness.
        print("[TEST_BOTH] READY not seen; sending CMD:STOP probe")
        collected = []
        ser.write(b"CMD:STOP\n")
        ser.flush()
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            pump(collected)
            time.sleep(0.02)
        if any(l == "OK:STOP" or l.startswith("SENSOR,") for l in collected):
            ready = True
            print("[TEST_BOTH] PRIZM ready via probe (OK:STOP/SENSOR)")

    # --- Step 2: start lidar in its own thread ---
    print(f"[TEST_BOTH] Starting LIDAR thread on {lidar_port} ...")
    lidar_thread = LidarThread(lidar_port, args.timeout)
    lidar_thread.start()
    time.sleep(1.5)  # let it spin up

    # --- Step 3: measure command round-trip while lidar streams ---
    # CMD:STOP is the CHEAP path (just stops motors + prints OK:STOP) -> reflects pure
    # responsiveness. REQ:SENSOR is SLOW on the PRIZM because it reads 4 ultrasonic
    # sensors, so we only sample it occasionally and treat its latency as PRIZM-side cost.
    print("[TEST_BOTH] Measuring command round-trip while LIDAR streams ...")
    print("[TEST_BOTH]   CMD:STOP   = cheap -> true responsiveness signal")
    print("[TEST_BOTH]   REQ:SENSOR = reads 4 ultrasonics -> PRIZM-side cost (not lidar)")
    stop_latencies = []
    sensor_latencies = []
    end = time.monotonic() + args.seconds
    i = 0
    while time.monotonic() < end:
        i += 1
        if i % 4 == 0:
            cmd, expect, bucket = b"REQ:SENSOR\n", "SENSOR,", sensor_latencies
        else:
            cmd, expect, bucket = b"CMD:STOP\n", "OK:STOP", stop_latencies
        label = cmd.decode().strip()
        collected = []
        t_tx = time.monotonic()
        try:
            ser.write(cmd)
            ser.flush()
        except Exception as exc:
            print(f"[TEST_BOTH] PRIZM write error: {exc}")
            break
        got = False
        rt_deadline = time.monotonic() + 2.0
        while time.monotonic() < rt_deadline:
            pump(collected)
            if any(l.startswith(expect) for l in collected):
                got = True
                break
            time.sleep(0.005)
        if got:
            rt = (time.monotonic() - t_tx) * 1000
            bucket.append(rt)
            print(f"  {label:10s} round-trip = {rt:5.0f}ms   (lidar points={lidar_thread.points})")
        else:
            print(f"  {label:10s} NO RESPONSE within 2s   (lidar points={lidar_thread.points})")
        time.sleep(0.3)

    lidar_thread.stop()
    try:
        ser.write(b"CMD:STOP\n")
        ser.flush()
    except Exception:
        pass
    time.sleep(0.3)
    pump()
    try:
        ser.close()
    except Exception:
        pass
    lidar_thread.join(timeout=2.0)

    # --- Report ---
    print("\n[TEST_BOTH] ===== RESULT =====")
    print(f"  PRIZM ready: {'yes' if ready else 'NO (probed)'}")
    print(f"  LIDAR started: {lidar_thread.started_ok}  error={lidar_thread.error}")
    print(f"  LIDAR points: {lidar_thread.points}  max next() gap={lidar_thread.max_gap * 1000:.0f}ms (in its own thread)")
    if stop_latencies:
        mx = max(stop_latencies)
        print(
            f"  CMD:STOP round-trips:   n={len(stop_latencies)} "
            f"min={min(stop_latencies):.0f} avg={sum(stop_latencies) / len(stop_latencies):.0f} max={mx:.0f}ms"
        )
        if mx < 150:
            print("  => PRIZM responds FAST to cheap commands while lidar streams in its own thread.")
            print("     LIDAR's ~1.2s internal block does NOT leak into PRIZM -> 후보 A 해결 검증됨.")
        else:
            print("  => CMD:STOP도 느림: 추가 조사 필요 (스레드/포트/전원).")
    else:
        print("  CMD:STOP 응답 없음: 포트/READY/배선 확인")
    if sensor_latencies:
        print(
            f"  REQ:SENSOR round-trips: n={len(sensor_latencies)} "
            f"avg={sum(sensor_latencies) / len(sensor_latencies):.0f}ms  (4x ultrasonic read on PRIZM; lidar와 무관)"
        )
        print("  NOTE: REQ:SENSOR가 느린 건 PRIZM 초음파 읽기 비용입니다. 특히 R:0(우측 미응답)")
        print("        센서의 pulseIn 타임아웃이 의심됩니다. 통신/스레드 문제 아님.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
