from __future__ import annotations

import re
import threading
import time
from typing import Any, Dict, List, Optional


SENSOR_RE = re.compile(
    r"^SENSOR,TCRT:(?P<tcrt>[01]{3}),F:(?P<front>-?\d+),B:(?P<back>-?\d+),L:(?P<left>-?\d+),R:(?P<right>-?\d+)$"
)


class PrizmSerial:
    def __init__(self, config: Dict[str, Any], state: Any) -> None:
        self.config = config
        self.state = state
        self.port = config.get("ports", {}).get("prizm", "/dev/ttyUSB1")
        self.baudrate = int(config.get("prizm", {}).get("baudrate", 9600))
        self.serial = None
        self.connected = False
        self.ready = False
        self.last_qr_id: Optional[int] = None
        self.last_error: Optional[str] = None
        self._lock = threading.RLock()
        self._drive_cancel = threading.Event()
        self._drive_thread: Optional[threading.Thread] = None
        self._rx_buffer = ""
        self._last_ready_probe_monotonic = 0.0
        self._ready_probe_interval_sec = 1.5
        self._open_monotonic = 0.0
        self._tx_seq = 0
        self._rx_seq = 0
        self._last_reconnect_monotonic = 0.0
        self._reconnect_interval_sec = 2.0

    def _console(self, message: str) -> None:
        print(message, flush=True)

    def _open_port(self) -> bool:
        """Open (or reopen) the serial port only. READY handling is done by the caller."""
        if self.baudrate != 9600:
            self.state.add_pi_log("PRIZM baudrate must be 9600; refusing connection")
            self.state.set_serial_ok(False)
            self._console("[PRIZM] Error: baudrate must be 9600")
            return False

        try:
            import serial
        except Exception as exc:
            self.state.add_pi_log(f"pyserial unavailable: {exc}")
            self.state.set_serial_ok(False)
            self._console(f"[PRIZM] Error: pyserial unavailable: {exc}")
            return False

        try:
            # /dev/serial/by-id paths are more stable than /dev/ttyUSB0/1 on Raspberry Pi.
            with self._lock:
                self.serial = serial.Serial(
                    self.port,
                    baudrate=9600,
                    timeout=0.03,
                    write_timeout=0.3
                )
                self._open_monotonic = time.monotonic()
                self._rx_buffer = ""
            self.connected = True
            self.ready = False
            self.state.set_serial_connected(True)
            self.state.set_serial_ok(False)
            self.state.set_ready_probe_status("serial_open_but_ready_unknown")
            self.state.add_pi_log(f"PRIZM serial connected on {self.port} at 9600")
            self._console(f"[PRIZM] port open {self.port} @9600")
            self._console("[PRIZM] Serial open, waiting/probing for ready")
            return True
        except Exception as exc:
            self.connected = False
            self.ready = False
            self.state.set_serial_connected(False)
            self.state.set_serial_ok(False)
            self.state.add_pi_log(f"PRIZM serial connect failed on {self.port}: {exc}")
            self._console(f"[PRIZM] Error: connect failed on {self.port}: {exc}")
            return False

    def connect(self, ready_timeout_sec: float = 4.0) -> bool:
        self._console(f"[PRIZM] Port: {self.port}")
        self._console("[PRIZM] Baudrate: 9600")
        self._console("[PRIZM] Connecting...")
        if not self._open_port():
            return False

        # Wait for the post-reset READY:PRIZM. The board may take >0.7s to boot, so the
        # window is wider than before; main.py also keeps probing afterwards.
        deadline = time.monotonic() + min(ready_timeout_sec, 2.0)
        while time.monotonic() < deadline:
            self.read_available_lines()  # parse_line() sets ready on READY:PRIZM
            if self.ready:
                return True
            time.sleep(0.05)

        self.state.add_pi_log("PRIZM connected but READY:PRIZM not received in connect window")
        self._console("[PRIZM] Ready: false (will probe)")
        self.probe_ready(force=True)
        return True

    def attempt_reconnect(self) -> bool:
        """Bounded/throttled serial reopen after a read/write error (no full restart needed).
        READY is re-established by the main loop's probe afterwards."""
        if self.connected:
            return True
        now = time.monotonic()
        if now - self._last_reconnect_monotonic < self._reconnect_interval_sec:
            return False
        self._last_reconnect_monotonic = now
        with self._lock:
            if self.serial is not None:
                try:
                    self.serial.close()
                except Exception:
                    pass
                self.serial = None
        self._console("[PRIZM] attempting serial reconnect...")
        self.state.add_pi_log("PRIZM attempting serial reconnect")
        return self._open_port()

    def close(self) -> None:
        with self._lock:
            if self.serial is not None and self.connected:
                try:
                    self.send_stop()
                except Exception:
                    pass
                try:
                    self.serial.close()
                except Exception:
                    pass
            self.connected = False
            self.ready = False
            self.state.set_serial_connected(False)
            self.state.set_serial_ok(False)
            self.state.set_ready_probe_status("not_connected")
            self.state.add_pi_log("PRIZM serial closed")
            self._console("[PRIZM] Serial closed")

    def send_command(
        self,
        command: str,
        wait_sec: float = 0.0,
        context: str = "",
        wait_all: bool = False
    ) -> Dict[str, Any]:
        command = command.strip()
        with self._lock:
            if not self.connected or self.serial is None:
                return {"ok": False, "error": "PRIZM_NOT_CONNECTED"}
            if command.startswith("CMD:DRIVE") and self._drive_cancel.is_set():
                return {"ok": False, "error": "DRIVE_TEST_CANCELLED"}
            try:
                self._tx_seq += 1
                seq = self._tx_seq
                payload = (command + "\n").encode("ascii")
                self.serial.write(payload)
                self.serial.flush()
                log_line = f"TX#{seq}:{command}" + (f" ({context})" if context else "")
                self.state.add_pi_log(log_line)
                if command.startswith("CMD:DRIVE"):
                    self._console(f"[DRIVE_TEST][TX#{seq}] {command}")
                else:
                    suffix = f" ({context})" if context else ""
                    self._console(f"[PRIZM][TX#{seq}] {command}{suffix}")
            except Exception as exc:
                self.connected = False
                self.ready = False
                self.state.set_serial_connected(False)
                self.state.set_serial_ok(False)
                self.state.set_ready_probe_status("not_connected")
                self.state.add_pi_log(f"PRIZM write failed: {exc}")
                self._console(f"[PRIZM] Error: write failed: {exc} (will attempt reconnect)")
                return {"ok": False, "error": str(exc)}

        lines: List[str] = []
        deadline = time.monotonic() + wait_sec
        while wait_sec > 0 and time.monotonic() < deadline:
            lines.extend(self.read_available_lines())
            if lines and not wait_all:
                break
            time.sleep(0.02)
        lines.extend(self.read_available_lines())
        return {"ok": True, "lines": lines}

    def probe_ready(self, force: bool = False) -> bool:
        if not self.connected:
            return False
        if self.ready:
            self.state.set_ready_probe_status("ready")
            return True

        now = time.monotonic()
        if not force and now - self._last_ready_probe_monotonic < self._ready_probe_interval_sec:
            return False
        self._last_ready_probe_monotonic = now

        self.state.set_ready_probe_status("probing_stop", mark_attempt=True)
        result = self.send_command(
            "CMD:STOP",
            wait_sec=0.35,
            context="ready probe",
            wait_all=True
        )
        if self.ready:
            return True
        if not result.get("ok"):
            self.state.set_ready_probe_status("probe_write_failed")
            return False
        if any(line == "ERR:BUSY" for line in result.get("lines", [])):
            self.state.set_ready_probe_status("probe_busy")
            return False

        self.state.set_ready_probe_status("probing_sensor", mark_attempt=True)
        result = self.send_command(
            "REQ:SENSOR",
            wait_sec=0.45,
            context="ready probe",
            wait_all=True
        )
        if self.ready:
            return True
        if any(line == "ERR:BUSY" for line in result.get("lines", [])):
            self.state.set_ready_probe_status("probe_busy")
        else:
            self.state.set_ready_probe_status("serial_open_but_ready_unknown")
        return False

    def _mark_ready(self, source: str) -> None:
        was_ready = self.ready
        self.ready = True
        self.connected = True
        self.state.set_serial_connected(True)
        self.state.set_serial_ok(True)
        self.state.set_ready_probe_status(f"ready_by_{source}")
        if not was_ready:
            elapsed = (time.monotonic() - self._open_monotonic) if self._open_monotonic else 0.0
            self._console(f"[PRIZM] Ready: true by {source} (elapsed_from_open={elapsed:.2f}s)")

    def send_stop(
        self,
        reason: str = "MANUAL_OR_SAFETY_STOP",
        mode_after_stop: str = "IDLE"
    ) -> Dict[str, Any]:
        # STOP must preempt DRIVE_TEST. The drive loop checks this event before
        # every CMD:DRIVE write, so no more drive commands are sent after STOP.
        self._drive_cancel.set()
        self._console("[DRIVE_TEST] cancel requested by STOP")
        t0 = time.monotonic()
        result = self.send_command("CMD:STOP", wait_sec=0.2)
        elapsed_ms = (time.monotonic() - t0) * 1000
        if any(line == "OK:STOP" for line in result.get("lines", [])):
            self._console(f"[PRIZM] STOP confirmed OK:STOP in {elapsed_ms:.0f}ms (reason={reason})")
        else:
            self._console(f"[PRIZM] STOP sent, no OK:STOP within {elapsed_ms:.0f}ms (reason={reason})")
        self.state.set_mode(mode_after_stop)
        self.state.set_last_stop_reason(reason)
        self.state.set_active_command(None)
        return result

    def request_sensor(self) -> Dict[str, Any]:
        return self.send_command("REQ:SENSOR", wait_sec=0.3)

    def is_drive_test_running(self) -> bool:
        return self._drive_thread is not None and self._drive_thread.is_alive()

    def run_busy_command(self, label: str, command: str, wait_sec: float) -> Dict[str, Any]:
        if not self.connected:
            return {"ok": False, "error": "PRIZM_NOT_CONNECTED"}
        if not self.ready:
            return {"ok": False, "error": "PRIZM_NOT_READY"}

        began, current = self.state.try_begin_mode("BUSY", ("IDLE",))
        if not began:
            return {"ok": False, "error": "COMMAND_LOCKED", "mode": current}

        self.state.set_active_command(label)
        try:
            return self.send_command(command, wait_sec=wait_sec)
        finally:
            self.state.set_active_command(None)
            self.state.set_mode_if_current(("BUSY",), "IDLE")

    def start_drive_test(self, left: int, right: int, duration_sec: float) -> Dict[str, Any]:
        if self._drive_thread is not None and self._drive_thread.is_alive():
            return {"ok": False, "error": "COMMAND_LOCKED", "mode": "TEST"}
        if not self.connected:
            return {"ok": False, "error": "PRIZM_NOT_CONNECTED"}
        if not self.ready:
            return {"ok": False, "error": "PRIZM_NOT_READY"}
        self._drive_cancel.clear()
        began, current = self.state.try_begin_mode("TEST", ("IDLE",))
        if not began:
            return {"ok": False, "error": "COMMAND_LOCKED", "mode": current}
        self.state.set_active_command("DRIVE_TEST")
        thread = threading.Thread(
            target=self.drive_for_test,
            args=(left, right, duration_sec),
            daemon=True
        )
        self._drive_thread = thread
        thread.start()
        return {"ok": True, "started": True}

    def drive_for_test(self, left: int, right: int, duration_sec: float) -> Dict[str, Any]:
        limit = int(self.config.get("prizm", {}).get("drive_power_limit", 35))
        left = max(-limit, min(limit, int(left)))
        right = max(-limit, min(limit, int(right)))
        duration_sec = max(0.1, min(float(duration_sec), 3.0))
        interval_sec = 0.1
        sent = 0

        self._console(f"[DRIVE_TEST] started L={left} R={right} duration={duration_sec}")
        result: Dict[str, Any] = {"ok": True, "sent": 0}
        try:
            deadline = time.monotonic() + duration_sec
            while time.monotonic() < deadline:
                if self._drive_cancel.is_set():
                    result = {"ok": False, "error": "DRIVE_TEST_CANCELLED", "sent": sent}
                    break
                snapshot = self.state.to_dict()
                if snapshot["safety"]["collision_risk"]:
                    result = {"ok": False, "error": "COLLISION_RISK", "sent": sent}
                    break
                command_result = self.send_command(f"CMD:DRIVE,L:{left},R:{right}", wait_sec=0.05)
                if not command_result.get("ok"):
                    result = command_result
                    result["sent"] = sent
                    break
                sent += 1
                result = {"ok": True, "sent": sent}
                time.sleep(interval_sec)
        finally:
            # DRIVE_TEST always ends with one more STOP, including cancel,
            # collision risk, timeout, or serial write failure paths.
            self._console("[DRIVE_TEST] finished, sending CMD:STOP")
            stop_result = self.send_command("CMD:STOP", wait_sec=0.2)
            result["stop"] = stop_result
            self.state.add_pi_log(f"DRIVE_TEST result: {result}")
            self.state.set_active_command(None)
            self.state.set_mode_if_current(("TEST",), "IDLE")
        return result

    def read_available_lines(self) -> List[str]:
        with self._lock:
            if not self.connected or self.serial is None:
                return []
            lines: List[str] = []
            try:
                waiting = getattr(self.serial, "in_waiting", 0)
                read_size = max(1, waiting)
                chunk = self.serial.read(read_size)
                if not chunk:
                    return []
                self._rx_buffer += chunk.decode("utf-8", errors="replace")
                if len(self._rx_buffer) > 512:
                    fragment = self._rx_buffer[:120].replace("\r", "\\r").replace("\n", "\\n")
                    self.state.add_pi_log(f"PRIZM RX buffer overflow, dropping fragment: {fragment}")
                    self._console(f"[PRIZM] Error: RX buffer overflow, dropping fragment: {fragment}")
                    self._rx_buffer = ""
                    return []
                while "\n" in self._rx_buffer:
                    raw_line, self._rx_buffer = self._rx_buffer.split("\n", 1)
                    decoded = raw_line.strip()
                    if decoded:
                        self.parse_line(decoded)
                        lines.append(decoded)
                return lines
            except Exception as exc:
                self.connected = False
                self.ready = False
                self.state.set_serial_connected(False)
                self.state.set_serial_ok(False)
                self.state.add_pi_log(f"PRIZM read failed: {exc}")
                self._console(f"[PRIZM] Error: read failed: {exc} (will attempt reconnect)")
                return []

    def _flush_input_after_boot(self) -> None:
        """Discard the OS input buffer and our partial RX buffer right after a fresh
        PRIZM boot, so stale pre-START probe responses are not parsed as commands."""
        with self._lock:
            self._rx_buffer = ""
            if self.serial is not None:
                try:
                    self.serial.reset_input_buffer()
                except Exception:
                    pass

    def parse_line(self, line: str) -> None:
        self._rx_seq += 1
        seq = self._rx_seq
        self.state.add_prizm_log(f"RX#{seq}:{line}")
        self.state.set_last_prizm_rx_line(line)
        self._console(f"[PRIZM][RX#{seq}] {line}")
        if line == "READY:PRIZM":
            self._mark_ready("READY:PRIZM")
            # Fresh boot: any bytes queued before START (e.g. the pre-START ready-probe
            # backlog that overflowed the PRIZM's 64-byte RX buffer) are stale junk.
            # Drop them so we don't process garbled leftovers (ERR:UNKNOWN_CMD noise).
            self._flush_input_after_boot()
            return
        if line == "OK:STOP":
            self._mark_ready("OK:STOP")
            return
        if line.startswith("WARN:"):
            return
        if line.startswith("ERR:"):
            self.last_error = line[4:]
            self.state.add_pi_log(f"PRIZM error: {self.last_error}")
            self._console(f"[PRIZM] Error: {self.last_error}")
            if line == "ERR:BUSY" and not self.ready:
                self.state.set_ready_probe_status("probe_busy")
            return
        if line.startswith("QR:"):
            try:
                self.last_qr_id = int(line.split(":", 1)[1])
            except ValueError:
                self.last_qr_id = -1
            return

        match = SENSOR_RE.match(line)
        if match:
            self._mark_ready("SENSOR response")
            self.state.update_prizm_sensor(
                match.group("tcrt"),
                int(match.group("front")),
                int(match.group("back")),
                int(match.group("left")),
                int(match.group("right"))
            )
            self._console(
                "[PRIZM] SENSOR parsed: "
                f"TCRT={match.group('tcrt')} "
                f"F={match.group('front')} "
                f"B={match.group('back')} "
                f"L={match.group('left')} "
                f"R={match.group('right')}"
            )
        elif line.startswith("SENSOR,"):
            self.state.add_pi_log(f"BAD_SENSOR_FORMAT:{line}")
            self._console(f"[PRIZM] SENSOR parse error: {line}")
