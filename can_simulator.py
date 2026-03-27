"""
CAN Bus Communication Simulator
================================
항공용 액추에이터 제어를 위한 CAN 통신 프로토콜 시뮬레이터
Contromax 포트폴리오 프로젝트

CAN 프레임 구조:
- CAN ID    : 메시지 식별자 (우선순위 결정)
- DLC       : 데이터 길이 (0~8 bytes)
- Data      : 실제 데이터 (최대 8 bytes)
- Timestamp : 송수신 시각
"""

import time
import random
import struct
import threading
import queue
from datetime import datetime
from dataclasses import dataclass, field
from typing import Optional
from enum import IntEnum


# ── CAN ID 정의 (항공 액추에이터 도메인) ──────────────────────────────────
class CanID(IntEnum):
    ACTUATOR_POSITION_CMD  = 0x101  # 액추에이터 위치 명령
    ACTUATOR_SPEED_CMD     = 0x102  # 액추에이터 속도 명령
    ACTUATOR_STATUS        = 0x201  # 액추에이터 상태 응답
    ACTUATOR_FAULT         = 0x301  # 오류 알림
    HEARTBEAT              = 0x700  # 생존 신호


# ── CAN 프레임 ────────────────────────────────────────────────────────────
@dataclass
class CANFrame:
    can_id: int
    data: bytes
    timestamp: float = field(default_factory=time.time)

    @property
    def dlc(self) -> int:
        return len(self.data)

    def __str__(self):
        ts = datetime.fromtimestamp(self.timestamp).strftime("%H:%M:%S.%f")[:-3]
        data_hex = " ".join(f"{b:02X}" for b in self.data)
        try:
            name = CanID(self.can_id).name
        except ValueError:
            name = "UNKNOWN"
        return f"[{ts}] ID=0x{self.can_id:03X} ({name:<26}) DLC={self.dlc} Data=[{data_hex}]"


# ── CAN Bus (공유 버스 시뮬레이션) ───────────────────────────────────────
class CANBus:
    def __init__(self):
        self._subscribers: dict[int, list[queue.Queue]] = {}
        self._lock = threading.Lock()
        self.frame_log: list[CANFrame] = []

    def subscribe(self, can_id: int, q: queue.Queue):
        with self._lock:
            self._subscribers.setdefault(can_id, []).append(q)

    def send(self, frame: CANFrame):
        self.frame_log.append(frame)
        print(f"  TX {frame}")
        with self._lock:
            for q in self._subscribers.get(frame.can_id, []):
                q.put(frame)


# ── 송신기: Flight Controller (명령 송신) ────────────────────────────────
class FlightController:
    def __init__(self, bus: CANBus):
        self.bus = bus

    def send_position_command(self, target_deg: float):
        """액추에이터 목표 각도 명령 (단위: 0.1도, -900 ~ +900)"""
        raw = int(target_deg * 10)
        data = struct.pack(">h", raw)   # big-endian signed short
        frame = CANFrame(CanID.ACTUATOR_POSITION_CMD, data)
        print(f"\n[FlightController] 위치 명령 전송: {target_deg:.1f}°")
        self.bus.send(frame)

    def send_speed_command(self, rpm: int):
        """액추에이터 목표 속도 명령 (단위: RPM)"""
        data = struct.pack(">H", rpm)   # big-endian unsigned short
        frame = CANFrame(CanID.ACTUATOR_SPEED_CMD, data)
        print(f"\n[FlightController] 속도 명령 전송: {rpm} RPM")
        self.bus.send(frame)

    def send_heartbeat(self):
        frame = CANFrame(CanID.HEARTBEAT, bytes([0x01]))
        self.bus.send(frame)


# ── 수신기: Actuator Node (명령 수신 및 응답) ────────────────────────────
class ActuatorNode:
    def __init__(self, bus: CANBus, node_id: int = 1):
        self.bus = bus
        self.node_id = node_id
        self.current_position = 0.0   # 현재 각도 (도)
        self.current_speed = 0        # 현재 속도 (RPM)
        self.fault_code = 0x00        # 오류 없음

        # 수신할 CAN ID 등록
        self._q: queue.Queue = queue.Queue()
        bus.subscribe(CanID.ACTUATOR_POSITION_CMD, self._q)
        bus.subscribe(CanID.ACTUATOR_SPEED_CMD, self._q)
        bus.subscribe(CanID.HEARTBEAT, self._q)

    def process_next(self, timeout: float = 0.5) -> bool:
        try:
            frame = self._q.get(timeout=timeout)
        except queue.Empty:
            return False

        if frame.can_id == CanID.ACTUATOR_POSITION_CMD:
            raw = struct.unpack(">h", frame.data)[0]
            target = raw / 10.0
            print(f"\n[Actuator#{self.node_id}] 위치 명령 수신: {target:.1f}°")
            self._move_to(target)

        elif frame.can_id == CanID.ACTUATOR_SPEED_CMD:
            target_rpm = struct.unpack(">H", frame.data)[0]
            print(f"[Actuator#{self.node_id}] 속도 명령 수신: {target_rpm} RPM")
            self.current_speed = target_rpm
            self._send_status()

        elif frame.can_id == CanID.HEARTBEAT:
            print(f"[Actuator#{self.node_id}] Heartbeat 수신 → 응답")
            self._send_status()

        return True

    def _move_to(self, target_deg: float):
        """위치 이동 시뮬레이션 (단순 선형 이동)"""
        step = 5.0 if target_deg > self.current_position else -5.0
        while abs(self.current_position - target_deg) > 0.5:
            self.current_position += step
            if abs(self.current_position) > 90.0:
                self.fault_code = 0x01   # 범위 초과 오류
                self._send_fault()
                self.current_position -= step
                return
        self.current_position = target_deg
        print(f"  → 이동 완료: {self.current_position:.1f}°")
        self._send_status()

    def _send_status(self):
        pos_raw = int(self.current_position * 10)
        data = struct.pack(">hHB",
                           pos_raw,               # 현재 각도
                           self.current_speed,    # 현재 속도
                           self.fault_code)       # 오류 코드
        frame = CANFrame(CanID.ACTUATOR_STATUS, data)
        print(f"  RX {frame}")
        self.bus.send(frame)

    def _send_fault(self):
        data = struct.pack(">BB", self.node_id, self.fault_code)
        frame = CANFrame(CanID.ACTUATOR_FAULT, data)
        print(f"  !! FAULT {frame}")
        self.bus.send(frame)


# ── 시나리오 실행 ─────────────────────────────────────────────────────────
def run_simulation():
    print("=" * 65)
    print("  CAN Bus Simulator — 항공용 액추에이터 제어 시뮬레이션")
    print("=" * 65)

    bus = CANBus()
    fc  = FlightController(bus)
    act = ActuatorNode(bus, node_id=1)

    scenarios = [
        ("Heartbeat 전송",           lambda: fc.send_heartbeat()),
        ("위치 명령: +30.0°",        lambda: fc.send_position_command(30.0)),
        ("위치 명령: -45.5°",        lambda: fc.send_position_command(-45.5)),
        ("속도 명령: 1200 RPM",      lambda: fc.send_speed_command(1200)),
        ("위치 명령: +95.0° (범위초과)", lambda: fc.send_position_command(95.0)),
    ]

    for title, action in scenarios:
        print(f"\n{'─'*65}")
        print(f"  [시나리오] {title}")
        print(f"{'─'*65}")
        action()
        time.sleep(0.1)
        act.process_next()
        time.sleep(0.3)

    print(f"\n{'='*65}")
    print(f"  시뮬레이션 완료 — 총 {len(bus.frame_log)}개 프레임 송수신")
    print(f"{'='*65}")

    print("\n[전체 프레임 로그]")
    for f in bus.frame_log:
        print(f"  {f}")


if __name__ == "__main__":
    run_simulation()
