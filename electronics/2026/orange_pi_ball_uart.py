"""Orange Pi side of the STM32 direct stepper-control UART protocol.

The vision/controller code calculates a signed motor speed in RPM. Positive
and negative values select opposite directions; zero stops the motor.
"""

from __future__ import annotations

import struct
import time
from typing import Optional

import serial


HEADER = b"\xAA\x55"
FRAME_LENGTH = 8
TYPE_TARGET = 0x10
TYPE_MOTOR_CONTROL = 0x21
TYPE_PHASE_DONE = 0x22

PHASE_STOP = 0
PHASE_PLUS = 1
PHASE_MINUS = 2
PHASE_CENTER = 3
PHASE_CURRENT = 4

MAX_ABS_SPEED_RPM = 120


def crc8_atm(data: bytes) -> int:
    """CRC-8/ATM: polynomial 0x07, initial value 0x00."""
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class BallUartLink:
    def __init__(self, port: str, baudrate: int = 115200) -> None:
        self.serial = serial.Serial(port, baudrate=baudrate, timeout=0)
        self._rx = bytearray()
        self._phase = PHASE_STOP
        self._target_mm: Optional[float] = None
        self._tx_sequence = 0
        self._last_command_time = 0.0

    @property
    def phase(self) -> int:
        return self._phase

    @property
    def target_mm(self) -> Optional[float]:
        return self._target_mm

    @property
    def command_age_s(self) -> float:
        if self._last_command_time == 0.0:
            return float("inf")
        return time.monotonic() - self._last_command_time

    def close(self) -> None:
        self.serial.close()

    def _apply_target(
        self, phase: int, target_x10_mm: int, measured_position_mm: Optional[float]
    ) -> None:
        previous_phase = self._phase
        self._phase = phase
        self._last_command_time = time.monotonic()

        if phase == PHASE_STOP:
            self._target_mm = None
        elif phase in (PHASE_PLUS, PHASE_MINUS, PHASE_CENTER):
            self._target_mm = target_x10_mm / 10.0
        elif phase == PHASE_CURRENT:
            # TASK6 latches the position only when entering this phase.
            if previous_phase != PHASE_CURRENT and measured_position_mm is not None:
                self._target_mm = float(measured_position_mm)

    def poll_target(self, measured_position_mm: Optional[float] = None) -> None:
        waiting = self.serial.in_waiting
        if waiting:
            self._rx.extend(self.serial.read(waiting))

        while True:
            start = self._rx.find(HEADER)
            if start < 0:
                self._rx[:] = self._rx[-1:] if self._rx.endswith(HEADER[:1]) else b""
                return
            if start:
                del self._rx[:start]
            if len(self._rx) < FRAME_LENGTH:
                return

            frame = bytes(self._rx[:FRAME_LENGTH])
            if crc8_atm(frame[:7]) != frame[7]:
                del self._rx[0]
                continue
            del self._rx[:FRAME_LENGTH]

            if frame[2] != TYPE_TARGET:
                continue
            target_x10_mm = struct.unpack_from("<h", frame, 3)[0]
            self._apply_target(frame[6], target_x10_mm, measured_position_mm)

    def _send_frame(self, frame_type: int, value: int) -> bool:
        if self._phase == PHASE_STOP:
            return False

        frame = bytearray(FRAME_LENGTH)
        frame[0:2] = HEADER
        frame[2] = frame_type
        struct.pack_into("<h", frame, 3, value)
        frame[5] = self._tx_sequence
        frame[6] = self._phase
        frame[7] = crc8_atm(frame[:7])
        self.serial.write(frame)
        self._tx_sequence = (self._tx_sequence + 1) & 0xFF
        return True

    def send_motor_control(self, signed_speed_rpm: int) -> bool:
        """Send one direct motor command; call for every new control result."""
        speed = int(signed_speed_rpm)
        if not -MAX_ABS_SPEED_RPM <= speed <= MAX_ABS_SPEED_RPM:
            raise ValueError(
                f"signed_speed_rpm must be within +/-{MAX_ABS_SPEED_RPM} RPM"
            )
        return self._send_frame(TYPE_MOTOR_CONTROL, speed)

    def send_phase_done(self) -> bool:
        """Tell STM32 that the current TASK3 target is stably reached."""
        if self._phase not in (PHASE_PLUS, PHASE_MINUS):
            return False
        return self._send_frame(TYPE_PHASE_DONE, 0)

    def update(
        self,
        measured_position_mm: Optional[float],
        signed_speed_rpm: int,
        phase_done: bool = False,
    ) -> bool:
        """Poll the STM32 target, then send one controller output frame."""
        self.poll_target(measured_position_mm)
        if self._phase == PHASE_STOP:
            return False
        if phase_done:
            return self.send_phase_done()
        return self.send_motor_control(signed_speed_rpm)
