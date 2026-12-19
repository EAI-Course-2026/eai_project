"""A virtual chain of SCS215 servos behind a fake serial port.

Bytes in, bytes out: packet framing, checksums, status bytes, silent servos and an unplugged
cable are produced here. The bus, robot, standard CLI and application paths under test then run
their real serial code. No serial port or camera is opened.

Register addresses are the SCS series ones from the Feetech manual, written out here on purpose
so the test does not borrow them from the implementation under test.
"""

from contextlib import ExitStack, contextmanager
from unittest.mock import Mock, patch

import numpy as np
import serial

from eai_robot.calibration.servo.results import load
from eai_robot.hardware.robots.so101 import DEFAULT_CALIBRATION
from lerobot_robot_scs215.safety import JOINTS

MODEL_NUMBER, LOCK, TORQUE = 3, 48, 40
MIN_LIMIT, MAX_LIMIT = 9, 11
SERVO_ID, GOAL, RUNNING_TIME, GOAL_VELOCITY = 5, 42, 44, 46
BAUD_RATE, RESPONSE_LEVEL = 6, 8
PRESENT_POSITION, PRESENT_LOAD, PRESENT_VOLTAGE, STATUS = 56, 60, 62, 65
REGISTER_NAMES = {
    MODEL_NUMBER: "Model_Number", SERVO_ID: "ID", BAUD_RATE: "Baud_Rate",
    RESPONSE_LEVEL: "Response_Status_Level", MIN_LIMIT: "Min_Position_Limit",
    MAX_LIMIT: "Max_Position_Limit", TORQUE: "Torque_Enable", GOAL: "Goal_Position",
    RUNNING_TIME: "Running_Time", GOAL_VELOCITY: "Goal_Velocity", LOCK: "Lock",
    PRESENT_POSITION: "Present_Position", STATUS: "Status",
}
SIZES = {MODEL_NUMBER: 2, MIN_LIMIT: 2, MAX_LIMIT: 2, GOAL: 2, RUNNING_TIME: 2, GOAL_VELOCITY: 2, PRESENT_POSITION: 2}
# Writable only from a maintenance tool: a normal control session never touches them.
EEPROM = {LOCK, MIN_LIMIT, MAX_LIMIT, MODEL_NUMBER, SERVO_ID, BAUD_RATE, RESPONSE_LEVEL}


def word(data, index):
    return int.from_bytes(data[index : index + 2], "big")


def status_packet(servo_id, error=0):
    body = bytes([servo_id, 2, error])
    return b"\xff\xff" + body + bytes([~sum(body) & 0xFF])


class SimulatedArm:
    """Six servos with the shared calibration; `torque`, `positions` and `status` are live state."""

    def __init__(self):
        self.voltage = 50
        self.calibration = load(DEFAULT_CALIBRATION)
        self.joints = {c.id: name for name, c in self.calibration.items()}
        self.positions = {n: (c.range_min + c.range_max) // 2 for n, c in self.calibration.items()}
        self.velocities = dict.fromkeys(self.calibration, 0)
        self.torque = dict.fromkeys(JOINTS, 0)
        self.status = dict.fromkeys(JOINTS, 0)
        self.limits = {n: (c.range_min, c.range_max) for n, c in self.calibration.items()}
        self.models = dict.fromkeys(self.joints.values(), 1315)
        self.ids = {joint: servo_id for servo_id, joint in self.joints.items()}
        self.quiet = set()  # joints that do not answer
        self.refuse = set()  # (joint, register, value) writes the servo ignores, without answering
        self.ack_writes = True  # False: servos configured not to answer write requests
        self.drop_sync = False  # lose every sync write (no acknowledgement exists to notice)
        self.unplugged = False
        self.writes = []  # accepted writes as (register, joint, raw value)
        self.refused = []  # writes the servo ignored, same shape
        self.packets = []  # every request frame received
        self.port = None
        self.camera = Mock(height=2, width=3, is_connected=False)
        self.camera.async_read.return_value = np.zeros((2, 3, 3), dtype=np.uint8)
        self.camera.connect.side_effect = lambda: setattr(self.camera, "is_connected", True)
        self.camera.disconnect.side_effect = lambda: setattr(self.camera, "is_connected", False)

    # ---- serial port, as the bus sees it ----
    def open(self, port, baudrate):
        self.port = FakeSerial(self, baudrate)
        return self.port

    def _handle(self, frame):
        if len(frame) < 6 or sum(frame[2:]) & 255 != 255:
            return  # a real servo ignores a frame with a bad checksum: silence follows
        servo_id, length, instruction = frame[2], frame[3], frame[4]
        parameters = frame[5:-1]
        broadcast = servo_id == 0xFE
        if instruction == 0x83 and broadcast:
            if self.drop_sync:
                return
            address, size = parameters[0], parameters[1]
            for offset in range(2, len(parameters), 1 + size):
                self._write(parameters[offset], address, parameters[offset + 1 : offset + 1 + size], answer=False)
            return
        joint = self.joints.get(servo_id)
        if joint is None or joint in self.quiet or broadcast:
            return
        if instruction == 1:  # PING
            self.port._send(status_packet(servo_id, self.status[joint]))
        elif instruction == 2:  # READ
            self._read(servo_id, joint, parameters[0], parameters[1])
        elif instruction == 3:  # WRITE
            self._write(servo_id, parameters[0], parameters[1:])

    def _read(self, servo_id, joint, address, count):
        if address == MODEL_NUMBER:
            data = self.models[joint].to_bytes(2, "big")
        elif address == SERVO_ID:
            data = bytes([self.ids[joint]])
        elif address == MIN_LIMIT:
            data = self.limits[joint][0].to_bytes(2, "big")
        elif address == MAX_LIMIT:
            data = self.limits[joint][1].to_bytes(2, "big")
        elif address == TORQUE:
            data = bytes([self.torque[joint]])
        elif address == GOAL:
            data = self.positions[joint].to_bytes(2, "big")
        elif address == RUNNING_TIME:
            data = b"\x00\x00"
        elif address == PRESENT_POSITION:
            data = self.positions[joint].to_bytes(2, "big")
        elif address == PRESENT_LOAD:
            data = b"\x00\x00"
        elif address == PRESENT_VOLTAGE:
            data = bytes([self.voltage])
        elif address == STATUS:
            data = bytes([self.status[joint]])
        else:
            return  # not a register this servo has: no reply
        body = bytes([servo_id, count + 2, self.status[joint]]) + data[:count]
        self.port._send(b"\xff\xff" + body + bytes([~sum(body) & 0xFF]))

    def _write(self, servo_id, address, data, answer=True):
        joint = self.joints.get(servo_id)
        value = int.from_bytes(data, "big")
        if joint is None:
            return
        entry = (REGISTER_NAMES.get(address, hex(address)), joint, value)
        if (joint, address, value) in self.refuse:
            self.refused.append(entry)
            return
        self.writes.append(entry)  # unknown addresses included, so a stray write is visible
        if address == SERVO_ID:
            self.ids[joint] = value
        elif address == TORQUE:
            self.torque[joint] = value
        elif address == GOAL:
            self.positions[joint] = value
        elif address == GOAL_VELOCITY:
            self.velocities[joint] = value
        # Running_Time and the EEPROM registers are recorded but never applied.
        if answer and self.ack_writes:
            self.port._send(status_packet(servo_id, self.status[joint]))

    # ---- test seams ----
    @contextmanager
    def active(self):
        with ExitStack() as stack:
            stack.enter_context(patch("lerobot_robot_scs215.bus.open_serial", side_effect=self.open))
            stack.enter_context(patch("lerobot_robot_scs215.robot.make_cameras_from_configs", side_effect=lambda cfg: {name: self.camera for name in cfg}))
            stack.enter_context(patch("lerobot_robot_scs215.bus.time.sleep"))
            yield self


class FakeSerial:
    """pyserial's interface as the bus uses it, backed by `SimulatedArm`."""

    def __init__(self, arm, baudrate):
        self.arm, self.baudrate, self.is_open, self.exclusive = arm, baudrate, True, False
        self._rx = bytearray()
        self._partial = b""

    def _send(self, data):
        self._rx.extend(data)

    def write(self, data):
        data = bytes(data)
        if self.arm.unplugged:
            raise serial.SerialException("device reports readiness to read but returned no data (device disconnected)")
        self._partial += data
        while True:
            start = self._partial.find(b"\xff\xff")
            if start < 0 or len(self._partial) - start < 6:
                break
            length = self._partial[start + 3]
            frame, self._partial = self._partial[start : start + length + 4], self._partial[start + length + 4 :]
            self.arm.packets.append(frame)
            self.arm._handle(frame)
        return len(data)

    def read(self, size):
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out

    def reset_input_buffer(self):
        self._rx.clear()

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    def fileno(self):
        raise OSError("no file descriptor behind a simulated port")
