"""One SCS215 transport for direct scripts and the standard LeRobot Robot API.

The bus speaks the SCS protocol through `eai_scs215` and pyserial. It does not build on the
framework's Feetech driver, so it is the same code under the course fork 0.6.2 and official 0.7.0,
and neither rustypot nor the Feetech SDK takes part in any register access.
"""

import time

import serial
from lerobot.motors import Motor, MotorNormMode
from eai_scs215.protocol import Bus as ProtocolBus, ProtocolError, StatusError

from .safety import JOINTS, MODEL_NUMBER

DEFAULT_BAUDRATE = 1_000_000
READ_TIMEOUT_S = 0.1
WRITE_TIMEOUT_S = 0.2
# Seconds between an unacknowledged write and its read-back (the servo needs it before the
# register reflects the write).
WRITE_SETTLE_S = 0.02
RESOLUTION = 1024

# (address, size) of every register the plugin touches. SCS215, protocol 1.
SCS215_CONTROL_TABLE = {
    "Model_Number": (3, 2),
    "ID": (5, 1),
    "Baud_Rate": (6, 1),
    "Response_Status_Level": (8, 1),
    "Min_Position_Limit": (9, 2),
    "Max_Position_Limit": (11, 2),
    "Torque_Enable": (40, 1),
    "Goal_Position": (42, 2),
    "Running_Time": (44, 2),
    "Goal_Velocity": (46, 2),
    "Lock": (48, 1),
    "Present_Position": (56, 2),
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
    "Status": (65, 1),
}
BAUDRATES = {1_000_000: 0, 500_000: 1, 250_000: 2, 128_000: 3, 115_200: 4, 76_800: 5, 57_600: 6, 38_400: 7}


def open_serial(port, baudrate):
    """The only place a serial port is opened; tests replace this with a simulated device."""
    return serial.Serial(port, baudrate, timeout=READ_TIMEOUT_S, write_timeout=WRITE_TIMEOUT_S)


class PortHandler:
    """Serial port access with the names the application already uses (`ser`, `clearPort`, `closePort`)."""

    def __init__(self):
        self.ser = None

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def clearPort(self):
        if self.is_open:
            self.ser.reset_input_buffer()

    def closePort(self):
        ser, self.ser = self.ser, None
        if ser is not None and ser.is_open:
            ser.close()


def encode_sign_magnitude(value, sign_bit_index):
    magnitude = abs(value)
    if magnitude >= 1 << sign_bit_index:
        raise ValueError(f"Magnitude {magnitude} exceeds {sign_bit_index} bits")
    return (1 << sign_bit_index) | magnitude if value < 0 else magnitude


def decode_sign_magnitude(encoded, sign_bit_index):
    return -(encoded & ((1 << sign_bit_index) - 1)) if encoded >> sign_bit_index & 1 else encoded


class SCS215MotorsBus:
    protocol_version = 1
    model_number_table = {"scs215": MODEL_NUMBER}
    model_resolution_table = {"scs215": RESOLUTION}
    model_baudrate_table = {"scs215": dict(BAUDRATES)}
    model_encoding_table = {"scs215": {"Present_Load": 10}}
    model_ctrl_table = {"scs215": dict(SCS215_CONTROL_TABLE)}
    normalized_data = frozenset({"Goal_Position", "Present_Position"})
    apply_drive_mode = True
    supports_sync_read = False  # SCS protocol 1 has no sync read

    def __init__(
        self,
        port,
        motors=None,
        calibration=None,
        protocol_version=1,
        *,
        baudrate=DEFAULT_BAUDRATE,
    ):
        if protocol_version != 1:
            raise ValueError("SCS215 requires protocol 1")
        if baudrate not in BAUDRATES:
            raise ValueError("Unsupported SCS215 baudrate")
        if motors is None:
            motors = {
                name: Motor(
                    sid,
                    "scs215",
                    MotorNormMode.RANGE_0_100 if name == "gripper" else MotorNormMode.RANGE_M100_100,
                )
                for sid, name in enumerate(JOINTS, 1)
            }
        if any(m.model != "scs215" for m in motors.values()):
            raise ValueError("This bus only supports SCS215")
        ids = [m.id for m in motors.values()]
        if len(set(ids)) != len(ids) or any(not 1 <= i <= 253 for i in ids):
            raise ValueError("Motor ids must be unique and in 1..253")
        self.port = port
        self.motors = motors
        self.calibration = dict(calibration or {})
        self.configured_baudrate = baudrate
        self.hardware_limits = {}
        self.port_handler = PortHandler()
        self._bus = None

    # ---- 命名与列表 ----
    def _id_to_name(self, motor_id):
        for name, motor in self.motors.items():
            if motor.id == motor_id:
                return name
        raise KeyError(f"No motor with id {motor_id}")

    def _get_motors_list(self, motors=None):
        if motors is None:
            return list(self.motors)
        if isinstance(motors, (str, int)):
            motors = [motors]
        return [m if isinstance(m, str) else self._id_to_name(m) for m in motors]

    @property
    def is_connected(self):
        return self.port_handler.is_open

    def _check_not_connected(self):
        if not self.is_connected:
            raise ConnectionError("The bus is not connected")

    # ---- 连接 ----
    def connect(self, handshake=False, *, validate_calibration=True):
        """Open the port read-only and check every motor's identity, limits and calibration.

        Nothing is written: a motor that already has torque keeps it. Any failed check closes the
        port again before the error propagates.
        """
        if self.is_connected:
            raise ConnectionError("The bus is already connected")
        try:
            self.port_handler.ser = open_serial(self.port, self.configured_baudrate)
        except (FileNotFoundError, OSError, serial.SerialException) as error:
            raise ConnectionError(
                f"\nCould not connect on port '{self.port}': {error}"
            ) from error
        self._bus = ProtocolBus(self.port_handler.ser)
        try:
            for name in self.motors:
                try:
                    if self.ping(name, num_retry=2, raise_on_error=True) != MODEL_NUMBER:
                        raise RuntimeError(f"expected SCS215 model {MODEL_NUMBER}")
                    if self.read("ID", name, normalize=False) != self.motors[name].id:
                        raise RuntimeError("ID mismatch")
                    low = self.read("Min_Position_Limit", name, normalize=False)
                    high = self.read("Max_Position_Limit", name, normalize=False)
                    if not 0 <= low < high <= 1023:
                        raise RuntimeError(f"invalid EEPROM limits {low}..{high}")
                    self.hardware_limits[name] = (low, high)
                    if validate_calibration and name in self.calibration:
                        c = self.calibration[name]
                        if c.range_min < low or c.range_max > high:
                            raise RuntimeError("calibration exceeds current EEPROM limits")
                except StatusError:
                    raise  # already names the motor
                except (ConnectionError, ProtocolError) as error:
                    raise RuntimeError(f"{name}: {error}") from error
        except BaseException:
            self.hardware_limits = {}
            self.disconnect()
            raise

    def disconnect(self, disable_torque=False):
        """Close the port. With `disable_torque` the torque is released first (verified writes)."""
        if disable_torque and self.is_connected:
            self.disable_torque()
        self._bus = None
        self.port_handler.closePort()

    def configure_motors(self, *args, **kwargs):
        # No STS PID, mode, return-delay or acceleration writes on SCS215 connect.
        pass

    def write_calibration(self, *args, **kwargs):
        raise RuntimeError(
            "EEPROM limit updates require explicit maintenance; normal calibration is software-only"
        )

    # ---- 原始读写 ----
    def _retry(self, operation, num_retry, message, motor):
        """Run one round trip; a silent or noisy line is retried, a servo fault is not."""
        for attempt in range(1 + num_retry):
            try:
                return operation()
            except StatusError as error:
                raise StatusError(f"'{motor}': {error}") from error  # the servo answered with a fault
            except (TimeoutError, ProtocolError, serial.SerialException, OSError) as error:
                if attempt == num_retry:
                    raise ConnectionError(
                        f"{message} '{motor}' after {num_retry + 1} tries. "
                        f"{type(error).__name__}: {error}"
                    ) from error

    def ping(self, motor, num_retry=0, raise_on_error=False):
        """The model number the motor answers with; `None` on a failed ping unless `raise_on_error`."""
        self._check_not_connected()
        name = self._get_motors_list(motor)[0]
        servo_id = self.motors[name].id
        try:
            return self._retry(
                lambda: self._bus.ping(servo_id),
                num_retry,
                f"Failed to ping",
                name,
            )
        except ConnectionError:
            if raise_on_error:
                raise
            return None

    def read(self, data_name, motor, *, normalize=True, num_retry=0):
        self._check_not_connected()
        name = self._get_motors_list(motor)[0]
        servo_id = self.motors[name].id
        address, size = self.model_ctrl_table["scs215"][data_name]
        raw = self._retry(
            lambda: int.from_bytes(self._bus.read_bytes(servo_id, address, size), "big"),
            num_retry,
            f"Failed to read '{data_name}' on id_={servo_id}",
            name,
        )
        sign_bit = self.model_encoding_table["scs215"].get(data_name)
        if sign_bit is not None:
            raw = decode_sign_magnitude(raw, sign_bit)
        if normalize and data_name in self.normalized_data:
            return self._normalize({servo_id: raw})[servo_id]
        return raw

    def sync_read(self, *args, **kwargs):
        raise NotImplementedError("SCS protocol 1 has no sync read")

    def _raw_value(self, data_name, servo_id, value, normalize, size):
        raw = int(self._unnormalize({servo_id: value})[servo_id] if normalize and data_name in self.normalized_data else value)
        sign_bit = self.model_encoding_table["scs215"].get(data_name)
        if sign_bit is not None:
            raw = encode_sign_magnitude(raw, sign_bit)
        if not 0 <= raw < 256 ** size:
            raise ValueError(f"{data_name} value {raw} does not fit in {size} byte(s)")
        return raw

    def write(self, data_name, motor, value, *, normalize=True, num_retry=0):
        """Write one register and wait for the servo's acknowledgement."""
        self._check_not_connected()
        name = self._get_motors_list(motor)[0]
        servo_id = self.motors[name].id
        address, size = self.model_ctrl_table["scs215"][data_name]
        raw = self._raw_value(data_name, servo_id, value, normalize, size)
        self._retry(
            lambda: self._bus.write_bytes(servo_id, address, list(raw.to_bytes(size, "big"))),
            num_retry,
            f"Failed to write '{data_name}' on id_={servo_id} with '{raw}'",
            name,
        )

    def write_verified(self, register, motor, value):
        """Write without waiting for the acknowledgement, then confirm by reading the register back."""
        self._check_not_connected()
        name = self._get_motors_list(motor)[0]
        servo_id = self.motors[name].id
        address, size = self.model_ctrl_table["scs215"][register]
        raw = self._raw_value(register, servo_id, value, False, size)
        self._bus.write_bytes(servo_id, address, list(raw.to_bytes(size, "big")), acknowledge=False)
        time.sleep(WRITE_SETTLE_S)
        if self.read(register, name, normalize=False) != raw:
            raise RuntimeError(f"{name} {register}: write/readback mismatch")

    def sync_write(self, data_name, values, *, normalize=True, num_retry=0):
        """Broadcast one register to several motors; SCS sync write has no acknowledgement."""
        self._check_not_connected()
        if not isinstance(values, dict):
            values = {name: values for name in self.motors}
        address, size = self.model_ctrl_table["scs215"][data_name]
        raw = {self.motors[n].id: self._raw_value(data_name, self.motors[n].id, v, normalize, size) for n, v in values.items()}
        if data_name == "Goal_Position" and any(not 0 <= v < RESOLUTION for v in raw.values()):
            raise ValueError("Goal_Position must be in 0..1023")
        # The broadcast has no acknowledgement, so only the port itself can fail here.
        try:
            self._bus.sync_write(address, size, raw)
        except (serial.SerialException, OSError, ProtocolError) as error:
            raise ConnectionError(
                f"Failed to sync write '{data_name}' to {sorted(values)}: "
                f"{type(error).__name__}: {error}"
            ) from error

    # ---- 扭矩 ----
    def enable_torque(self, motors=None, num_retry=0):
        self._check_not_connected()
        names = self._get_motors_list(motors)
        try:
            for name in names:
                self.write_verified("Torque_Enable", name, 1)
        except BaseException as error:
            try:
                self.disable_torque(names)
            except Exception as cleanup_error:
                raise RuntimeError(f"Enable failed: {error}; release failed: {cleanup_error}") from error
            raise

    def disable_torque(self, motors=None, num_retry=0):
        if not self.is_connected:
            return
        errors = []
        for name in self._get_motors_list(motors):
            try:
                self.write_verified("Torque_Enable", name, 0)
            except Exception as e:
                errors.append(f"{name}: {e}")
        if errors:
            raise RuntimeError("Torque release failed: " + "; ".join(errors))

    # ---- 归一化 ----
    def _normalize(self, ids_values):
        if not self.calibration:
            raise RuntimeError("SCS215MotorsBus has no calibration registered.")
        normalized = {}
        for id_, value in ids_values.items():
            motor = self._id_to_name(id_)
            min_, max_ = self.calibration[motor].range_min, self.calibration[motor].range_max
            drive_mode = self.apply_drive_mode and self.calibration[motor].drive_mode
            if max_ == min_:
                raise ValueError(f"Invalid calibration for motor '{motor}': min and max are equal.")
            bounded = min(max_, max(min_, value))
            mode = self.motors[motor].norm_mode
            if mode is MotorNormMode.RANGE_M100_100:
                norm = ((bounded - min_) / (max_ - min_)) * 200 - 100
                normalized[id_] = -norm if drive_mode else norm
            elif mode is MotorNormMode.RANGE_0_100:
                norm = ((bounded - min_) / (max_ - min_)) * 100
                normalized[id_] = 100 - norm if drive_mode else norm
            else:
                raise NotImplementedError(f"Unsupported normalisation mode {mode}")
        return normalized

    def _unnormalize(self, ids_values):
        if not self.calibration:
            raise RuntimeError("SCS215MotorsBus has no calibration registered.")
        raw = {}
        for id_, value in ids_values.items():
            motor = self._id_to_name(id_)
            min_, max_ = self.calibration[motor].range_min, self.calibration[motor].range_max
            drive_mode = self.apply_drive_mode and self.calibration[motor].drive_mode
            if max_ == min_:
                raise ValueError(f"Invalid calibration for motor '{motor}': min and max are equal.")
            mode = self.motors[motor].norm_mode
            if mode is MotorNormMode.RANGE_M100_100:
                bounded = min(100.0, max(-100.0, -value if drive_mode else value))
                raw[id_] = int(((bounded + 100) / 200) * (max_ - min_) + min_)
            elif mode is MotorNormMode.RANGE_0_100:
                bounded = min(100.0, max(0.0, 100 - value if drive_mode else value))
                raw[id_] = int((bounded / 100) * (max_ - min_) + min_)
            else:
                raise NotImplementedError(f"Unsupported normalisation mode {mode}")
        return raw

    # ---- 校准 ----
    def record_ranges_of_motion(self, motors=None, display_values=True):
        """Read positions until ENTER; returns the observed (mins, maxes) per motor.

        A single fault frame ends the capture otherwise.  The capture only tracks
        position extremes, so a motor that answers with a fault is skipped for that
        frame and the fault is counted; the counts print when the capture ends.
        """
        from lerobot.utils.utils import enter_pressed, move_cursor_up

        names = self._get_motors_list(motors)
        faults = {}
        last = {}

        def read_positions():
            positions = {}
            for motor in names:
                try:
                    positions[motor] = self.read(
                        "Present_Position", motor, normalize=False, num_retry=5
                    )
                except StatusError as error:
                    key = f"{motor} 0x{str(error).rsplit('0x', 1)[-1]}"
                    faults[key] = faults.get(key, 0) + 1
            return positions

        start = read_positions()
        for _ in range(40):
            if len(start) == len(names):
                break
            time.sleep(0.05)
            start = read_positions()
        missing = [motor for motor in names if motor not in start]
        if missing:
            raise RuntimeError(f"No fault-free first reading for: {missing}")
        mins, maxes = dict(start), dict(start)
        last.update(start)
        finished = False
        while not finished:
            positions = read_positions()
            last.update(positions)
            for motor, value in positions.items():
                mins[motor] = min(mins[motor], value)
                maxes[motor] = max(maxes[motor], value)
            if display_values:
                print("\n-------------------------------------------")
                print(f"{'NAME':<15} | {'MIN':>6} | {'POS':>6} | {'MAX':>6}")
                for motor in names:
                    print(f"{motor:<15} | {mins[motor]:>6} | {last[motor]:>6} | {maxes[motor]:>6}")
            if enter_pressed():
                finished = True
            elif display_values:
                move_cursor_up(len(names) + 3)
            if not finished:
                time.sleep(0.02)
        if faults:
            print("\nFault frames skipped (position extremes unaffected):")
            for key, count in sorted(faults.items()):
                print(f"  {key}: {count}")
        same = [motor for motor in names if mins[motor] == maxes[motor]]
        if same:
            raise ValueError(f"Some motors have the same min and max values: {same}")
        return mins, maxes
