"""飞特 SCS 基础协议；只使用传入的串口对象（reset_input_buffer/write/read/flush），不依赖 lerobot。"""
import time

INSTRUCTION_PING = 1
INSTRUCTION_READ = 2
INSTRUCTION_WRITE = 3
INSTRUCTION_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE
STATUS_LENGTH = 6  # FF FF ID LEN ERROR CHKSUM
GOAL_POSITION = (42, 2)  # 目标位置寄存器（地址, 字节数）


class ProtocolError(RuntimeError):
    pass


class StatusError(ProtocolError):
    """The servo answered with a nonzero error byte: it is present, but reports a fault."""


def command(servo_id, instruction, parameters):
    body = bytes([servo_id, len(parameters) + 2, instruction, *parameters])
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def parse_reply(raw, servo_id, count):
    if not raw:
        raise TimeoutError(f"ID {servo_id} 未回复")
    if (len(raw) != count + 6 or raw[:2] != b"\xff\xff"
            or raw[2] != servo_id or raw[3] != count + 2
            or sum(raw[2:]) & 255 != 255):
        raise ProtocolError(f"ID {servo_id} 回复无效：{raw.hex(' ')}")
    if raw[4]:
        raise StatusError(f"ID {servo_id} 故障状态：0x{raw[4]:02X}")
    return raw[5:-1]


class Bus:
    def __init__(self, ser):
        self.ser = ser

    def request(self, servo_id, instruction, parameters, count):
        self.ser.reset_input_buffer()
        self.ser.write(command(servo_id, instruction, parameters))
        return parse_reply(self.ser.read(count + 6), servo_id, count)

    # ---- 读 ----
    def read_bytes(self, servo_id, address, count):
        return self.request(servo_id, INSTRUCTION_READ, [address, count], count)

    def read(self, servo_id, address):
        return self.read_bytes(servo_id, address, 1)[0]

    def read_word(self, servo_id, address):
        # SCS series uses high byte first (STS3215 uses the opposite order).
        return int.from_bytes(self.read_bytes(servo_id, address, 2), "big")

    def ping(self, servo_id):
        """Send PING and read the model number; raises TimeoutError when nobody answers."""
        self.request(servo_id, INSTRUCTION_PING, [], 0)
        return self.read_word(servo_id, 3)

    def identity(self, servo_id):
        self.request(servo_id, 1, [], 0)
        got = self.read(servo_id, 5)
        if got != servo_id:
            raise ProtocolError(f"ID {servo_id} 的编号寄存器实际为 {got}")
        return got

    # ---- 写 ----
    def write_bytes(self, servo_id, address, data, *, acknowledge=True):
        """Write one register.

        With `acknowledge` the servo's status reply is awaited and checked, so a lost packet is an
        error. Without it the write is sent alone and only an independent read-back can confirm it.
        """
        packet = command(servo_id, INSTRUCTION_WRITE, [address, *data])
        self.ser.reset_input_buffer()
        if self.ser.write(packet) != len(packet):
            raise ProtocolError(f"ID {servo_id} 写入不完整")
        if not acknowledge:
            self.ser.flush()
            return
        status = self.ser.read(STATUS_LENGTH)
        if len(status) != STATUS_LENGTH:
            raise TimeoutError(f"ID {servo_id} 未回复写入应答")
        parse_reply(status, servo_id, 0)

    def write(self, servo_id, address, value):
        self.write_bytes(servo_id, address, [value], acknowledge=False)
        # 写入应答可能关闭；改号应答也可能使用旧 ID。以独立回读为准。
        time.sleep(0.03)

    def write_word(self, servo_id, address, value):
        self.write_bytes(servo_id, address, list(value.to_bytes(2, "big")), acknowledge=False)
        time.sleep(0.03)

    def verified_write(self, servo_id, address, value):
        self.write(servo_id, address, value)
        got = self.read(servo_id, address)
        if got != value:
            raise ProtocolError(f"ID {servo_id} 地址 {address} 回读 {got}，预期 {value}")

    def verified_word(self, servo_id, address, value):
        self.ser.reset_input_buffer()
        self.ser.write(command(servo_id, INSTRUCTION_WRITE, [address, *value.to_bytes(2, "big")]))
        self.ser.read(STATUS_LENGTH)
        if self.read_word(servo_id, address) != value:
            raise ProtocolError(f"ID {servo_id} 地址 {address} 写入回读不一致")

    # ---- 同步写（广播，无应答） ----
    def sync_write(self, address, size, targets):
        parameters = [address, size]
        for servo_id, value in targets.items():
            if not 1 <= servo_id <= 253 or not 0 <= value < 256 ** size:
                raise ValueError("SCS215 ID/写入值无效")
            parameters.extend([servo_id, *value.to_bytes(size, "big")])
        if not targets:
            raise ValueError("同步目标不能为空")
        packet = command(BROADCAST_ID, INSTRUCTION_SYNC_WRITE, parameters)
        if self.ser.write(packet) != len(packet):
            raise ProtocolError("同步写入不完整")
        self.ser.flush()

    def sync_positions(self, targets):
        self.sync_write(*GOAL_POSITION, targets)
