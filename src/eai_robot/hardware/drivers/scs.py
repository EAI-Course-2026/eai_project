"""飞特 SCS 基础协议；实现是插件发行包里的 `eai_scs215`（纯 pyserial，不导入 lerobot）。"""
from eai_scs215.protocol import Bus, ProtocolError, StatusError, command, parse_reply

__all__ = ["Bus", "ProtocolError", "StatusError", "command", "parse_reply"]
