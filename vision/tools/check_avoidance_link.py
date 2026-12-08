#!/usr/bin/env python3
"""只检查下位机V2避障能力，不等待启动、不发送任何运动命令。"""
import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C
from src.protocol import Link, LinkError
from src.protocol_v2 import Capability


def parse_args():
    parser = argparse.ArgumentParser(description="new_gc 避障串口能力检查")
    parser.add_argument("--port", default=C.SERIAL_PORT)
    parser.add_argument("--timeout", type=float, default=C.V2_HANDSHAKE_TIMEOUT_S)
    parser.add_argument("--trace", action="store_true", help="打印串口原始字节")
    return parser.parse_args()


def main():
    args = parse_args()
    link = None
    try:
        link = Link(args.port, C.SERIAL_BAUDRATE, trace=args.trace)
        hello = link.negotiate_v2(timeout=args.timeout)
        scan = bool(hello.feature_mask & Capability.ULTRASONIC_SCAN)
        print(
            "V2避障链路检查通过: "
            f"协议版本={hello.protocol_version}, "
            f"能力版本={hello.capability_version}, "
            f"功能位=0x{hello.feature_mask:08X}, 扫描能力={scan}"
        )
        return 0
    except (LinkError, OSError, ValueError) as exc:
        print(f"V2避障链路检查失败: {exc}", file=sys.stderr)
        return 1
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    raise SystemExit(main())
