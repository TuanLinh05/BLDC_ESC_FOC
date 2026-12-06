"""Verify STM32F401CCU6 Sensorless v2.0 Zephyr image bounds, Cortex-M4 vector table, and HEX checksums."""
from __future__ import annotations

import json
import struct
import sys
from pathlib import Path


def _is_valid_thumb_flash(addr: int) -> bool:
    return 0x08000001 <= addr < 0x08020000 and (addr & 1) == 1


def main() -> int:
    if len(sys.argv) != 4:
        print("Usage: verify_hex.py <bin_path> <hex_path> <dist_dir>")
        return 2

    bin_path = Path(sys.argv[1])
    hex_path = Path(sys.argv[2])
    dist_dir = Path(sys.argv[3])

    bin_bytes = bin_path.read_bytes()
    hex_lines = [line.strip() for line in hex_path.read_text(encoding="ascii").splitlines() if line.strip()]

    if len(bin_bytes) > 131072:
        print(f"FAIL: firmware image {len(bin_bytes)} B exceeds 128 KB code_partition!")
        return 1
    if len(bin_bytes) < 512:
        print("FAIL: firmware image unexpectedly tiny!")
        return 1

    sp, reset, _nmi, _hf = struct.unpack_from("<4I", bin_bytes, 0)
    systick = struct.unpack_from("<I", bin_bytes, 15 * 4)[0]
    tim1_cc = struct.unpack_from("<I", bin_bytes, (16 + 27) * 4)[0]
    tim2    = struct.unpack_from("<I", bin_bytes, (16 + 28) * 4)[0]
    dma2_s0 = struct.unpack_from("<I", bin_bytes, (16 + 56) * 4)[0]
    otg_fs  = struct.unpack_from("<I", bin_bytes, (16 + 67) * 4)[0]

    if not (0x20000000 <= sp <= 0x20010000):
        print(f"FAIL: invalid initial SP 0x{sp:08X}")
        return 1
    for name, addr in (
        ("Reset", reset),
        ("SysTick", systick),
        ("TIM1_CC", tim1_cc),
        ("TIM2", tim2),
        ("DMA2_Stream0", dma2_s0),
        ("OTG_FS", otg_fs),
    ):
        if not _is_valid_thumb_flash(addr):
            print(f"FAIL: invalid {name} vector 0x{addr:08X}")
            return 1

    eof_seen = False
    for idx, line in enumerate(hex_lines, 1):
        if not line.startswith(":"):
            print(f"FAIL: bad HEX line {idx}")
            return 1
        raw = bytes.fromhex(line[1:])
        if (sum(raw) & 0xFF) != 0:
            print(f"FAIL: bad HEX checksum at line {idx}")
            return 1
        if raw[3] == 1:
            eof_seen = True
    if not eof_seen:
        print("FAIL: missing Intel HEX EOF record")
        return 1

    info = {
        "firmware": "2.5.0-sensorless-f401 (A2212 1000KV bench-optimized)",
        "board": "blackpill_f401cc (STM32F401CCU6, 256 KB Flash, 64 KB SRAM)",
        "hardware": "ESC_BTL_01122026 (TIM1+TIM2 ISR + ADC1-DMA2_Stream0 + LM339 ZCD)",
        "zephyr": "3.7.0",
        "transport": "USB-C CDC ACM only (physical UARTs disabled)",
        "flash_bytes": len(bin_bytes),
        "code_partition_bytes": 131072,
        "hex_records": len(hex_lines),
        "sp": f"0x{sp:08X}",
        "reset": f"0x{reset:08X}",
        "systick": f"0x{systick:08X}",
        "tim1_cc": f"0x{tim1_cc:08X}",
        "tim2": f"0x{tim2:08X}",
        "dma2_s0": f"0x{dma2_s0:08X}",
        "otg_fs": f"0x{otg_fs:08X}",
    }
    (dist_dir / "build_info.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(f"BUILD OK -> {hex_path} ({len(bin_bytes)} bytes / 131072 B, {len(hex_lines)} HEX records)")
    print(
        f"  SP=0x{sp:08X}  Reset=0x{reset:08X}  TIM1_CC=0x{tim1_cc:08X}  "
        f"TIM2=0x{tim2:08X}  DMA2_S0=0x{dma2_s0:08X}  OTG_FS=0x{otg_fs:08X}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
