#!/usr/bin/env python3
"""Build the ABPK dual-variant OTA package for STM32 A/B slots.

Constants mirror stm32_bootloader/modules/slots/slots.h - keep in sync.

Outputs (into --out-dir):
  stm32.bin               ABPK package: 64 B header + slotA image + slotB image
  stm32_slotA_full.bin    slot image with a seq=1 header prepended.
                          Flashable verbatim at the slot base with
                          ST-Link/CubeProgrammer (recovery path).
  stm32_slotB_full.bin    same for slot B.
"""
import argparse
import binascii
import struct
import sys
from pathlib import Path

SLOT_MAGIC = 0x41425331  # "ABS1"
SLOT_HDR_SIZE = 512  # header area; struct is 64 B, rest zero padding (VTOR alignment)
SLOT_IMG_CAP = 0xE800 - SLOT_HDR_SIZE  # 58 KB slot minus header area

PKG_MAGIC = 0x4142504B  # "ABPK"
PKG_VERSION = 1
PKG_HDR_SIZE = 64


def crc32(data: bytes) -> int:
    return binascii.crc32(data) & 0xFFFFFFFF


def slot_header(image: bytes, seq: int) -> bytes:
    img_crc = crc32(image)
    f = [SLOT_MAGIC, seq, len(image), img_crc, 0] + [0] * 11
    hdr = struct.pack("<16I", *f)
    f[4] = crc32(hdr)
    return struct.pack("<16I", *f) + b"\x00" * (SLOT_HDR_SIZE - 64)


def package(img_a: bytes, img_b: bytes) -> bytes:
    f = [PKG_MAGIC, PKG_VERSION, len(img_a), len(img_b),
         crc32(img_a), crc32(img_b), 0] + [0] * 9
    hdr = struct.pack("<16I", *f)
    f[6] = crc32(hdr)
    return struct.pack("<16I", *f) + img_a + img_b


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--a-bin", required=True, help="slot A image .bin")
    ap.add_argument("--b-bin", required=True, help="slot B image .bin")
    ap.add_argument("--out-dir", required=True)
    args = ap.parse_args()

    img_a = Path(args.a_bin).read_bytes()
    img_b = Path(args.b_bin).read_bytes()
    for name, img in (("A", img_a), ("B", img_b)):
        if not (8 <= len(img) <= SLOT_IMG_CAP):
            print(f"error: slot {name} image {len(img)} B outside "
                  f"[8, {SLOT_IMG_CAP}]", file=sys.stderr)
            return 1

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "stm32.bin").write_bytes(package(img_a, img_b))
    (out / "stm32_slotA_full.bin").write_bytes(slot_header(img_a, 1) + img_a)
    (out / "stm32_slotB_full.bin").write_bytes(slot_header(img_b, 1) + img_b)
    print(f"stm32.bin: {PKG_HDR_SIZE + len(img_a) + len(img_b)} B "
          f"(A={len(img_a)} B={len(img_b)})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
