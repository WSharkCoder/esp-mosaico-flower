#!/usr/bin/env python3
"""Build the external flower_res data-partition image.

The firmware no longer embeds the large runtime payloads in the application
image. Instead this script stages a small deterministic container written to
the writable ``flower_res`` data partition by the System Update bundle:

    0x0000  header (magic "FLD1", version, entry count, total size, table offset)
    0x0020  entry table (name[32], offset, size, crc32, reserved)
    0x1000  payloads, each aligned to 4 KiB:
              petals.dat.z               cropped FLZ1 atlas
              hero.dat.z                 cropped FLZ1 atlas
              fx.dat.z                   cropped FLZ1 atlas
              prerender_v11.bin          original FLPR container
              prerender_scatter_v11.bin  original FLPR container

The cropped FLZ1 payloads reuse ``assets_src/prepare_assets.py`` so the device
frame subsets and placeholder packing stay in one place. Only container
padding uses zero bytes; payload bytes are copied unchanged, so the output hash
is stable for identical inputs.
"""
from __future__ import annotations

import argparse
import csv
import struct
import sys
import zlib
from pathlib import Path

DATA_MAGIC = 0x31444C46  # "FLD1"
DATA_VERSION = 1
DATA_RESERVED = 16
DATA_NAME_LEN = 32
DATA_ALIGN = 4096
DATA_HEADER = struct.Struct(f"<IHHII{DATA_RESERVED}s")
DATA_ENTRY = struct.Struct(f"<{DATA_NAME_LEN}sIIII")
COMPRESSED_ATLASES = ("petals.dat.z", "hero.dat.z", "fx.dat.z")
RAW_PAYLOADS = ("prerender_v11.bin", "prerender_scatter_v11.bin")
ENTRY_ORDER = COMPRESSED_ATLASES + RAW_PAYLOADS
PARTITION_LABEL = "flower_res"


def _integer(value: str) -> int:
    value = value.strip()
    if value.upper().endswith("K"):
        return int(value[:-1].strip(), 0) * 1024
    return int(value, 0)


def _partition_size(partition_csv: Path, label: str) -> int:
    with partition_csv.open(encoding="utf-8", newline="") as handle:
        reader = csv.reader(
            line for line in handle if not line.lstrip().startswith("#")
        )
        for row in reader:
            if row and row[0].strip() == label:
                return _integer(row[4])
    raise SystemExit(f"partition {label!r} not found in {partition_csv}")


def _align(value: int, alignment: int = DATA_ALIGN) -> int:
    return (value + alignment - 1) // alignment * alignment


def _import_prepare_assets(assets_src: Path):
    sys.path.insert(0, str(assets_src))
    try:
        import prepare_assets  # type: ignore
    finally:
        sys.path.pop(0)
    return prepare_assets


def build_image(assets_src: Path) -> tuple[bytes, dict[str, int]]:
    prepare_assets = _import_prepare_assets(assets_src)
    payloads: dict[str, bytes] = {}
    subsets = (
        ("petals.dat", prepare_assets.DEVICE_PETAL_FRAMES),
        ("hero.dat", prepare_assets.DEVICE_HERO_FRAMES),
        ("fx.dat", prepare_assets.DEVICE_FX_FRAMES),
    )
    for atlas, frames in subsets:
        payloads[atlas + ".z"] = prepare_assets.pack_device_atlas(
            (assets_src / atlas).read_bytes(), frames, atlas)
    for name in RAW_PAYLOADS:
        payloads[name] = (assets_src / name).read_bytes()

    table_offset = DATA_HEADER.size
    table_size = len(ENTRY_ORDER) * DATA_ENTRY.size
    payload_offset = _align(table_offset + table_size)
    entries = bytearray()
    body = bytearray()
    offsets: dict[str, int] = {}
    cursor = payload_offset
    for name in ENTRY_ORDER:
        data = payloads[name]
        cursor = _align(cursor)
        pad = cursor - payload_offset - len(body)
        if pad < 0:
            raise SystemExit("container payload alignment underflow")
        body.extend(b"\0" * pad)
        offsets[name] = cursor
        entries += DATA_ENTRY.pack(
            name.encode("ascii").ljust(DATA_NAME_LEN, b"\0"),
            cursor, len(data), zlib.crc32(data) & 0xFFFFFFFF, 0)
        body.extend(data)
        cursor += len(data)
    total_size = _align(cursor)
    pad = total_size - payload_offset - len(body)
    if pad < 0:
        raise SystemExit("container size accounting underflow")
    body.extend(b"\0" * pad)
    header = DATA_HEADER.pack(
        DATA_MAGIC, DATA_VERSION, len(ENTRY_ORDER), total_size,
        table_offset, b"\0" * DATA_RESERVED)
    prefix = header + bytes(entries)
    if len(prefix) > payload_offset:
        raise SystemExit("container header overlaps payload region")
    image = prefix + b"\0" * (payload_offset - len(prefix)) + bytes(body)
    if len(image) != total_size:
        raise SystemExit("container size accounting mismatch")
    return image, offsets


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets-src", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--partition-csv", type=Path,
        default=Path(__file__).resolve().parents[1] / "partitions.csv")
    parser.add_argument("--max-size", type=_integer,
                        help="override the capacity from partitions.csv")
    args = parser.parse_args()

    assets_src = args.assets_src.resolve()
    max_size = args.max_size
    if max_size is None:
        max_size = _partition_size(args.partition_csv, PARTITION_LABEL)
    image, offsets = build_image(assets_src)
    if len(image) > max_size:
        raise SystemExit(
            f"flower data image {len(image)} bytes exceeds {PARTITION_LABEL} "
            f"capacity {max_size} bytes")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(image)
    print(
        f"flower_data {args.output}: {len(image)} bytes "
        f"({len(image)}/{max_size} in {PARTITION_LABEL}); "
        + ", ".join(f"{name}={offsets[name]}" for name in ENTRY_ORDER))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
