#!/usr/bin/env python3
"""Apply the calligraphy 花语 mask to the ``text`` frame in ``assets_src/fx.dat``.

The MSA1 atlas stores straight RGB565 pixels followed by one 8-bit alpha byte
per pixel. This script finds the ``text`` frame by its FNV-1a 32-bit asset id
and rewrites only that frame's rectangle: every pixel gets the straight color
(243, 249, 255) and the grayscale coverage byte from
``assets_src/text_line_mask.png``. Header, frame table and every other atlas
pixel stay byte-identical; the file length is unchanged and re-running the
script is idempotent.
"""
from __future__ import annotations

import argparse
import struct
import zlib
from pathlib import Path

MAGIC = 0x3141534D  # "MSA1"
HEADER = struct.Struct("<IHHHHII")
FRAME = struct.Struct("<IHHHHhh")
TEXT_NAME = "text"
TEXT_WIDTH = 482
TEXT_HEIGHT = 44
TEXT_RGB = (243, 249, 255)


def _asset_id(name: str) -> int:
    value = 2166136261
    for byte in name.encode("utf-8"):
        value = ((value ^ byte) * 16777619) & 0xFFFFFFFF
    return value


def _rgb565(r: int, g: int, b: int) -> int:
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)


def _paeth(a: int, b: int, c: int) -> int:
    p = a + b - c
    pa = abs(p - a)
    pb = abs(p - b)
    pc = abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    if pb <= pc:
        return b
    return c


def load_gray_png(path: Path) -> tuple[int, int, bytes]:
    """Decode an 8-bit non-interlaced grayscale PNG using only the stdlib."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise SystemExit(f"not a PNG: {path}")
    pos = 8
    width = height = bit_depth = color_type = interlace = None
    idat = bytearray()
    while pos + 8 <= len(data):
        length, kind = struct.unpack_from(">I4s", data, pos)
        chunk = data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if kind == b"IHDR":
            width, height, bit_depth, color_type, _comp, _filt, interlace = \
                struct.unpack(">IIBBBBB", chunk)
        elif kind == b"IDAT":
            idat += chunk
        elif kind == b"IEND":
            break
    if width is None or height is None:
        raise SystemExit(f"missing IHDR in {path}")
    if bit_depth != 8 or color_type != 0 or interlace != 0:
        raise SystemExit(
            f"{path}: expected 8-bit non-interlaced grayscale PNG, got "
            f"depth={bit_depth} color={color_type} interlace={interlace}")
    if width != TEXT_WIDTH or height != TEXT_HEIGHT:
        raise SystemExit(
            f"{path}: expected {TEXT_WIDTH}x{TEXT_HEIGHT}, got {width}x{height}")
    raw = zlib.decompress(bytes(idat))
    stride = width
    expected = height * (1 + stride)
    if len(raw) != expected:
        raise SystemExit(f"{path}: unexpected scanline size {len(raw)} != {expected}")
    rows: list[bytearray] = []
    prev = bytearray(stride)
    off = 0
    for _ in range(height):
        filt = raw[off]
        row = bytearray(raw[off + 1:off + 1 + stride])
        off += 1 + stride
        if filt == 0:
            pass
        elif filt == 1:
            for x in range(1, stride):
                row[x] = (row[x] + row[x - 1]) & 0xFF
        elif filt == 2:
            for x in range(stride):
                row[x] = (row[x] + prev[x]) & 0xFF
        elif filt == 3:
            for x in range(stride):
                left = row[x - 1] if x else 0
                row[x] = (row[x] + ((left + prev[x]) >> 1)) & 0xFF
        elif filt == 4:
            for x in range(stride):
                left = row[x - 1] if x else 0
                up_left = prev[x - 1] if x else 0
                row[x] = (row[x] + _paeth(left, prev[x], up_left)) & 0xFF
        else:
            raise SystemExit(f"{path}: unsupported PNG filter {filt}")
        rows.append(row)
        prev = row
    return width, height, b"".join(bytes(row) for row in rows)


def apply_mask(atlas_path: Path, mask_path: Path) -> None:
    data = bytearray(atlas_path.read_bytes())
    if len(data) < HEADER.size:
        raise SystemExit(f"truncated atlas: {atlas_path}")
    magic, width, height, frame_count, flags, rgb_bytes, alpha_bytes = \
        HEADER.unpack_from(data)
    if magic != MAGIC or flags != 0:
        raise SystemExit(f"{atlas_path}: unexpected MSA1 header")
    pixels = width * height
    if rgb_bytes != pixels * 2 or alpha_bytes != pixels:
        raise SystemExit(f"{atlas_path}: unexpected atlas section sizes")
    frames_end = HEADER.size + frame_count * FRAME.size
    if len(data) != frames_end + rgb_bytes + alpha_bytes:
        raise SystemExit(f"{atlas_path}: file length does not match header")

    target_id = _asset_id(TEXT_NAME)
    matches = []
    for i in range(frame_count):
        entry = FRAME.unpack_from(data, HEADER.size + i * FRAME.size)
        if entry[0] == target_id:
            matches.append((i, entry))
    if len(matches) != 1:
        raise SystemExit(f"{atlas_path}: expected one '{TEXT_NAME}' frame, got {len(matches)}")
    index, (_fid, fx, fy, fw, fh, _px, _py) = matches[0]
    if fw != TEXT_WIDTH or fh != TEXT_HEIGHT:
        raise SystemExit(
            f"{atlas_path}: text frame is {fw}x{fh}, expected "
            f"{TEXT_WIDTH}x{TEXT_HEIGHT}")
    if fx < 0 or fy < 0 or fx + fw > width or fy + fh > height:
        raise SystemExit(f"{atlas_path}: text frame rectangle out of atlas bounds")

    mw, mh, mask = load_gray_png(mask_path)
    if mw != fw or mh != fh:
        raise SystemExit(f"{mask_path}: mask size {mw}x{mh} != frame {fw}x{fh}")

    rgb_off = frames_end
    alpha_off = rgb_off + rgb_bytes
    rgb565 = _rgb565(*TEXT_RGB)
    rgb_px = struct.pack("<H", rgb565)
    for row in range(fh):
        atlas_row = (fy + row) * width + fx
        mask_row = row * fw
        for col in range(fw):
            idx = atlas_row + col
            rgb_pos = rgb_off + idx * 2
            data[rgb_pos:rgb_pos + 2] = rgb_px
            data[alpha_off + idx] = mask[mask_row + col]

    atlas_path.write_bytes(data)
    print(
        f"apply_text_mask: frame={index} rect=({fx},{fy},{fw},{fh}) "
        f"rgb565=0x{rgb565:04x} pixels={fw * fh}")


def main() -> int:
    project_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--atlas", type=Path, default=project_root / "assets_src/fx.dat")
    parser.add_argument(
        "--mask", type=Path,
        default=project_root / "assets_src/text_line_mask.png")
    args = parser.parse_args()
    apply_mask(args.atlas, args.mask)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
