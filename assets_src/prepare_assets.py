#!/usr/bin/env python3
"""Deterministic asset hook for the flower project.

The commit keeps the baked atlases in ``assets_src/`` (``petals.dat``,
``hero.dat``, ``fx.dat``). The Host runner executes this hook before compiling
the simulator module: it stages the raw atlases under ``assets/generated/`` and
derives ``petalmask.dat`` (white RGB + the exact petal alpha channel) from
``petals.dat`` for the coverage verification mode.

On device the CMake asset stage runs this script from
``build/.../native_example`` where no ``game.sim.json`` exists. There it packs
each atlas into a ``<name>.z`` FLZ1 container (20-byte little-endian header
``magic "FLZ1", version, flags, raw_size, zlib_size, crc32`` followed by the
zlib level-9 stream) so the firmware embeds ~2.88 MB instead of ~11.40 MB.
``flower_device_assets.c`` inflates the containers into PSRAM at boot and
registers the raw atlas names with the Engine asset table.
"""
from __future__ import annotations

import shutil
import struct
import sys
import zlib
from pathlib import Path

MAGIC = 0x3141534D  # "MSA1"
HEADER = struct.Struct("<IHHHHII")
FRAME = struct.Struct("<IHHHHhh")
WHITE_RGB565 = 0xFFFF
FLZ_MAGIC = 0x315A4C46  # "FLZ1"
FLZ_VERSION = 1
FLZ_HEADER = struct.Struct("<IHHIII")
ATLAS_NAMES = ("petals.dat", "hero.dat", "fx.dat")


def build_mask(petals: Path, mask: Path) -> None:
    data = petals.read_bytes()
    if len(data) < HEADER.size:
        raise SystemExit(f"truncated atlas: {petals}")
    magic, width, height, frame_count, _flags, rgb_bytes, alpha_bytes = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise SystemExit(f"bad atlas magic in {petals}: 0x{magic:08x}")
    pixels = width * height
    if rgb_bytes != pixels * 2 or alpha_bytes not in (0, pixels):
        raise SystemExit(f"unexpected atlas layout in {petals}")
    frames_end = HEADER.size + frame_count * FRAME.size
    alpha = data[frames_end + rgb_bytes:frames_end + rgb_bytes + alpha_bytes]
    if len(alpha) != alpha_bytes:
        raise SystemExit(f"truncated alpha section in {petals}")
    white = struct.pack(f"<{pixels}H", *([WHITE_RGB565] * pixels))
    header = HEADER.pack(magic, width, height, frame_count, 0, rgb_bytes, alpha_bytes)
    mask.write_bytes(header + data[HEADER.size:frames_end] + white + alpha)


def compress_atlas(raw: Path, packed: Path) -> None:
    data = raw.read_bytes()
    stream = zlib.compress(data, 9)
    header = FLZ_HEADER.pack(
        FLZ_MAGIC, FLZ_VERSION, 0, len(data), len(stream),
        zlib.crc32(data) & 0xFFFFFFFF)
    packed.write_bytes(header + stream)


def _asset_id(name: str) -> int:
    value = 2166136261
    for byte in name.encode("utf-8"):
        value = ((value ^ byte) * 16777619) & 0xFFFFFFFF
    return value


# Device-only petal subset. Rest baking (settled + early rest ticks) and the
# four sway petals use only these 80 front-facing frames (the sway petals at
# widths 30/28/36 select tier-3 frames pf06t3/pf24t3); the full 448-frame
# atlas stays in assets_src for Host verification and generic fallback, while
# the firmware embeds a remapped MSA1 with the unused frames pointing at one
# transparent 1x1 texel. This still saves ~1.25 MB flash and ~3.97 MB PSRAM.
DEVICE_PETAL_FRAMES = (
    "pf00t0", "pf00t1", "pf00t2", "pf01t0", "pf01t1", "pf01t2",
    "pf02t0", "pf02t1", "pf02t2", "pf03t0", "pf03t1", "pf03t2",
    "pf04t0", "pf04t1", "pf05t0", "pf05t1", "pf05t2", "pf06t0",
    "pf06t1", "pf06t2", "pf06t3", "pf07t1", "pf07t2", "pf08t0",
    "pf08t1", "pf08t2", "pf09t0", "pf09t1", "pf09t2", "pf10t0",
    "pf10t1", "pf10t2", "pf11t1", "pf12t0", "pf12t1", "pf13t0",
    "pf13t1", "pf13t2", "pf14t0", "pf14t1", "pf14t2", "pf15t0",
    "pf15t1", "pf16t0", "pf16t1", "pf16t2", "pf17t0", "pf17t1",
    "pf17t2", "pf18t0", "pf18t1", "pf18t2", "pf19t0", "pf19t1",
    "pf19t2", "pf20t0", "pf20t1", "pf20t2", "pf21t0", "pf21t1",
    "pf21t2", "pf22t0", "pf22t1", "pf22t2", "pf23t0", "pf23t1",
    "pf23t2", "pf24t0", "pf24t1", "pf24t2", "pf24t3", "pf25t0",
    "pf25t1", "pf25t2", "pf26t0", "pf26t1", "pf26t2", "pf27t0",
    "pf27t1", "pf27t2",
)


def build_device_petals(petals: Path, packed: Path) -> None:
    """Pack only the device-required petal frames into a compact MSA1."""
    import numpy as np

    data = petals.read_bytes()
    magic, width, height, frame_count, flags, rgb_bytes, alpha_bytes = \
        HEADER.unpack_from(data)
    if magic != MAGIC or flags != 0:
        raise SystemExit(f"unexpected atlas header in {petals}")
    pixels = width * height
    if rgb_bytes != pixels * 2 or alpha_bytes != pixels:
        raise SystemExit(f"unexpected atlas layout in {petals}")
    frames_end = HEADER.size + frame_count * FRAME.size
    frame_meta = []
    for i in range(frame_count):
        fid, x, y, fw, fh, px, py = FRAME.unpack_from(data, HEADER.size + i * FRAME.size)
        frame_meta.append((fid, x, y, fw, fh, px, py))
    rgb_off = frames_end
    alpha_off = frames_end + rgb_bytes
    rgb = np.frombuffer(data, dtype="<u2", count=pixels, offset=rgb_off).reshape(height, width)
    alpha = np.frombuffer(data, dtype=np.uint8, count=pixels, offset=alpha_off).reshape(height, width)
    used_ids = {_asset_id(name) for name in DEVICE_PETAL_FRAMES}
    used = [f for f in frame_meta if f[0] in used_ids]
    if len(used) != len(used_ids):
        missing = used_ids - {f[0] for f in used}
        raise SystemExit(f"petals atlas missing device frames: {sorted(missing)}")
    # Keep the 1x1 transparent placeholder at (0, 0) and pack used frames
    # starting at x=2, y=4 so no used origin collides with the placeholder.
    order = sorted(used, key=lambda f: (-f[4], -f[3], f[0]))
    pad = 2
    best = None
    for max_w in (64, 96, 128, 160, 192, 256, 320, 384):
        x = pad
        y = 4
        row_h = 0
        placed = []
        ok = True
        for f in order:
            fw, fh = f[3], f[4]
            if fw + 2 * pad > max_w:
                ok = False
                break
            if x + fw + pad > max_w:
                x = pad
                y += row_h + pad
                row_h = 0
            placed.append((f, x, y))
            x += fw + pad
            if fh > row_h:
                row_h = fh
        if not ok:
            continue
        aw = max_w
        ah = y + row_h + pad
        area = aw * ah
        if best is None or area < best[0]:
            best = (area, aw, ah, placed)
    if best is None:
        raise SystemExit("cannot pack device petal atlas")
    _area, aw, ah, placed = best
    new_rgb = np.zeros((ah, aw), dtype=np.uint16)
    new_alpha = np.zeros((ah, aw), dtype=np.uint8)
    placed_by_id = {}
    for f, nx, ny in placed:
        fid, x, y, fw, fh, px, py = f
        new_rgb[ny:ny + fh, nx:nx + fw] = rgb[y:y + fh, x:x + fw]
        new_alpha[ny:ny + fh, nx:nx + fw] = alpha[y:y + fh, x:x + fw]
        placed_by_id[fid] = (nx, ny, fw, fh)
    table = bytearray()
    for fid, x, y, fw, fh, px, py in frame_meta:
        if fid in placed_by_id:
            nx, ny, nw, nh = placed_by_id[fid]
            if (nw, nh) != (fw, fh):
                raise SystemExit(f"petal frame size mismatch for id 0x{fid:08x}")
            table += FRAME.pack(fid, nx, ny, nw, nh, px, py)
        else:
            table += FRAME.pack(fid, 0, 0, 1, 1, px, py)
    rgb_bytes_new = new_rgb.astype("<u2").tobytes()
    alpha_bytes_new = new_alpha.tobytes()
    header = HEADER.pack(MAGIC, aw, ah, frame_count, 0, len(rgb_bytes_new), len(alpha_bytes_new))
    raw = header + bytes(table) + rgb_bytes_new + alpha_bytes_new
    stream = zlib.compress(raw, 9)
    flz = FLZ_HEADER.pack(FLZ_MAGIC, FLZ_VERSION, 0, len(raw), len(stream),
                          zlib.crc32(raw) & 0xFFFFFFFF)
    packed.write_bytes(flz + stream)


def main() -> int:
    assets_src = Path(__file__).resolve().parent
    project_root = assets_src.parent
    if not (project_root / "game.sim.json").is_file():
        # Device CMake asset stage: pack atlases for the FLZ1 loader. The
        # petal atlas is pruned to the rest/sway frames the device needs.
        for name in ATLAS_NAMES:
            if name == "petals.dat":
                build_device_petals(assets_src / name, assets_src / (name + ".z"))
            else:
                compress_atlas(assets_src / name, assets_src / (name + ".z"))
        return 0
    generated = project_root / "assets" / "generated"
    generated.mkdir(parents=True, exist_ok=True)
    for name in ATLAS_NAMES:
        shutil.copyfile(assets_src / name, generated / name)
    build_mask(assets_src / "petals.dat", generated / "petalmask.dat")
    return 0


if __name__ == "__main__":
    sys.exit(main())
