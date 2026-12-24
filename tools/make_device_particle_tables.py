#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build the device-only reduced exit particle tables.

The Host v11 simulation keeps the full 700-petal / 410-confetti exit tables.
The device normal path renders the show/charge/fire/burst/reveal/scatter phases
from prerender frames and bakes only the post-exit rest plates, so the exit
tables on device are used only by the degraded slow fallback path.

This script deterministically selects 143 exit petals and 110 exit confetti
from the generated v11 tables using quadrant-stratified, evenly spaced picks:

* quadrants are split at x0/y0 = 240 (left/right, top/bottom);
* each quadrant gets a proportional allocation (largest-remainder method);
* within each quadrant the picks are evenly spaced in table order, including
  the first and last entry;
* if a rare variant is missing (for example a `pv` value absent from the even
  spacing), it is backfilled by swapping in its nearest occurrence from the
  same quadrant, without touching entry 0 or dropping a variant's last copy;
* exit petal entry 0 is always kept so mouth_z0 = exit_petals[0].z0 remains
  valid.

Each selected entry is copied as raw source text verbatim (floats and field
formatting are not touched).  The script uses only the Python standard library.
Run it from anywhere; it writes relative to the project root.
"""

from __future__ import annotations

import hashlib
import re
from collections import Counter
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
GENERATED_DIR = PROJECT_ROOT / "components" / "app_game" / "generated"
PETALS_SRC = GENERATED_DIR / "flower_rose33_exit_petals.c"
CONFETTI_SRC = GENERATED_DIR / "flower_rose33_exit_confetti.c"
OUTPUT = GENERATED_DIR / "flower_rose33_device_tables.c"

PETAL_SOURCE_COUNT = 700
CONFETTI_SOURCE_COUNT = 410
DEVICE_EXIT_PETALS = 143
DEVICE_EXIT_CONFETTI = 110
QUADRANT_SPLIT = 240.0

PETAL_ARRAY = "app_game_rose33_exit_petals"
CONFETTI_ARRAY = "app_game_rose33_exit_confetti"
PETAL_DEV_ARRAY = "app_game_rose33_exit_petals_dev"
CONFETTI_DEV_ARRAY = "app_game_rose33_exit_confetti_dev"


def _parse_float(body: str, key: str) -> float:
    match = re.search(
        r"\." + key + r"=([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)f[,}]",
        body,
    )
    if match is None:
        raise ValueError(f"missing .{key} in entry: {body[:120]}")
    return float(match.group(1))


def _parse_int(body: str, key: str) -> int:
    match = re.search(r"\." + key + r"=(-?\d+)[,}]", body)
    if match is None:
        raise ValueError(f"missing .{key} in entry: {body[:120]}")
    return int(match.group(1))


def _parse_rgb(body: str, key: str) -> tuple[int, int, int]:
    match = re.search(r"\." + key + r"=\{(-?\d+),(-?\d+),(-?\d+)\}", body)
    if match is None:
        raise ValueError(f"missing .{key} in entry: {body[:120]}")
    return (int(match.group(1)), int(match.group(2)), int(match.group(3)))


def load_entries(
    path: Path, array_name: str, expected_count: int, kind: str
) -> list[dict]:
    """Parse one generated C table while preserving each raw entry line."""
    lines = path.read_text(encoding="utf-8").splitlines()
    header = re.compile(
        r"^\s*const\s+app_particle_t\s+" + re.escape(array_name) + r"\[(\d+)\]\s*=\s*\{\s*$"
    )
    started = False
    declared_count = None
    raw_entries: list[str] = []
    for line in lines:
        if not started:
            match = header.match(line)
            if match is not None:
                started = True
                declared_count = int(match.group(1))
            continue
        stripped = line.strip()
        if stripped == "};":
            break
        if not stripped:
            continue
        if not (stripped.startswith("{") and stripped.endswith("},")):
            raise ValueError(f"unexpected line in {path.name}: {line[:120]}")
        raw_entries.append(line)
    if not started:
        raise ValueError(f"array {array_name} not found in {path}")
    if declared_count != expected_count or len(raw_entries) != expected_count:
        raise ValueError(
            f"{path.name}: expected {expected_count} entries, "
            f"declared {declared_count}, parsed {len(raw_entries)}"
        )

    entries: list[dict] = []
    for index, raw in enumerate(raw_entries):
        body = raw.strip()
        entry = {
            "index": index,
            "raw": raw,
            "x0": _parse_float(body, "x0"),
            "y0": _parse_float(body, "y0"),
        }
        if kind == "petal":
            entry["pv"] = _parse_int(body, "pv")
            entry["tint"] = _parse_rgb(body, "tint")
        elif kind == "confetti":
            entry["ckind"] = _parse_int(body, "ckind")
            entry["col"] = _parse_rgb(body, "col")
            entry["tint"] = _parse_rgb(body, "tint")
        else:
            raise ValueError(f"unknown entry kind: {kind}")
        entries.append(entry)
    return entries


def quadrant_key(entry: dict) -> str:
    """Four-corner quadrant: L/R by x0, T/B by y0, split at 240."""
    if entry["x0"] == QUADRANT_SPLIT or entry["y0"] == QUADRANT_SPLIT:
        raise ValueError(f"entry {entry['index']} lies exactly on quadrant split")
    horizontal = "R" if entry["x0"] > QUADRANT_SPLIT else "L"
    vertical = "B" if entry["y0"] > QUADRANT_SPLIT else "T"
    return horizontal + vertical


def allocate_quota(group_sizes: dict[str, int], target: int) -> dict[str, int]:
    """Deterministic largest-remainder allocation proportional to group size."""
    total = sum(group_sizes.values())
    if target > total:
        raise ValueError(f"target {target} exceeds population {total}")
    result: dict[str, int] = {}
    remainders: list[tuple[int, str]] = []
    for key in sorted(group_sizes):
        size = group_sizes[key]
        base, remainder = divmod(target * size, total)
        result[key] = base
        remainders.append((remainder, key))
    leftover = target - sum(result.values())
    # Largest remainder first; ties resolved by ascending group key.
    remainders.sort(key=lambda item: (-item[0], item[1]))
    for _, key in remainders[:leftover]:
        result[key] += 1
    if sum(result.values()) != target:
        raise AssertionError("quota allocation mismatch")
    return result


def pick_even(entries: list[dict], count: int, must_keep: int | None = None) -> list[int]:
    """Pick evenly spaced original indices from one quadrant's table order."""
    if count <= 0:
        return []
    indices = [entry["index"] for entry in entries]
    n = len(indices)
    if count > n:
        raise ValueError(f"cannot pick {count} from {n} entries")
    if count == n:
        positions = list(range(n))
    elif count == 1:
        positions = [n // 2]
    else:
        denominator = count - 1
        positions = [
            (k * (n - 1) + denominator // 2) // denominator for k in range(count)
        ]
    if len(set(positions)) != count:
        raise AssertionError("even-spacing positions collided")

    if must_keep is not None:
        if must_keep not in indices:
            raise ValueError(f"required entry {must_keep} not in this quadrant")
        keep_position = indices.index(must_keep)
        if keep_position not in positions:
            # Replace the selected position nearest the required entry.
            nearest = min(positions, key=lambda pos: (abs(pos - keep_position), pos))
            positions[positions.index(nearest)] = keep_position
            if len(set(positions)) != count:
                raise AssertionError("required-entry replacement collided")
            positions.sort()
    return [indices[position] for position in positions]


def backfill_missing_variants(
    entries: list[dict],
    selected_indices: set[int],
    variant_key: str,
    must_keep: int | None,
) -> set[int]:
    """Swap nearest same-quadrant picks to cover variants missed by spacing."""
    all_variants = {entry[variant_key] for entry in entries}
    position_in_quadrant: dict[int, int] = {}
    for quad_key in sorted({quadrant_key(entry) for entry in entries}):
        group = [entry for entry in entries if quadrant_key(entry) == quad_key]
        for position, entry in enumerate(group):
            position_in_quadrant[entry["index"]] = position

    selected = set(selected_indices)
    while True:
        chosen_variants = {
            entry[variant_key]
            for entry in entries
            if entry["index"] in selected
        }
        missing = sorted(all_variants - chosen_variants)
        if not missing:
            break
        chosen_counts = Counter(
            entry[variant_key]
            for entry in entries
            if entry["index"] in selected
        )
        target_variant = missing[0]
        best: tuple[tuple, int, int] | None = None
        for candidate in entries:
            if candidate[variant_key] != target_variant:
                continue
            if candidate["index"] in selected:
                continue
            quad_key = quadrant_key(candidate)
            candidate_position = position_in_quadrant[candidate["index"]]
            for current in entries:
                if current["index"] not in selected:
                    continue
                if quadrant_key(current) != quad_key:
                    continue
                if must_keep is not None and current["index"] == must_keep:
                    continue
                if chosen_counts[current[variant_key]] <= 1:
                    continue
                distance = abs(position_in_quadrant[current["index"]] - candidate_position)
                key = (distance, candidate["index"], current["index"])
                if best is None or key < best[0]:
                    best = (key, current["index"], candidate["index"])
        if best is None:
            raise ValueError(f"cannot backfill missing {variant_key}={target_variant}")
        _, remove_index, add_index = best
        selected.remove(remove_index)
        selected.add(add_index)
    return selected


def select_entries(
    entries: list[dict],
    target: int,
    variant_key: str,
    must_keep: int | None = None,
) -> tuple[list[dict], dict[str, int]]:
    quadrants: dict[str, list[dict]] = {}
    for entry in entries:
        quadrants.setdefault(quadrant_key(entry), []).append(entry)

    quota = allocate_quota(
        {key: len(group) for key, group in quadrants.items()}, target
    )
    keep_quadrant = None
    if must_keep is not None:
        for quad_key, group in quadrants.items():
            if any(entry["index"] == must_keep for entry in group):
                keep_quadrant = quad_key
                break
        if keep_quadrant is None:
            raise ValueError(f"required entry {must_keep} not found")
    selected_indices: set[int] = set()
    for quad_key in sorted(quadrants):
        group = quadrants[quad_key]
        picked = pick_even(
            group,
            quota[quad_key],
            must_keep=must_keep if quad_key == keep_quadrant else None,
        )
        selected_indices.update(picked)
    selected_indices = backfill_missing_variants(
        entries, selected_indices, variant_key, must_keep
    )
    selected = [entries[index] for index in sorted(selected_indices)]
    if len(selected) != target or len(selected_indices) != target:
        raise AssertionError("selection count mismatch")
    if must_keep is not None and must_keep not in selected_indices:
        raise AssertionError(f"required entry {must_keep} was not selected")

    # Make sure the stratification actually gives broad variant coverage.
    variants = {entry[variant_key] for entry in entries}
    picked_variants = {entry[variant_key] for entry in selected}
    if picked_variants != variants:
        raise AssertionError(
            f"variant coverage incomplete: {len(picked_variants)}/{len(variants)}"
        )
    return selected, quota


def main() -> None:
    petals = load_entries(
        PETALS_SRC, PETAL_ARRAY, PETAL_SOURCE_COUNT, kind="petal"
    )
    confetti = load_entries(
        CONFETTI_SRC, CONFETTI_ARRAY, CONFETTI_SOURCE_COUNT, kind="confetti"
    )

    selected_petals, petal_quota = select_entries(
        petals, DEVICE_EXIT_PETALS, "pv", must_keep=0
    )
    selected_confetti, confetti_quota = select_entries(
        confetti, DEVICE_EXIT_CONFETTI, "col"
    )

    lines = [
        "// SPDX-License-Identifier: Apache-2.0",
        "/* Generated by tools/make_device_particle_tables.py from the full v11 tables.",
        " * Do not edit by hand; re-run the script instead. */",
        '#include "../private/particle_table.h"',
        "",
        f"const app_particle_t {PETAL_DEV_ARRAY}[{DEVICE_EXIT_PETALS}] = {{",
    ]
    lines.extend(entry["raw"] for entry in selected_petals)
    lines.extend(
        [
            "};",
            "",
            f"const app_particle_t {CONFETTI_DEV_ARRAY}[{DEVICE_EXIT_CONFETTI}] = {{",
        ]
    )
    lines.extend(entry["raw"] for entry in selected_confetti)
    lines.extend(["};", ""])
    output_text = "\n".join(lines)
    OUTPUT.write_text(output_text, encoding="utf-8")

    petal_pv = {entry["pv"] for entry in selected_petals}
    petal_tints = {entry["tint"] for entry in selected_petals}
    confetti_cols = {entry["col"] for entry in selected_confetti}
    confetti_kinds = {entry["ckind"] for entry in selected_confetti}
    print(f"wrote {OUTPUT.relative_to(PROJECT_ROOT)}")
    print(
        f"exit petals: {len(selected_petals)} "
        f"(quadrants {dict(sorted(petal_quota.items()))}, "
        f"pv {len(petal_pv)}/28, tints {len(petal_tints)} unique, entry0 kept)"
    )
    print(
        f"exit confetti: {len(selected_confetti)} "
        f"(quadrants {dict(sorted(confetti_quota.items()))}, "
        f"colors {len(confetti_cols)}/10, ckind {len(confetti_kinds)}/2)"
    )
    print(f"sha256 {hashlib.sha256(output_text.encode('utf-8')).hexdigest()}")


if __name__ == "__main__":
    main()
