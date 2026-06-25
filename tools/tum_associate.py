#!/usr/bin/env python3
import argparse
from pathlib import Path


def read_entries(path):
    entries = []
    for raw_line in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) >= 2:
            entries.append((float(parts[0]), parts[1]))
    return entries


def associate(first, second, max_difference):
    candidates = []
    for first_index, (first_stamp, _) in enumerate(first):
        for second_index, (second_stamp, _) in enumerate(second):
            difference = abs(first_stamp - second_stamp)
            if difference < max_difference:
                candidates.append(
                    (difference, first_index, second_index)
                )

    candidates.sort()
    used_first = set()
    used_second = set()
    matches = []
    for _, first_index, second_index in candidates:
        if first_index in used_first or second_index in used_second:
            continue
        used_first.add(first_index)
        used_second.add(second_index)
        matches.append((first_index, second_index))
    matches.sort()
    return matches


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rgb")
    parser.add_argument("depth")
    parser.add_argument("output")
    parser.add_argument("--max-difference", type=float, default=0.02)
    args = parser.parse_args()

    rgb = read_entries(args.rgb)
    depth = read_entries(args.depth)
    matches = associate(rgb, depth, args.max_difference)
    if not matches:
        raise SystemExit("No RGB/depth timestamp matches found")

    output = Path(args.output)
    output.write_text(
        "\n".join(
            f"{rgb[i][0]:.9f} {rgb[i][1]} "
            f"{depth[j][0]:.9f} {depth[j][1]}"
            for i, j in matches
        )
        + "\n",
        encoding="utf-8",
    )
    print(
        f"rgb={len(rgb)} depth={len(depth)} "
        f"matches={len(matches)} output={output}"
    )


if __name__ == "__main__":
    main()
