#!/usr/bin/env python3
"""Write a planner config (sst.yaml) for one scenario of the paper.

The upstream sst.yaml holds two scenario blocks between marker comments: the Forest
("columns 0") block is active and the Racing ("arena") block is commented out. This script
keeps every other parameter and switches the active block.
"""
import sys


def switch_blocks(lines, scenario):
    out = []
    block = None
    for line in lines:
        stripped = line.strip()
        if stripped == "# columns 0 specs begin":
            block = "forest0"
        elif stripped == "# arena spec begin":
            block = "racing"
        if stripped in ("# columns 0 specs end", "# arena spec end"):
            out.append(line)
            block = None
            continue
        is_marker = stripped.endswith("begin")
        if block is None or is_marker:
            out.append(line)
        elif block == scenario:
            out.append(line[2:] if line.startswith("# ") else line)
        else:
            out.append(line if line.startswith("#") else "# " + line)
    return out


def main():
    src, scenario, dst = sys.argv[1], sys.argv[2], sys.argv[3]
    if scenario not in ("forest0", "racing"):
        sys.exit("unknown scenario %s (forest0|racing)" % scenario)
    with open(src) as f:
        lines = f.read().splitlines()
    with open(dst, "w") as f:
        f.write("\n".join(switch_blocks(lines, scenario)) + "\n")


if __name__ == "__main__":
    main()
