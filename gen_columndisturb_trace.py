#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

import generate_configs as g

PAGE_STRIDE_BYTES = 4096


def generate_trace(out_dir: Path) -> Path:
    aggressor_count = g.CD_ATTACK_SPAN * g.SUBARRAY_SIZE - 1
    out_dir.mkdir(parents=True, exist_ok=True)
    output = out_dir / g.CD_ATTACK_TRACE
    with output.open("w", encoding="utf-8") as trace:
        for slot in range(aggressor_count):
            trace.write(f"0 {slot * PAGE_STRIDE_BYTES}\n")
    return output


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", type=Path, default=g.TRACE_DIR)
    args = ap.parse_args()
    output = generate_trace(args.out_dir)
    print(f"Wrote {output} ({g.CD_ATTACK_SPAN * g.SUBARRAY_SIZE - 1} aggressor rows)")


if __name__ == "__main__":
    main()
