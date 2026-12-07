#!/usr/bin/env python3
"""
Microcode execution coverage analyzer for z486 (`manifest.json` + `.ucov` dumps).
"""

from __future__ import annotations
import argparse
import json
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("cov_files", type=Path, nargs="+",
                    help="JSON coverage dumps written by z486_sim (+ucov_out=...)")
    ap.add_argument("--strict-labels", action="store_true",
                    help="Fail if any MSROM label has 0 hits")
    args = ap.parse_args()

    manifest = json.loads(args.manifest.read_text())
    used = manifest["used_msrom_words"]
    labels: dict[str, int] = manifest["labels"]

    msrom_hits = [0] * 2048
    op_hits = [0] * 1024
    grp_hits = [0] * 512

    for cf in args.cov_files:
        data = json.loads(cf.read_text())
        m_arr = data.get("msrom_hits")
        if m_arr is None:
            m_arr = data.get("uop_cov", [])
        for i, v in enumerate(m_arr):
            if i < len(msrom_hits):
                msrom_hits[i] += v
        for i, v in enumerate(data.get("op_hits", [])):
            if i < len(op_hits):
                op_hits[i] += v
        for i, v in enumerate(data.get("grp_hits", [])):
            if i < len(grp_hits):
                grp_hits[i] += v

    hit_words = sum(1 for u in range(1, used) if msrom_hits[u] > 0)
    total_words = max(used - 1, 1)
    hit_labels = [lbl for lbl, addr in sorted(labels.items(), key=lambda x: x[1]) if msrom_hits[addr] > 0]
    miss_labels = [lbl for lbl, addr in sorted(labels.items(), key=lambda x: x[1]) if msrom_hits[addr] == 0]

    print(f"MSROM word coverage : {hit_words}/{used - 1} ({100.0 * hit_words / total_words:.1f}%)")
    print(f"MSROM label coverage: {len(hit_labels)}/{len(labels)} "
          f"({100.0 * len(hit_labels) / max(len(labels), 1):.1f}%)")
    if miss_labels:
        print("Uncovered MSROM labels:")
        for lbl in miss_labels:
            print(f"  [{labels[lbl]:03x}] {lbl}")
    if args.strict_labels and miss_labels:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
