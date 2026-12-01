#!/usr/bin/env python
"""Inspect a local LeRobot v3 dataset (metadata, action/state schema, episode lengths).

Example:
  uv run python scripts/inspect_dataset.py --root ../data/so101_fold_towel_10epi --episodes 10
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import pyarrow.parquet as pq


def main() -> int:
  parser = argparse.ArgumentParser(description="Inspect a local LeRobot dataset.")
  parser.add_argument("--root", type=Path, required=True, help="Local dataset directory.")
  parser.add_argument("--episodes", type=int, default=10, help="Number of episodes to summarize.")
  args = parser.parse_args()

  info_path = args.root / "meta/info.json"
  if not info_path.exists():
    print(f"ERROR: {info_path} not found")
    return 1

  info = json.loads(info_path.read_text())
  print(f"Dataset root     : {args.root}")
  print(f"Codebase version : {info.get('codebase_version')}")
  print(f"Robot type       : {info.get('robot_type')}")
  print(f"FPS              : {info.get('fps')}")
  print(f"Total episodes   : {info.get('total_episodes')} | Total frames: {info.get('total_frames')}")

  features = info.get("features", {})
  print("\nFeatures:")
  for k, v in features.items():
    shape = v.get("shape")
    names = v.get("names")
    dtype = v.get("dtype")
    extra = f" names={names}" if isinstance(names, list) and len(names) <= 14 else ""
    print(f"  - {k}: dtype={dtype} shape={shape}{extra}")

  ep_parquet = args.root / "meta/episodes/chunk-000/file-000.parquet"
  if ep_parquet.exists():
    tbl = pq.read_table(ep_parquet)
    n_show = min(args.episodes, tbl.num_rows)
    print(f"\nFirst {n_show} episodes:")
    ep_idx = tbl["episode_index"].to_pylist()[:n_show]
    lengths = tbl["length"].to_pylist()[:n_show] if "length" in tbl.column_names else [None] * n_show
    fps = float(info.get("fps") or 30.0)
    for idx, length in zip(ep_idx, lengths):
      dur = f"{length / fps:.1f}s" if length is not None else "?"
      print(f"  ep {idx:03d}: {length} frames ({dur})")

  return 0


if __name__ == "__main__":
  raise SystemExit(main())
