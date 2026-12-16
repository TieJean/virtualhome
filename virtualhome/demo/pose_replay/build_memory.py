"""Check newly rendered frames, caption each in both modes, then embed all captions."""

import argparse
import hashlib
import json
from pathlib import Path
import time
import traceback

import numpy as np

from models import (
    CAPTION_API,
    EMBED_API,
    DIM,
    MODES,
    QWEN,
    QWEN_REV,
    NEMOTRON,
    NEMOTRON_REV,
    caption,
    caption_path,
    embed,
    embedding_path,
    usable_caption,
)
from visibility import atomic_json, scan, validate_poses


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(folder):
    keys = validate_poses(folder)
    poses = json.loads((folder / "poses.json").read_text())["frames"]
    summary = {"frames": len(keys), "hashes": {}}
    for mode in MODES:
        cp = caption_path(folder, mode)
        ep = embedding_path(folder, mode)
        rows = json.loads(cp.read_text())
        if [r["start_frame"] for r in rows] != keys:
            raise ValueError(f"Incorrect caption IDs: {cp}")
        for k, r in zip(keys, rows):
            p = poses[k]
            if (
                r["end_frame"] != k
                or r["time"] != int(k) / 5
                or not usable_caption(r["base_caption"])
                or r["base_position"] != p["root_position"]
                or r["theta"] != p["theta"]
                or r["base_rotation"] != p["root_rotation"]
            ):
                raise ValueError(f"{cp} frame {k}: caption or pose mismatch")
        with np.load(ep, allow_pickle=False) as f:
            if not np.array_equal(f["frame_ids"], [int(k) for k in keys]):
                raise ValueError(f"Incorrect embedding IDs: {ep}")
            v = f["embeddings"]
            if (
                v.shape != (len(keys), DIM)
                or v.dtype != np.float32
                or not np.isfinite(v).all()
                or np.abs(np.linalg.norm(v, axis=1) - 1).max() > 1e-5
            ):
                raise ValueError(f"Invalid embeddings: {ep}")
        for item in (cp, ep, folder / "poses.json"):
            summary["hashes"][item.name] = checksum(item)
    return summary


def process(args, bag):
    folder = args.build / "recordings" / bag / "0"
    qc = args.build / "quality"
    features = qc / "rendered" / (bag + ".json")
    complete = qc / "complete" / (bag + ".json")
    if (
        not features.exists()
        or features.stat().st_mtime < (folder / "poses.json").stat().st_mtime
        or not (folder / "pruned_graph.json").exists()
    ):
        scan(folder, features, verify=True)
    caption(folder, json.loads(features.read_text()), args.workers, args.caption_api)
    embed(folder, args.embed_api)
    report = verify(folder)
    report["models"] = {QWEN: QWEN_REV, NEMOTRON: NEMOTRON_REV}
    report["code"] = {
        p.name: checksum(p)
        for p in (Path(__file__).parent / "models.py", Path(__file__).parent / "visibility.py")
    }
    atomic_json(complete, report)
    print("VERIFIED", bag, report["frames"], flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--workers", type=int, default=80)
    p.add_argument("--caption-api", default=CAPTION_API)
    p.add_argument("--embed-api", default=EMBED_API)
    p.add_argument("--follow", type=Path, help="Original data directory to determine expected recordings")
    p.add_argument("--idle-timeout", type=int, default=2400)
    p.add_argument(
        "--refresh",
        action="append",
        default=[],
        metavar="BAG",
        help="Recheck a completed recording and regenerate any rejected captions or stale vectors",
    )
    args = p.parse_args()
    expected = {b.name for b in (args.follow or args.build / "recordings").glob("scene*_*")}
    if not expected:
        p.error("No recordings")
    if not set(args.refresh).issubset(expected):
        p.error("Unknown recording requested for refresh")
    for bag in args.refresh:
        process(args, bag)
    failed = []
    last = time.monotonic()
    while True:
        qc = args.build / "quality"
        ready = {f.parents[1].name: f for f in (args.build / "recordings").glob("scene*_*/0/poses.json")}
        done = {
            f.stem
            for f in (qc / "complete").glob("scene*_*.json")
            if f.stem in ready and f.stat().st_mtime > ready[f.stem].stat().st_mtime
        }
        pending = expected - done - set(failed)
        if not pending or (args.build / "pause-memory").exists():
            break
        todo = sorted(pending & ready.keys(), key=lambda b: ready[b].stat().st_mtime)
        if not todo:
            if not args.follow or time.monotonic() - last > args.idle_timeout:
                break
            time.sleep(10)
            continue
        bag = todo[0]
        try:
            print(time.strftime("%F %T"), "PROCESS", bag, len(done), "of", len(expected), flush=True)
            process(args, bag)
        except Exception:
            traceback.print_exc()
            failed.append(bag)
            if len(failed) >= 3:
                break
        last = time.monotonic()
    print("FINISHED", len(done), "of", len(expected), "failed", failed, flush=True)
    if failed or done != expected:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
