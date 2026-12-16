"""Measure visible instances from the two Unity masks and check image/pose alignment.

The published CSV is a placement log written before Unity reassigned several
object IDs. Decode the actual rendering with its own live graph and palette.
When a color pair is shared, keep all candidates without guessing an identity.
"""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import json
import math
from pathlib import Path
import tempfile
import time

import cv2
import numpy as np

cv2.setNumThreads(1)
CLASSES = Path(__file__).resolve().parents[2] / "resources" / "PrefabClass.json"
MIN_PIXELS = 10  # same cutoff as the original annotation script


def atomic_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        json.dump(data, f, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        f.write("\n")
    Path(f.name).replace(path)


def short_name(name):
    return name.replace(" ", "").replace("_", "").lower()


@lru_cache(maxsize=1)
def class_ids():
    classes = json.loads(CLASSES.read_text())["prefabClasses"]
    return {short_name(c["className"]): i for i, c in enumerate(classes)}


def palette(folder):
    graph = json.loads((folder / "agent_graph.json").read_text())
    colors = json.loads((folder / "instance_colors.json").read_text())
    # Instance colors use multiples of 1/11, semantic colors use multiples of 31.
    groups = defaultdict(list)
    for n in graph["nodes"]:
        name = short_name(n["class_name"])
        rgb = colors.get(str(n["id"]))
        if name not in class_ids() or not rgb:
            continue
        r, g, b = (round(x * 11) for x in rgb)
        key = ((r * 12 + g) * 12 + b) * 729 + class_ids()[name]
        # Black is a valid instance color. Only reject the all-zero pair,
        # which cannot be distinguished from an unlabelled background.
        if key:
            groups[key].append(n["id"])
    lookup = np.zeros(12**3 * 729, dtype=np.uint16)
    objects = [[]]
    for key, ids in groups.items():
        lookup[key] = len(objects)
        objects.append(sorted(ids))
    return lookup, objects


# Exact palette code for a BGR pixel, plus an invalid bin for blended colors.
def bins(base, ratio):
    value = np.arange(256)
    channel = np.rint(value / ratio).astype(np.int32)
    invalid = (np.abs(value - ratio * channel) > 2) | (channel >= base)
    channel[invalid] = -100000
    return np.stack((channel, channel * base, channel * base * base))


INST = bins(12, 255 / 11)
SEM = bins(9, 31)


def code(image, table):
    return table[0, image[:, :, 0]] + table[1, image[:, :, 1]] + table[2, image[:, :, 2]]


def read_png(path):
    data = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if data is None or data.shape != (480, 640, 3):
        raise ValueError(f"Unreadable or wrong-sized PNG: {path}")
    return data


def read_depth(path):
    import OpenEXR

    with OpenEXR.File(str(path)) as f:
        depth = f.channels()["RGBA"].pixels
        if depth.shape != (480, 640, 4) or not np.isfinite(depth).all():
            raise ValueError(f"Invalid depth data: {path}")
        if not (depth[:, :, 0] > 0).any():
            raise ValueError(f"Empty depth data: {path}")


def decode(folder, key, lookup, objects, verify):
    prefix = folder / f"Action_{key}_0_"
    if verify:
        read_png(f"{prefix}normal.png")
        read_depth(f"{prefix}depth.exr")
    inst = code(read_png(f"{prefix}seg_inst.png"), INST)
    sem = code(read_png(f"{prefix}seg_class.png"), SEM)
    valid = (inst >= 0) & (sem >= 0)
    inst[~valid] = 0
    sem[~valid] = 0
    labels = lookup[inst * 729 + sem]
    hist = np.bincount(labels.ravel())
    rows = []
    for i in np.flatnonzero(hist >= MIN_PIXELS):
        if not i:
            continue
        box = cv2.boundingRect(cv2.inRange(labels, int(i), int(i)))
        rows.append([objects[i], int(hist[i]), list(box)])
    return sorted(rows, key=lambda r: (-r[1], r[0]))


def validate_poses(folder):
    name = folder.parent.name
    poses = json.loads((folder / "poses.json").read_text())
    camera = poses["camera"]
    info = json.loads((folder / "sceneInfo.json").read_text())
    if info["frameRate"] != 5 or info["sceneName"].lower() != name.split("_")[0].replace("scene", "scene_"):
        raise ValueError(f"{name}: unexpected scene or framerate")
    interactive = "OPEN" in (folder / f"ftaa_{name}.txt").read_text()
    if camera["name"] != ("tall_camera" if interactive else "FIRST_PERSON"):
        raise ValueError(f"{name}: wrong camera")
    height, offset = (2.3, 0) if interactive else (1.8, 0.15)
    frames = poses["frames"]
    if not frames or "0000" not in frames:
        raise ValueError(f"{name}: empty or reused recording")
    for suffix in ("normal.png", "depth.exr", "seg_inst.png", "seg_class.png"):
        if {p.name.split("_")[1] for p in folder.glob("Action_*_0_" + suffix)} != frames.keys():
            raise ValueError(f"{name}: frame IDs differ for {suffix}")
    for key, p in frames.items():
        x, y, z = p["root_position"]
        theta = p["theta"]
        fwd = [math.cos(theta), 0.0, math.sin(theta)]
        target = [x + offset * fwd[0], y + height, z + offset * fwd[2]]
        q = p["root_rotation"]
        forward_from_q = [2 * q[1] * q[3], 0, 1 - 2 * q[1] ** 2]
        if (
            not np.isfinite([x, y, z, theta, *q, *p["camera_position"], *p["camera_rotation"]]).all()
            or p["nav_position"] != [x, z, y]
            or p["nav_pos"] != [x, z]
            or math.dist(forward_from_q, fwd) > 1e-5
            or math.dist(p["root_forward"], fwd) > 1e-5
            or math.dist(p["camera_position"], target) > 1e-5
            or abs(math.hypot(*q) - 1) > 1e-5
            or abs(math.hypot(*p["camera_rotation"]) - 1) > 1e-5
        ):
            raise ValueError(f"{name} frame {key}: inconsistent pose")
    return sorted(frames)


def scan(folder, output, verify):
    lookup, objects = palette(folder)
    keys = (
        validate_poses(folder)
        if verify
        else sorted(p.name.split("_")[1] for p in folder.glob("Action_*_0_normal.png"))
    )
    if not keys:
        raise ValueError(f"Missing recording: {folder}")
    start = time.monotonic()
    frames = {k: decode(folder, k, lookup, objects, verify) for k in keys}
    unique = {ids[0] for rows in frames.values() for ids, _, _ in rows if len(ids) == 1}
    if not unique:
        raise ValueError(f"No visible objects in {folder}")
    if verify:
        # A pruned graph must be regenerated for the new recording. Keep only
        # IDs that could be resolved unambiguously using this capture's masks.
        graph = json.loads((folder / "agent_graph.json").read_text())
        pruned = {
            "nodes": [n for n in graph["nodes"] if n["id"] in unique and n["class_name"] != "character"]
        }
        ids = {n["id"] for n in pruned["nodes"]}
        pruned["edges"] = [e for e in graph["edges"] if e["from_id"] in ids and e["to_id"] in ids]
        atomic_json(folder / "pruned_graph.json", pruned)
    atomic_json(output, frames)
    print(
        f"{folder.parent.name} {len(keys)} frames {len(unique)} distinct instances "
        f"{sum(not rows for rows in frames.values())} empty masks {time.monotonic() - start:.1f}s",
        flush=True,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("data", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--verify-new", action="store_true")
    p.add_argument("--workers", default=2, type=int)
    p.add_argument("bags", nargs="*")
    args = p.parse_args()
    bags = args.bags or sorted(b.name for b in args.data.glob("scene*_*"))

    def process(bag):
        dest = args.output / (bag + ".json")
        if not dest.exists():
            scan(args.data / bag / "0", dest, args.verify_new)

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(process, bags))


if __name__ == "__main__":
    main()
