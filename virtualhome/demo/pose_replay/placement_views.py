"""Compare the recorded views available for each placement.

Run after audit_dataset.py with SOURCE_DATA and BUILD. Reads the original and
rendered instance masks and depth streams. The CSV stays under BUILD/quality.
A segmentation match indicates presence in the image. A detector match also
requires sufficient size and a depth within the bridge's normal or extended
range. Live navigation can require opening the cabinet in the current scene.
"""

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path

import cv2
import numpy as np

from audit_dataset import graph, read
from service import component_boxes
from visibility import class_ids, read_png, short_name


def candidates(frames):
    hits = defaultdict(list)
    for frame, rows in frames.items():
        for ids, pixels, bounds in rows:
            if len(ids) == 1:
                hits[ids[0]].append((pixels, frame, bounds))
    return hits


def ranges(mask, depth):
    """Use the same connected components and distance cutoffs as the bridge."""
    near = bool(list(component_boxes(mask, depth, 2)))
    far = near or bool(list(component_boxes(mask, depth, 5)))
    return near, far


def views(folder, hits, color, category):
    import OpenEXR

    idx = class_ids()[short_name(category)]
    label = (idx % 9 * 31, idx // 9 % 9 * 31, idx // 81 * 31)
    bgr = tuple(round(v * 255) for v in reversed(color))
    near, far = "", ""
    for pixels, frame, (_, _, width, height) in sorted(hits, reverse=True):
        if pixels < 32 or min(width, height) < 12:
            continue
        prefix = folder / f"Action_{frame}_0_"
        inst = read_png(f"{prefix}seg_inst.png")
        sem = read_png(f"{prefix}seg_class.png")
        mask = cv2.bitwise_and(cv2.inRange(inst, bgr, bgr), cv2.inRange(sem, label, label))
        with OpenEXR.File(f"{prefix}depth.exr") as file:
            depth = file.channels()["RGBA"].pixels[:, :, 0].astype(np.float32)
        close, extended = ranges(mask, depth)
        if extended and not far:
            far = frame
        if close:
            near = frame
            break
    area, best, _ = max(hits, default=(0, "", ()))
    return dict(observations=len(hits), best_frame=best, best_pixels=area, frame_2m=near, frame_5m=far)


def compare_bag(source, build, bag, result):
    folders = dict(old=source / bag / "0", new=build / "recordings" / bag / "0")
    qc = build / "quality"
    hits = {
        key: candidates(read(qc / name / (bag + ".json")))
        for key, name in (("old", "original"), ("new", "rendered"))
    }
    colors = {key: read(path / "instance_colors.json") for key, path in folders.items()}
    nodes = graph(folders["new"])
    poses = read(folders["new"] / "poses.json")
    camera = poses["camera"]["name"]
    with (folders["new"] / "object_placement.csv").open(newline="") as rows:
        entries = list(csv.DictReader(rows))
    if len(entries) != len(result["placements"]):
        raise ValueError(f"Unexpected number of placements for {bag}")
    output = []
    for entry, placement in zip(entries, result["placements"]):
        idx = placement["id"]
        node = nodes[idx]
        if node["prefab_name"] != entry["obj_prefab_name"] or node["prefab_name"] != placement["name"]:
            raise ValueError(f"Placement and live instance disagree in {bag}")
        row = dict(
            recording=bag,
            camera=camera,
            object=placement["name"],
            category=node["class_name"],
            live_instance_id=idx,
            room=entry["room_cls"],
            support=entry["surface_cls"],
            surface_id=entry["surface_id"],
        )
        for key, folder in folders.items():
            observations = hits[key][idx]
            if len(observations) != placement[key]:
                raise ValueError(f"Stale visibility audit for {bag} instance {idx}")
            fields = views(folder, observations, colors[key][str(idx)], node["class_name"])
            row.update({f"{key}_{name}": value for name, value in fields.items()})
            row[key + "_ambiguous_frames"] = placement[key + "_shared"]
        # Prefer a view that works with the standard detector. Each returned
        # frame is a real capture, and the fallback still identifies the object.
        frame = row["new_frame_2m"] or row["new_frame_5m"] or row["new_best_frame"]
        row.update(frame_id=frame, x="", y="", z="", theta_rad="", navigate_call="", open_call="")
        if frame:
            pose = poses["frames"][frame]
            x, y, z = pose["root_position"]
            row.update(
                x=x,
                y=y,
                z=z,
                theta_rad=pose["theta"],
                navigate_call=f"navigate({pose['nav_position']}, {pose['theta']})",
            )
            if camera == "tall_camera" and entry["surface_cls"].endswith("cabinet"):
                row["open_call"] = f"open_by_instance_id({int(entry['surface_id'])})"
        output.append(row)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("build", type=Path)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument(
        "--require-coverage",
        action="store_true",
        help="Fail if any formerly visible or detectable placement lost that property",
    )
    args = parser.parse_args()
    quality = args.build / "quality"
    report = read(quality / "audit.json")
    if report["expected"] != report["checked"]:
        raise ValueError("Run the complete dataset audit first")

    def one(bag):
        return compare_bag(args.source, args.build, bag, report["recordings"][bag])

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows = [row for group in pool.map(one, sorted(report["recordings"])) for row in group]
    if len(rows) != report["unchanged_placements"]:
        raise ValueError("Missing placement rows")
    dest = quality / "navigation-views.csv"
    with dest.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(dest, len(rows), "placements")
    lost = False
    for key in ("best_frame", "frame_2m", "frame_5m"):
        counts = Counter((bool(r["old_" + key]), bool(r["new_" + key])) for r in rows)
        losses, gains = counts[True, False], counts[False, True]
        lost |= losses > 0
        print(key, counts[True, True], "retained,", gains, "gained,", losses, "lost")
    if lost and args.require_coverage:
        raise SystemExit("Review lost placement views in navigation-views.csv")


if __name__ == "__main__":
    main()
