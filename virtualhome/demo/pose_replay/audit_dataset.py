"""Compare rendered placements and task visibility against the unchanged source.

Run visibility.py on the old recordings first. A task identity consists of its
folder and its UID. We report both strictly earlier visits and the final visit
because the public memory stream includes the latter. No frames are dropped.
"""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import re

from build_memory import verify
from dataset import all_tasks, recordings
from record import camera_mode, load_script, recorded_actions, recording_route
from visibility import atomic_json

FOOD = {"apple", "bananas", "creamybuns", "mincedmeat", "cupcake", "cereal"}


def read(path):
    return json.loads(path.read_text())


def graph(folder):
    return {n["id"]: n for n in read(folder / "agent_graph.json")["nodes"] if n["class_name"] != "character"}


def seen(path):
    rows = read(path)
    counts = Counter(ids[0] for frame in rows.values() for ids, n, _ in frame if len(ids) == 1)
    shared = Counter(i for frame in rows.values() for ids, _, _ in frame if len(ids) > 1 for i in ids)
    return counts, shared, len(rows), sum(not frame for frame in rows.values())


def repeated_pairs(values):
    """Detect duplicate frame callbacks during motion, excluding stationary holds."""
    longest = 0
    for start in (0, 1):
        run = 0
        for i in range(start, len(values) - 1, 2):
            if values[i] != values[i + 1]:
                run = 0
            elif not run or values[i] != values[i - 1]:
                run += 1
                longest = max(longest, run)
            else:
                run = 1
    return longest


def raw_poses(folder, poses):
    """Join on recorder frame number, including gaps at action boundaries."""
    raw = folder / f"pd_{folder.parent.name}.txt"
    ids = []
    with raw.open() as f:
        columns = next(f).split()
        root, direction = (1 + 3 * columns.index(k) for k in ("LastBone", "UpperChest"))
        for line in f:
            parts = line.split()
            if not parts:
                continue
            key = f"{int(parts[0]):04d}"
            ids.append(key)
            row = poses[key]
            if (
                list(map(float, parts[root : root + 3])) != row["root_position"]
                or list(map(float, parts[direction : direction + 3])) != row["root_forward"]
            ):
                raise ValueError(f"Raw skeleton and pose differ at {raw}, frame {key}")
    if ids != sorted(poses, key=int):
        raise ValueError(f"Raw pose IDs differ for {raw}")
    return int(ids[-1]) + 1 - len(ids)


def rotation_error(a, b):
    norm = math.sqrt(sum(x * x for x in a) * sum(y * y for y in b))
    similarity = abs(sum(x * y for x, y in zip(a, b))) / norm
    return math.degrees(2 * math.acos(min(1.0, similarity)))


def placement_ids(folder, nodes):
    with (folder / "object_placement.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            # IDs are from before scene expansion and often reassigned. Match
            # unique prefab names first. For repeated prefabs require both.
            candidates = [i for i, n in nodes.items() if n["prefab_name"] == row["obj_prefab_name"]]
            if len(candidates) > 1:
                candidates = [i for i in candidates if i == int(row["obj_node_id"])]
            if len(candidates) != 1:
                raise ValueError(f"{folder}: cannot identify {row}")
            yield candidates[0]


def bag_check(bag, baseline, build, ready):
    qc = build / "quality"
    src, new = (root / bag / "0" for root in (baseline, build / "recordings"))
    before = graph(src)
    orig, old_shared, old_n, old_empty = seen(qc / "original" / (bag + ".json"))
    report = {"old_frames": old_n, "old_empty_masks": old_empty}
    now, shared = Counter(), Counter()
    if ready:
        for name in ("graph.json", "object_placement.csv"):
            if (src / name).read_bytes() != (new / name).read_bytes():
                raise ValueError(f"{bag}: {name} changed")
        actions = recorded_actions(new / f"ftaa_{bag}.txt")
        planned = recording_route(src.parent)
        if actions != [
            re.search(r"\[(\w+)\]", line)[1].upper().replace("LOOKAT", "TURNTO") for line in planned
        ] or camera_mode(src.parent) != camera_mode(new.parent):
            raise ValueError(f"{bag}: wrong camera or route")
        after = graph(new)
        if before.keys() != after.keys() or any(
            (n["prefab_name"], n["class_name"]) != (after[i]["prefab_name"], after[i]["class_name"])
            for i, n in before.items()
        ):
            raise ValueError(f"{bag}: live instance identity changed")
        drifts = {
            i: math.dist(n["obj_transform"]["position"], after[i]["obj_transform"]["position"])
            for i, n in before.items()
        }
        turns = {
            i: rotation_error(n["obj_transform"]["rotation"], after[i]["obj_transform"]["rotation"])
            for i, n in before.items()
        }
        now, shared, new_n, empty = seen(qc / "rendered" / (bag + ".json"))
        result = verify(new)
        if result["frames"] != new_n or result["hashes"] != read(qc / "complete" / (bag + ".json"))["hashes"]:
            raise ValueError(f"{bag}: memory does not match the validated build")
        poses = read(new / "poses.json")["frames"]
        visits = [poses[k] for k in sorted(poses, key=int)]
        paired = repeated_pairs(visits)
        if paired >= 6:
            raise ValueError(f"{bag}: {paired} paired poses in motion")
        report.update(
            new_frames=new_n,
            empty_masks=empty,
            max_paired_motion=paired,
            gaps=raw_poses(new, poses),
            objects=len(before),
            walk_before_gaze=planned != load_script(src.parent),
            max_object_drift_m=max(drifts.values()),
            max_object_drift_deg=max(turns.values()),
            rotated_over_01deg=[i for i, angle in turns.items() if angle > 0.1],
            moved_over_1cm=[i for i, distance in drifts.items() if distance > 0.01],
        )
    report["placements"] = [
        dict(id=i, name=before[i]["prefab_name"], old=orig[i], old_shared=old_shared[i],
             new=now[i] if ready else None, new_shared=shared[i] if ready else None)
        for i in placement_ids(src, before)
    ]
    by_target = {}
    for i, n in before.items():
        for key in (n["prefab_name"], n["class_name"], "food" if n["class_name"] in FOOD else None):
            if key is None:
                continue
            a, b = by_target.get(key, (0, 0))
            by_target[key] = a + orig[i], b + now[i]
    return report, by_target


def audit(source, tasks, build):
    names = set(recordings(source))
    qc = build / "quality"
    ready = {p.stem for p in (qc / "complete").glob("scene*.json")} & names
    reports, index = {}, {}
    exceptions = []
    for bag in sorted(names):
        summary, counts = bag_check(bag, source, build, bag in ready)
        reports[bag], index[bag] = summary, counts
        if bag in ready:
            for p in summary["placements"]:
                if p["old"] and not p["new"]:
                    exceptions.append([bag, p])
    checks = {}
    lost_visits = []
    totals = {}
    for path, row, task in all_tasks(tasks, names):
        visits = task["bagnames"]
        query = task["tasks"][0]
        key = query.get("instance_name") or query["instance_class"]
        values = [index[bag].get(key, (0, 0)) for bag in visits]
        family = row["task_family"] if row else "unindexed"
        record = {"target": key, "visits": visits}
        for i, mode in enumerate(("old", "new")):
            if i == 1 and not set(visits).issubset(ready):
                continue
            col = [a[i] for a in values]
            result = {
                "prior_visits_with_target": sum(v > 0 for v in col[:-1]),
                "execution_matches": col[-1],
                "matches_by_visit": col,
            }
            summary = totals.setdefault(mode, {}).setdefault(family, Counter())
            summary["tasks"] += 1
            summary["prior"] += int(any(col[:-1]))
            summary["execution"] += int(col[-1] > 0)
            summary["any_visit"] += int(any(col))
            t = task["tasks"][0].get("target_bagname_memory")
            if t is not None:
                result["temporal_matches"] = col[t]
                summary["temporal_tasks"] += 1
                summary["temporal_seen"] += int(col[t] > 0)
            record[mode] = result
        checks[str(path.relative_to(tasks))] = record
        for bag in sorted(set(visits) & ready):
            old, new = index[bag].get(key, (0, 0))
            if old and not new:
                lost_visits.append([str(path.relative_to(tasks)), key, bag])
    return dict(
        expected=len(names),
        checked=len(ready),
        totals=totals,
        recordings=reports,
        tasks=checks,
        lost_placements=exceptions,
        lost_visits=lost_visits,
    )


def review_needed(report):
    return bool(
        report["expected"] != report["checked"]
        or report["lost_placements"]
        or report["lost_visits"]
        or any(b["moved_over_1cm"] or b["rotated_over_01deg"] for b in report["recordings"].values())
    )


def check_playback(build, names):
    """Match the live ROS 1 samples and complete ROS 2 playback to this build."""
    summary = {}
    for key in ("ros1", "playback"):
        metrics = Counter()
        images = Counter()
        for name in names:
            data = read(build / "recordings" / name / "0" / "poses.json")
            poses = data["frames"]
            result = read(build / "quality" / key / (name + ".json"))
            rows = result["frames"]
            keys = [r["frame"] for r in rows]
            expected = sorted(poses, key=int)
            if (
                data["camera"]["name"] != result["camera"]
                or (key == "playback" and keys != expected)
                or (
                    key == "ros1"
                    and (
                        len(keys) != 7
                        or keys != sorted(set(keys))
                        or not set(keys).issubset(poses)
                        or keys[0] != expected[0]
                        or keys[-1] != expected[-1]
                    )
                )
            ):
                raise ValueError(f"{name}: unexpected {key} replay coverage")
            for metric, limit in (
                ("root_m", 0.0005),
                ("root_deg", 0.01),
                ("camera_m", 0.0005),
                ("camera_deg", 0.01),
                ("rgb_mae", 255.0),
            ):
                series = [row[metric] for row in rows]
                if any(not 0 <= v <= limit for v in series):
                    raise ValueError(f"{name}: out-of-range {key} {metric}")
                metrics[metric] = max(metrics[metric], max(series))
            if abs(result["turn_degrees"] - 90) > 0.01 or result["turn_displacement_m"] > 0.0005:
                raise ValueError(f"{name}: stationary turn mismatch")
            metrics["turn_error_deg"] = max(metrics["turn_error_deg"], abs(result["turn_degrees"] - 90))
            metrics["turn_m"] = max(metrics["turn_m"], result["turn_displacement_m"])
            images[result["camera"]] += len(rows)
        summary[key] = dict(poses=sum(images.values()), cameras=images, maximum=metrics)
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("data", type=Path)
    p.add_argument("tasks", type=Path)
    p.add_argument("build", type=Path)
    p.add_argument("--partial", action="store_true")
    p.add_argument("--live", action="store_true", help="Check previously generated ROS playback reports")
    args = p.parse_args()
    report = audit(args.data, args.tasks, args.build)
    ready = [b for b in report["recordings"].values() if "new_frames" in b]
    drifts = [
        name
        for name, b in report["recordings"].items()
        if b.get("moved_over_1cm") or b.get("rotated_over_01deg")
    ]
    if args.live:
        report["playback"] = check_playback(args.build, report["recordings"].keys())
    report["frames"] = sum(b["new_frames"] for b in ready)
    report["old_frames"] = sum(b["old_frames"] for b in report["recordings"].values())
    report["unchanged_placements"] = sum(len(b["placements"]) for b in ready)
    for key in ("old", "new"):
        no_id = [o for b in ready for o in b["placements"] if not o[key]]
        report[key + "_unseen"] = sum(not o[key + "_shared"] for o in no_id)
        report[key + "_ambiguous"] = sum(bool(o[key + "_shared"]) for o in no_id)
    output = args.build / "quality" / ("audit-partial.json" if args.partial else "audit.json")
    atomic_json(output, report)
    print(json.dumps({k: v for k, v in report.items() if k not in ("recordings", "tasks")}))
    print("Drifts over 1 cm or 0.1 degrees", drifts)
    if not args.partial and review_needed(report):
        raise SystemExit("Review the local report before packaging")


if __name__ == "__main__":
    main()
