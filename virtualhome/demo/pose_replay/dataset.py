"""STARBench recording paths and original task index. Standard library only."""

import csv
import json
from pathlib import Path
import re

BAG = re.compile(r"scene(4|10|15)_[a-f0-9]{16}")
TASK = re.compile(r"[a-f0-9]{8}")
FAMILIES = {"visible", "interactive", "common_sense"}
TYPES = {"class_based", "attribute_based", "spatial", "spatial_frequentist", "spatial_temporal"}
TASK_DIRS = TYPES | {k + "_interactive" for k in TYPES} | {"common_sense"}
STREAMS = ("normal.png", "depth.exr", "seg_inst.png", "seg_class.png")
CAPTIONS = ("caption_qwen4_gt.json", "caption_qwen4_nframe1.json")
EMBEDDINGS = ("embedding_nemotron_gt.npz", "embedding_nemotron_nframe1.npz")


def fixed_files(bag):
    return (
        "graph.json",
        "agent_graph.json",
        "pruned_graph.json",
        "object_placement.csv",
        "instance_colors.json",
        "poses.json",
        "sceneInfo.json",
        f"ftaa_{bag}.txt",
        f"pd_{bag}.txt",
    )


def recordings(root):
    names = sorted(d.name for d in Path(root).glob("scene*_*") if d.is_dir())
    if not names or not all(BAG.fullmatch(n) for n in names):
        raise ValueError(f"Missing or invalid STARBench recording names in {root}")
    return names


def read_task(path, allowed_bags):
    if not TASK.fullmatch(path.stem) or path.parent.name not in TASK_DIRS or path.is_symlink():
        raise ValueError(f"Invalid STARBench task path {path}")
    task = json.loads(path.read_text())
    (query,) = task["tasks"]
    names = task["bagnames"]
    folder = path.parent.name
    family = (
        "common_sense"
        if folder == "common_sense"
        else "interactive"
        if folder.endswith("_interactive")
        else "visible"
    )
    if (
        len(names) < 2
        or any(not BAG.fullmatch(n) for n in names)
        or len({n.split("_")[0] for n in names}) != 1
        or (allowed_bags is not None and not set(names).issubset(allowed_bags))
        or names != [n for n, stamp in task["bag_time_mapping"]]
        or names[-1] != task["execution_bagname"]
        or query["bagname_current"] != names[-1]
        or task["task_type"] != family
        or query["task_family"] != task["task_family"]
        or task["task_family"] != folder.replace("_interactive", "")
        or not query["instance_class"]
        or not query["task"]
        or (family != "common_sense" and not query["instance_name"])
    ):
        raise ValueError(f"Invalid STARBench task {path}")
    if "target_bagname_memory" in query:
        idx = query["target_bagname_memory"]
        # Some published cues refer to the last (execution) visit.
        if idx not in range(len(names)) or task["bag_time_mapping"][idx][1] != query["temporal_cue_in_mem"]:
            raise ValueError(f"Invalid temporal reference for {path}")
    return task


def indexed_tasks(root, allowed_bags=None):
    """The CSV is authoritative. Preserve duplicate visits, order and timestamps."""
    root = Path(root)
    seen = set()
    with (root / "tasks_summary.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            uid, family, kind = (row[k] for k in ("task_uid", "task_family", "task_type"))
            # Interactive and visible variants deliberately share 90 UIDs.
            key = (family, kind, uid)
            if (
                not TASK.fullmatch(uid)
                or key in seen
                or family not in FAMILIES
                or (kind != "NA" if family == "common_sense" else kind not in TYPES)
            ):
                raise ValueError(f"Invalid task index row {row}")
            seen.add(key)
            dirname = (
                "common_sense"
                if family == "common_sense"
                else kind + ("_interactive" if family == "interactive" else "")
            )
            path = root / dirname / (uid + ".json")
            task = read_task(path, allowed_bags)
            (query,) = task["tasks"]
            if (
                task["bagnames"][0].split("_")[0] != row["apartment_uid"]
                or query.get("instance_name", "") != row["obj_uid"]
                or query["instance_class"] != row["obj_cls"]
                or query["task"] != row["task"]
            ):
                raise ValueError(f"Task and index disagree for {uid}")
            yield path, row, task
    if not seen:
        raise ValueError("Empty task index")


def all_tasks(root, allowed_bags):
    """Retain the additional source JSONs without adding them to evaluation."""
    active = set()
    for path, row, task in indexed_tasks(root, allowed_bags):
        active.add(path)
        yield path, row, task
    for path in sorted(set(Path(root).glob("*/*.json")) - active):
        yield path, None, read_task(path, allowed_bags)
