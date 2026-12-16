"""Render an existing recording with its original route and character camera."""

import argparse
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "simulation"))
from unity_simulator.comm_unity import UnityCommunication
from extract_poses import CAMERAS

DEMO = Path(__file__).resolve().parents[1]


def camera_mode(source):
    actions = recorded_actions(source / "0" / f"ftaa_{source.name}.txt")
    return "tall_camera" if "OPEN" in actions else "FIRST_PERSON"


def load_scene(comm, source):
    scene = int(re.fullmatch(r"scene(\d+)_\w+", source.name).group(1))
    graph = json.loads((source / "0" / "graph.json").read_text())
    if not comm.reset(scene) or not comm.expand_scene(graph)[0]:
        raise RuntimeError("Could not restore the source graph")
    ok, cameras = comm.camera_count()
    mode = camera_mode(source)
    if mode != "FIRST_PERSON":
        cfg = CAMERAS[mode]
        if not comm.add_character_camera(
            position=cfg["local_position"],
            rotation=cfg["local_rotation_euler_deg"],
            field_view=cfg["field_view"],
            name=mode,
        )[0]:
            raise RuntimeError(f"Could not register {mode}")
    state = json.loads((DEMO / "example_scripts" / f"scene{scene}_robot_initial_state.json").read_text())
    if not ok or not comm.add_character("chars/Female2", position=state["initial_position"]):
        raise RuntimeError("Could not spawn Female2")
    ok, end = comm.camera_count()
    if not ok or end <= cameras:
        raise RuntimeError("No character cameras after spawn")
    ok, data = comm.camera_data(list(range(cameras, end)))
    if not ok:
        raise RuntimeError("Cannot enumerate camera mounts")
    print("Camera mounts:", [(c["index"], c["name"]) for c in data], flush=True)
    expected = "Character_Camera_Fwd" if mode == "FIRST_PERSON" else f"Added_CharCam_{mode}"
    for c in data:
        if c["name"] == expected:
            return scene, c["index"]
    raise RuntimeError(f"Missing {expected} mount")


def recorded_actions(path):
    rows = [line.split() for line in path.read_text().splitlines() if line.strip()]
    # Food placement ran before the camera was turned on. The published graph
    # already includes those placements. Keep the entire recorded route.
    setup = max((i + 1 for i, row in enumerate(rows) if row[1] == "PUTBACK"), default=0)
    if any(row[2:] != ["0", "0"] for row in rows[:setup]):
        raise ValueError(f"Unexpected recorded placement in {path}")
    # Unity can insert a WALK to reach an object before an interaction.
    return [
        row[1]
        for i, row in enumerate(rows[setup:], setup)
        if not (
            row[1] == "WALK"
            and i + 1 < len(rows)
            and rows[i + 1][0] == row[0]
            and rows[i + 1][1] in ("OPEN", "CLOSE")
        )
    ]


def load_script(source):
    scene = source.name.split("_")[0]
    expected = recorded_actions(source / "0" / f"ftaa_{source.name}.txt")
    mode = "interactive_" if "OPEN" in expected else ""
    path = DEMO / "example_scripts" / f"{scene}_robot_{mode}script.txt"
    script = [s.strip() for s in path.read_text().splitlines() if s.strip()]
    verbs = [re.search(r"\[(\w+)\]", line).group(1).upper() for line in script]
    if ["TURNTO" if v == "LOOKAT" else v for v in verbs] != expected:
        raise ValueError(f"{source.name} and {path.name} have different actions")
    return script


def recording_route(source):
    """Keep the source actions and use the existing walk for the distant bed gaze.

    The v2.3 solver rejects the gaze from coffee table 202 to bed 201. This
    geometry is identical across apartment 10. A failed recording request
    leaves Unity's frame callback installed, doubling subsequent frames, so
    apply the narrow correction before starting the recorder.
    """
    script = load_script(source)
    if source.name.startswith("scene10_") and script[35:39] == [
        "<char0> [LookAt] <coffeetable> (202)",
        "<char0> [LookAt] <bed> (201)",
        "<char0> [Walk] <bed> (201)",
        "<char0> [LookAt] <bed> (201)",
    ]:
        script[36], script[37] = script[37], script[36]
    return script


def finish_recording(comm, source, output, scene, script):
    frame_dir = output / source.name / "0"
    for name in ("graph.json", "object_placement.csv"):
        shutil.copyfile(source / "0" / name, frame_dir / name)
    for name, query in (("instance_colors", comm.instance_colors), ("agent_graph", comm.environment_graph)):
        ok, value = query()
        if not ok or not value:
            raise RuntimeError(f"Could not read {name}")
        (frame_dir / f"{name}.json").write_text(json.dumps(value) + "\n")
    actions = recorded_actions(frame_dir / f"ftaa_{source.name}.txt")
    if actions != [
        re.search(r"\[(\w+)\]", line).group(1).upper().replace("LOOKAT", "TURNTO") for line in script
    ]:
        raise ValueError(f"Recorded actions differ from the route: {actions}")
    frames = {p.name.split("_")[1] for p in frame_dir.glob("Action_*_0_normal.png")}
    for kind in ("depth.exr", "seg_inst.png", "seg_class.png"):
        if not frames or frames != {p.name.split("_")[1] for p in frame_dir.glob(f"Action_*_0_{kind}")}:
            raise ValueError(f"Missing frames for {kind}")
    # The v2.3 recorder can leave its internal default Scene_0 label after reset(4).
    info_path = frame_dir / "sceneInfo.json"
    info = json.loads(info_path.read_text())
    if info["sceneName"] != f"Scene_{scene}":
        info["recorderSceneName"] = info["sceneName"]
        info["sceneName"] = f"Scene_{scene}"
        info_path.write_text(json.dumps(info, indent=2) + "\n")
    subprocess.run(
        [
            sys.executable,
            str(Path(__file__).with_name("extract_poses.py")),
            "--folder",
            str(frame_dir),
            "--camera",
            camera_mode(source),
        ],
        check=True,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", type=Path, required=True, help="Host directory bound to /Output")
    parser.add_argument(
        "--batch-size", type=int, default=10, help="Actions per request, 0 for the complete route"
    )
    args = parser.parse_args()
    if (args.output / args.source.name).exists():
        parser.error("Choose an empty output destination")
    script = recording_route(args.source)
    if script != load_script(args.source):
        print("WALK_FIRST: moving the existing walk to bed 201 ahead of its distant gaze", flush=True)
    comm = UnityCommunication(port=args.port, timeout_wait=2700)
    scene, _ = load_scene(comm, args.source)
    print(f"Loaded {args.source.name} for {len(script)} actions", flush=True)
    time.sleep(5)
    batch = args.batch_size or len(script)

    def render(chunk):
        return comm.render_script(
            chunk,
            output_folder="/Output/",
            file_name_prefix=args.source.name,
            processing_time_limit=20,
            find_solution=False,
            recording=True,
            save_pose_data=True,
            frame_rate=5,
            camera_mode=[camera_mode(args.source)],
            image_width=640,
            image_height=480,
            image_synthesis=["normal", "seg_inst", "seg_class", "depth"],
        )

    for start in range(0, len(script), batch):
        chunk = script[start : start + batch]
        ok, message = render(chunk)
        if not ok:
            raise RuntimeError(message)
        print(f"Rendered through action {min(start + batch, len(script))}/{len(script)}", flush=True)
    finish_recording(comm, args.source, args.output, scene, script)
