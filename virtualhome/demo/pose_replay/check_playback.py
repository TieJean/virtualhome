"""Check the public ROS clients against a running bridge started with --audit.

Use a fresh audit file shared with just this client. The checks compare the
commanded pose with the live root transform and Unity's camera view matrix.
Only the simulator is changed. No recording files are modified.
"""

import argparse
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np

from starbench.eval_utils import set_virtulhome_scene
from starbench.recordings import Recording
from starbench.tracing import clear_task_trace

ROS1 = os.environ.get("ROS_VERSION") == "1"
if ROS1:
    import rospy
    from starbench import action_utils as api
else:
    import rclpy
    from starbench import action_ros2_utils as api


def quaternion_matrix(quat):
    x, y, z, w = np.array(quat) / np.linalg.norm(quat)
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
            [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
            [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y],
        ]
    )


def angle_error(rotation, expected):
    delta = rotation.T @ quaternion_matrix(expected)
    return math.degrees(math.atan2(np.linalg.norm(delta - delta.T) / math.sqrt(2), np.trace(delta) - 1))


def compare(obs, live):
    camera = live["camera"]
    expected = {"FIRST_PERSON": "Character_Camera_Fwd", "tall_camera": "Added_CharCam_tall_camera"}
    if camera["name"] != expected[obs["camera"]]:
        raise ValueError(f"Wrong mounted camera: {camera['name']}")
    world_to_view = np.array(camera["world_to_camera_matrix"]).reshape(4, 4).T
    world = np.linalg.inv(np.diag([1.0, 1.0, -1.0, 1.0]) @ world_to_view)
    errors = {
        "root_m": math.dist(obs["root_position"], live["root_position"]),
        "root_deg": angle_error(quaternion_matrix(live["root_rotation"]), obs["root_rotation"]),
        "camera_m": math.dist(obs["camera_position"], world[:3, 3]),
        "camera_deg": angle_error(world[:3, :3], obs["camera_rotation"]),
    }
    if (
        not all(math.isfinite(v) for v in errors.values())
        or max(errors["root_m"], errors["camera_m"]) > 0.0005
        or max(errors["root_deg"], errors["camera_deg"]) > 0.01
    ):
        raise ValueError(f"Playback drift for {obs['recording']} frame {obs['frame_id']}: {errors}")
    return errors


def rgb(response):
    if response is None or not getattr(response, "success", True) or len(response.pano_images) != 1:
        raise ValueError("Expected one successful mounted-camera result")
    msg = response.pano_images[0]
    if (msg.encoding, msg.width, msg.height, msg.step) != ("bgr8", 640, 480, 1920):
        raise ValueError("Unexpected RGB layout")
    return np.frombuffer(msg.data, dtype=np.uint8).reshape(480, 640, 3)


def check_bag(bag, number, audit, extra):
    rec = Recording(bag)
    scene = int(bag.name.split("_")[0][5:])
    graph = bag / "0" / "graph.json"
    if not set_virtulhome_scene(str(graph.resolve()), scene):
        raise RuntimeError("Failed to initialize " + bag.name)
    rows = []
    indexes = np.linspace(0, len(rec) - 1, number or len(rec), dtype=int)
    for i in np.unique(indexes):
        obs = rec.frame(rec.keys[i])
        image = rgb(api.navigate(obs["position"], obs["theta"]))
        live = json.loads(audit.readline())
        errors = compare(obs, live)
        original = cv2.imread(obs["image_path"])
        errors["rgb_mae"] = float(cv2.absdiff(original, image).mean())
        rows.append({"frame": obs["frame_id"], **errors})
        clear_task_trace("NO_TASK")
    result = {"camera": rec.camera, "frames": rows}
    if extra:
        rgb(api.observe())
        detection = api.detect_virtual_home_object("cabinet")
        if detection is None or len(detection.images) != 1:
            raise RuntimeError("Expected one detection image")
        # Deliberately change only heading to check the old position-only bug.
        rgb(api.navigate(obs["position"], obs["theta"] + math.pi / 2))
        turned = json.loads(audit.readline())
        change = angle_error(quaternion_matrix(turned["root_rotation"]), live["root_rotation"])
        shift = math.dist(turned["root_position"], live["root_position"])
        if abs(change - 90.0) > 0.01 or shift > 0.0005:
            raise ValueError(f"Unexpected in-place turn: {change} deg, {shift} m")
        result.update(turn_degrees=change, turn_displacement_m=shift)
        clear_task_trace("NO_TASK")
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("data", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("audit", type=Path)
    p.add_argument("bags", nargs="*")
    p.add_argument("--frames", type=int, default=7, help="Poses per bag or 0 for every pose")
    p.add_argument("--extra", action="store_true", help="Check observe, detect and a fixed-location turn")
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if ROS1:
        rospy.init_node("starbench_replay_check", anonymous=True)
    try:
        with args.audit.open("r") as audit:
            for name in args.bags or sorted(b.name for b in args.data.glob("scene*_*")):
                dest = args.output / f"{name}.json"
                if dest.exists():
                    continue
                res = check_bag(args.data / name, args.frames, audit, args.extra)
                dest.write_text(json.dumps(res, allow_nan=False, indent=1) + "\n")
                print(f"PASS {name} {res['camera']} {len(res['frames'])} poses", flush=True)
    finally:
        if not ROS1 and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
