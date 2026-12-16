"""Validate one live replay and export its native movies and action-aligned comparison."""

import argparse
import json
import math
import subprocess
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def image_frames(folder, pattern, field):
    return {int(p.stem.split("_")[field]): p for p in sorted(folder.glob(pattern))}


def action_spans(folder):
    (path,) = folder.glob("ftaa_*.txt")
    return [
        (verb, int(first), int(last))
        for _, verb, first, last in (line.split() for line in path.read_text().splitlines() if line.strip())
    ]


def native_movie(folder, glob, dest, fps):
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-nostdin",
            "-y",
            "-framerate",
            str(fps),
            "-pattern_type",
            "glob",
            "-i",
            str(folder / glob),
            "-c:v",
            "libx264",
            "-threads",
            "4",
            "-crf",
            "18",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(dest),
        ],
        check=True,
    )


def comparison_frame(images, labels):
    panels = []
    for image, label in zip(images, labels):
        image = cv2.resize(image, (480, 360), interpolation=cv2.INTER_AREA)
        panel = cv2.copyMakeBorder(image, 40, 0, 0, 0, cv2.BORDER_CONSTANT, value=(26, 26, 26))
        cv2.putText(panel, label, (12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (245, 245, 245), 1, cv2.LINE_AA)
        panels.append(panel)
    return np.hstack(panels)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("pilot", type=Path)
    args = parser.parse_args()
    out = args.pilot
    fresh = out / "new" / args.source.name / "0"
    original = args.source / "0"
    replay = out / "playback"
    poses = json.loads((fresh / "poses.json").read_text())["frames"]
    old_images = image_frames(original, "Action_*_0_normal.png", 1)
    new_images = image_frames(fresh, "Action_*_0_normal.png", 1)
    replay_images = image_frames(replay, "*.png", 0)
    ids = sorted(new_images)
    if not ids or set(ids) != set(map(int, poses)) or set(ids) != replay_images.keys():
        raise ValueError("Pose, recording and playback indices differ")
    for suffix in ["depth.exr", "seg_class.png", "seg_inst.png"]:
        if set(ids) != image_frames(fresh, "Action_*_0_" + suffix, 1).keys():
            raise ValueError(f"Missing capture for {suffix}")
    audit = [json.loads(line) for line in (replay / "transforms.jsonl").read_text().splitlines()]
    if len(audit) != len(ids):
        raise ValueError("Recorded and observed transform counts differ")
    old_actions, new_actions = action_spans(original), action_spans(fresh)
    if [a[0] for a in new_actions] != [a[0] for a in old_actions]:
        raise ValueError("Recording actions differ")
    fps = json.loads((fresh / "sceneInfo.json").read_text())["frameRate"]
    old_fps = json.loads((original / "sceneInfo.json").read_text())["frameRate"]
    native_movie(original, "Action_*_0_normal.png", out / "original.mp4", old_fps)
    native_movie(fresh, "Action_*_0_normal.png", out / "new.mp4", fps)
    native_movie(replay, "*.png", out / "playback.mp4", fps)
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        "1440x400",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / "comparison.mp4"),
    ]
    errors = []
    old_ids = sorted(old_images)
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as video:
        try:
            for frame, actual in zip(ids, audit):
                pose = poses[f"{frame:04d}"]
                if (
                    math.dist(actual["request_position"], pose["root_position"]) > 2e-5
                    or abs(actual["request_theta"] - pose["theta"]) > 2e-5
                ):
                    raise ValueError(f"Playback order differs at frame {frame}")
                view = actual["camera"]
                if view["name"] != "Character_Camera_Fwd":
                    raise ValueError(f"Unexpected camera {view['name']}")
                world_to_view = np.array(view["world_to_camera_matrix"]).reshape(4, 4).T
                c2w = np.linalg.inv(np.diag([1.0, 1.0, -1.0, 1.0]) @ world_to_view)
                body_delta = Rotation.from_quat(actual["root_rotation"]).inv() * Rotation.from_quat(
                    pose["root_rotation"]
                )
                camera_delta = Rotation.from_matrix(c2w[:3, :3]).inv() * Rotation.from_quat(
                    pose["camera_rotation"]
                )
                recorded = cv2.imread(str(new_images[frame]))
                played = cv2.imread(str(replay_images[frame]))
                errors.append(
                    [
                        math.dist(actual["root_position"], pose["root_position"]),
                        math.degrees(body_delta.magnitude()),
                        math.dist(c2w[:3, 3], pose["camera_position"]),
                        math.degrees(camera_delta.magnitude()),
                        float(cv2.absdiff(recorded, played).mean()),
                    ]
                )
                # The old script's action durations differ. Show the same fraction of the same action.
                idx = min(
                    range(len(new_actions)),
                    key=lambda i: max(new_actions[i][1] - frame, frame - new_actions[i][2], 0),
                )
                verb, start, end = new_actions[idx]
                _, a, b = old_actions[idx]
                fraction = np.clip((frame - start) / max(1, end - start), 0, 1)
                target = a + fraction * max(0, b - a)
                old_id = min(old_ids, key=lambda n: abs(n - target))
                panel = comparison_frame(
                    [cv2.imread(str(old_images[old_id])), recorded, played],
                    [
                        f"Original   {old_id:04d}",
                        f"New recording   {frame:04d}",
                        f"ROS playback   {frame:04d}",
                    ],
                )
                video.stdin.write(panel.tobytes())
                if frame == ids[len(ids) // 2]:
                    cv2.imwrite(str(out / "preview.jpg"), panel)
        finally:
            video.stdin.close()
        if video.wait() != 0:
            raise RuntimeError("Comparison video encoding failed")
    values = np.array(errors)
    metrics = {
        key: {"median": float(np.median(series)), "max": float(series.max())}
        for key, series in zip(
            [
                "root_position_m",
                "root_angle_deg",
                "camera_position_m",
                "camera_angle_deg",
                "mean_absolute_rgb_error_0_to_255",
            ],
            values.T,
        )
    }
    result = {
        "bag": args.source.name,
        "original_frames": len(old_images),
        "native_new_frames": len(ids),
        "ros_responses_with_one_image": len(audit),
        "fps": fps,
        "actions": len(new_actions),
        "missing_native_ids": sorted(set(range(ids[0], ids[-1] + 1)) - set(ids)),
        "metrics": metrics,
    }
    turn_file = out / "same-position-turn" / "transforms.jsonl"
    if turn_file.exists():
        first, second = [json.loads(line) for line in turn_file.read_text().splitlines()]
        turn = Rotation.from_quat(first["root_rotation"]).inv() * Rotation.from_quat(second["root_rotation"])
        turn_degrees = math.degrees(turn.magnitude())
        displacement = math.dist(first["root_position"], second["root_position"])
        if displacement > 0.001 or abs(turn_degrees - 90) > 0.05:
            raise ValueError("Stationary quarter-turn verification failed")
        result["same_position_turn"] = {"displacement_m": displacement, "actual_turn_deg": turn_degrees}
    print(json.dumps(result, indent=2))
    (out / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    if (values[:, :4].max(axis=0) > [0.001, 0.05, 0.001, 0.05]).any():
        raise ValueError("Playback exceeded 1 mm or 0.05 degrees; inspect verification.json")


if __name__ == "__main__":
    main()
