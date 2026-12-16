"""Per-frame camera poses for one recorded bag: pd_*.txt -> poses.json.

Requires a pd_*.txt written by the v2.3.0 root-pose recorder: its
`LastBone` column holds the character root position and its `UpperChest`
column the root forward vector, both in Unity world coordinates. Only native recorded frames are emitted.

    python extract_poses.py --folder <unity_output>/<bag>/0

poses.json, keyed by frame (same 4-digit index as Action_XXXX_0_*.png):
  camera_position  camera world position [x, y, z]
  camera_rotation  camera world rotation quaternion [x, y, z, w]
  nav_position     [x, z, y] of the root, including its recorded height
  nav_pos          legacy horizontal coordinates [x, z]
  theta            atan2(forward_z, forward_x) in radians
  root_position, root_forward  raw values from pd_*.txt
Coordinates are Unity world (left-handed, y up), the same convention as
obj_transform in graph.json.
Pass nav_position and theta directly to the STARBench navigate() client.
"""

import argparse
import glob
import json
import math
import os

import numpy as np

# Character camera mounts relative to the root (CameraExpander.ResetCharacterCameras).
CAMERAS = {
    "FIRST_PERSON": {
        "local_position": [0.0, 1.8, 0.15],
        "local_rotation_euler_deg": [30.0, 0.0, 0.0],
        "field_view": 60,
    },
    "tall_camera": {
        "local_position": [0.0, 2.3, 0.0],
        "local_rotation_euler_deg": [30.0, 0.0, 0.0],
        "field_view": 60,
    },
}


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--folder", required=True, help="Bag frame folder (<unity_output>/<bag>/0)")
    parser.add_argument(
        "--camera",
        default="FIRST_PERSON",
        choices=sorted(CAMERAS),
        help="Character camera the bag was recorded with",
    )
    args = parser.parse_args()

    pd_files = glob.glob(os.path.join(args.folder, "pd_*.txt"))
    if len(pd_files) != 1:
        raise SystemExit(f"Expected one pd_*.txt in {args.folder}, found {len(pd_files)}")
    with open(pd_files[0]) as source:
        lines = source.read().splitlines()
    names = lines[0].split()
    i_pos, i_fwd = names.index("LastBone"), names.index("UpperChest")

    cam = CAMERAS[args.camera]
    local_pos = np.array(cam["local_position"])
    pitch = math.radians(cam["local_rotation_euler_deg"][0])
    q_local = [math.sin(pitch / 2), 0.0, 0.0, math.cos(pitch / 2)]

    frames = {}
    for line in lines[1:]:
        if not line.strip():
            continue
        values = line.split()
        frame = int(values[0])
        bones = np.array(values[1:], dtype=float).reshape(-1, 3)
        root, fwd = bones[i_pos], bones[i_fwd]
        if not np.any(fwd):
            raise SystemExit(
                f"{pd_files[0]} frame {frame}: no root pose "
                f"(UpperChest is zero; was this bag recorded with the patched simulator?)"
            )
        if not (
            np.isfinite(root).all()
            and np.isfinite(fwd).all()
            and abs(np.linalg.norm(fwd) - 1) <= 1e-4
            and abs(fwd[1]) <= 1e-4
        ):
            raise ValueError(f"Frame {frame} does not contain an upright unit root heading")
        if f"{frame:04d}" in frames:
            raise ValueError(f"Duplicate pose for frame {frame}")
        psi = math.atan2(fwd[0], fwd[2])  # Unity yaw about +y, 0 = +z
        q_root = [0.0, math.sin(psi / 2), 0.0, math.cos(psi / 2)]
        offset = np.array(
            [
                math.cos(psi) * local_pos[0] + math.sin(psi) * local_pos[2],
                local_pos[1],
                -math.sin(psi) * local_pos[0] + math.cos(psi) * local_pos[2],
            ]
        )
        frames[f"{frame:04d}"] = {
            "camera_position": (root + offset).tolist(),
            "camera_rotation": quat_mul(q_root, q_local),
            "nav_pos": [float(root[0]), float(root[2])],
            "nav_position": [float(root[0]), float(root[2]), float(root[1])],
            "theta": math.atan2(fwd[2], fwd[0]),
            "root_position": root.tolist(),
            "root_rotation": q_root,
            "root_forward": fwd.tolist(),
        }

    rgb_frames = {
        os.path.basename(name).split("_")[1]
        for name in glob.glob(os.path.join(args.folder, "Action_*_0_normal.png"))
    }
    if not frames or frames.keys() != rgb_frames:
        raise ValueError("Recorded pose and mounted-camera frame IDs differ")
    out = {"camera": {"name": args.camera, **cam}, "frames": frames}
    out_path = os.path.join(args.folder, "poses.json")
    with open(out_path, "w") as f:
        json.dump(out, f, indent=1)
    print(f"Wrote {len(frames)} frame poses to {out_path}")


if __name__ == "__main__":
    main()
