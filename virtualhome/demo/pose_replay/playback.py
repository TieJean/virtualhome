"""Play frame-keyed avatar poses through the public client for the sourced STARBench ROS version."""

import argparse
import json
import os
from pathlib import Path

import cv2
import numpy as np
from starbench.tracing import clear_task_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", type=Path)
    parser.add_argument("output", type=Path)
    ros1 = os.environ.get("ROS_VERSION") == "1"
    if ros1:
        import rospy
        from starbench.action_utils import navigate

        args = parser.parse_args(rospy.myargv()[1:])
        rospy.init_node("starbench_pose_playback", anonymous=True)
    else:
        import rclpy
        from starbench.action_ros2_utils import navigate

        args = parser.parse_args()
    frames = json.loads(args.poses.read_text())["frames"]
    args.output.mkdir(exist_ok=True, parents=True)
    if any(args.output.glob("*.png")):
        parser.error("Choose an empty playback directory")
    try:
        for key in sorted(frames, key=int):
            pose = frames[key]
            x, height, z = pose["root_position"]
            response = navigate([x, z, height], pose["theta"])
            if not response or not response.success or len(response.pano_images) != 1:
                raise RuntimeError(f"Navigation failed on frame {key}")
            msg = response.pano_images[0]
            if msg.encoding != "bgr8" or msg.step < msg.width * 3:
                raise ValueError(f"Unexpected image layout: {msg.encoding}, step {msg.step}")
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            image = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            if not cv2.imwrite(str(args.output / f"{key}.png"), image):
                raise OSError(f"Could not save frame {key}")
            # This standalone client has no scoring task. Release the trace's
            # full-resolution response before reading the next pose.
            clear_task_trace("NO_TASK")
    finally:
        if not ros1 and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
