"""Serve STARBench mounted-camera poses on /moma/navigate with the sourced ROS version."""

import argparse
import os
from contextlib import nullcontext
from pathlib import Path
from threading import Lock

from amrl_msgs.srv import GetImageAtPoseSrv

from mounted_camera import check_mount, navigate
from record import UnityCommunication, load_scene


def main():
    ros1 = os.environ.get("ROS_VERSION") == "1"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--port", required=True)
    parser.add_argument("--audit", type=Path, help="Write commanded and observed transforms as JSON lines")
    if ros1:
        import rospy
        from amrl_msgs.srv import GetImageAtPoseSrvResponse

        args = parser.parse_args(rospy.myargv()[1:])
    else:
        import rclpy

        args = parser.parse_args()

    comm = UnityCommunication(port=args.port, timeout_wait=180)
    _, camera = load_scene(comm, args.source)
    mount = check_mount(comm, camera)
    name = "starbench_mounted_camera_navigation"
    with args.audit.open("x", buffering=1) if args.audit else nullcontext() as audit:
        if ros1:
            rospy.init_node(name)
            lock = Lock()  # rospy serves different client connections on separate threads

            def callback(req):
                with lock:
                    return navigate(comm, camera, req, GetImageAtPoseSrvResponse(), rospy.logerr, audit)

            rospy.Service("/moma/navigate", GetImageAtPoseSrv, callback)
            rospy.loginfo(f"Serving {mount} camera {camera}")
            rospy.spin()
        else:
            rclpy.init()
            node = rclpy.create_node(name)

            def callback(req, res):
                return navigate(comm, camera, req, res, node.get_logger().error, audit)

            node.create_service(GetImageAtPoseSrv, "/moma/navigate", callback)
            try:
                node.get_logger().info(f"Serving {mount} camera {camera}")
                rclpy.spin(node)
            finally:
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == "__main__":
    main()
