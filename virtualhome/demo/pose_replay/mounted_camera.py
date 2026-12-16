"""Shared STARBench navigation with the recording's fixed character camera."""

import json
import math


def check_mount(comm, camera):
    ok, mounts = comm.camera_data([camera])
    if (
        not ok
        or len(mounts) != 1
        or mounts[0]["name"] not in ("Character_Camera_Fwd", "Added_CharCam_tall_camera")
    ):
        raise RuntimeError("Could not locate the mounted character camera")
    return mounts[0]["name"]


def ros_image(image):
    from sensor_msgs.msg import Image

    height, width, channels = image.shape
    if channels != 3:
        raise ValueError("Expected a BGR frame")
    return Image(height=height, width=width, step=width * 3, encoding="bgr8", data=image.tobytes())


def navigate(comm, camera, req, res, log_error, audit=None):
    try:
        position = [req.x, req.z, req.y]  # STARBench horizontal X/Y, vertical Z
        yaw = 90.0 - math.degrees(req.theta)
        actual = comm.move_character_pose(0, position, yaw)
        ok, images = comm.camera_image([camera], mode="normal", image_width=640, image_height=480)
        if not ok or len(images) != 1 or images[0] is None:
            raise RuntimeError("Could not capture the mounted camera")
        if audit:
            ok, data = comm.camera_data([camera])
            if not ok:
                raise RuntimeError("Could not read the mounted camera transform")
            audit.write(
                json.dumps(
                    {"request_position": position, "request_theta": req.theta, **actual, "camera": data[0]}
                )
                + "\n"
            )
        res.pano_images = [ros_image(images[0])]
        res.success = True
    except Exception as exc:
        log_error(str(exc))
        res.success = False
    return res
