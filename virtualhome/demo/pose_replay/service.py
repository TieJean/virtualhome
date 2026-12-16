"""STARBench ROS 1 / ROS 2 services for the v2.3.0 root-pose simulator.

Run with --port PORT. An optional --graph_path can initialize the first
apartment. A call to change_virtualhome_graph loads the recording's own rig.
The public service field pano_images contains exactly one BGR image.
"""

import argparse
from contextlib import nullcontext
import os
from pathlib import Path
import re
from threading import Lock

import cv2
import numpy as np

from mounted_camera import check_mount, navigate, ros_image
from record import UnityCommunication, load_scene
from visibility import class_ids, short_name


SERVICES = {
    "navigate": "GetImageAtPoseSrv",
    "observe": "GetImageSrv",
    "visible_objects": "GetVisibleObjectsSrv",
    "find_object": "FindObjectSrv",
    "pick_object": "PickObjectSrv",
    "open_object": "OpenVirtualHomeObjectSrv",
    "detect_virtual_home_object": "DetectVirtualHomeObjectSrv",
    "change_virtualhome_graph": "ChangeVirtualHomeGraphSrv",
}


def query_classes(text):
    compact = short_name(text)
    if compact == "cabinet":
        return {"kitchencabinet", "bathroomcabinet"}
    if compact == "food":
        return {"apple", "bananas", "mincedmeat", "cupcake", "cereal", "creamybuns"}
    if compact in class_ids():
        return {compact}
    synonyms = {
        "toy": ("toy", "actionfigure", "transformer", "robot", "plush", "animal", "teddy", "train"),
        "magazine": ("magazine", "issue", "mag"),
        "folder": ("folder", "binder", "document"),
        "book": ("book", "biography", "novel"),
        "bananas": ("banana",),
    }
    for cls, labels in synonyms.items():
        if any(label in compact for label in labels):
            return {cls}
    return {compact}


def component_boxes(mask, depth, limit):
    # Match the public STARBench camera detection thresholds.
    if cv2.countNonZero(mask) < 32:
        return
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if w < 12 or h < 12:
            continue
        component = np.zeros_like(mask)
        cv2.drawContours(component, [c], -1, 255, cv2.FILLED)
        values = depth[component != 0]
        values = values[values > 0]
        if values.size >= 20 and float(values.mean()) < limit:
            yield x, y, w, h


class Bridge:
    def __init__(self, comm, logger, audit=None, snapshot=False, long_range=False):
        self.comm = comm
        self.error = logger
        self.audit = audit
        self.snapshot = snapshot
        self.long_range = long_range
        self.lock = Lock()
        self.camera = None
        self.cache = {}
        self.tall = False

    def load(self, graph_path, scene_id=None):
        path = Path(graph_path).resolve(strict=True)
        if path.name != "graph.json" or path.parent.name != "0":
            raise ValueError("Use the recording's <bag>/0/graph.json")
        source = path.parents[1]
        scene = int(re.fullmatch(r"scene(\d+)_[0-9a-f]+", source.name).group(1))
        if scene_id not in (None, 0, scene):
            raise ValueError(f"Apartment {scene_id} does not match {source.name}")
        self.camera = None
        self.cache.clear()
        _, camera = load_scene(self.comm, source)
        self.tall = check_mount(self.comm, camera) == "Added_CharCam_tall_camera"
        self.camera = camera

    def image(self, mode):
        if self.snapshot and mode in self.cache:
            return self.cache[mode]
        ok, frames = self.comm.camera_image([self.camera], mode=mode, image_width=640, image_height=480)
        if not ok or len(frames) != 1 or frames[0] is None:
            raise RuntimeError(f"Failed to capture mounted {mode} frame")
        if self.snapshot:
            self.cache[mode] = frames[0]
        return frames[0]

    def nodes(self):
        ok, graph = self.comm.environment_graph()
        if not ok:
            raise RuntimeError("Unable to read Unity graph")
        return {n["id"]: n for n in graph["nodes"]}

    def detect(self, nodes, limit):
        image = self.image("normal").copy()
        if not nodes:
            return [], image
        inst, sem, depth = [self.image(k) for k in ("seg_inst", "seg_class", "depth")]
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        ok, colors = self.comm.instance_colors()
        if not ok:
            raise RuntimeError("Unable to read Unity instance colors")
        ids = []
        for node in nodes:
            key = str(node["id"])
            idx = class_ids().get(short_name(node["class_name"]))
            if key not in colors or idx is None:
                continue
            bgr = tuple(round(c * 255) for c in reversed(colors[key]))
            cls = (idx % 9 * 31, idx // 9 % 9 * 31, idx // 81 * 31)
            mask = cv2.bitwise_and(cv2.inRange(inst, bgr, bgr), cv2.inRange(sem, cls, cls))
            boxes = list(component_boxes(mask, depth, limit))
            if boxes:
                ids.append(node["id"])
            for x, y, w, h in boxes:
                cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(image, key, (x, max(14, y - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return ids, image

    def navigate(self, req, res):
        self.cache.clear()
        navigate(self.comm, self.camera, req, res, self.error, self.audit)
        if res.success and self.snapshot:
            msg = res.pano_images[0]
            self.cache["normal"] = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)

    def change_virtualhome_graph(self, req, res):
        self.load(req.graph_path, req.scene_id)
        res.success = True

    def observe(self, req, res):
        res.image = ros_image(self.image("normal"))
        res.pano_images = [res.image]

    def visible_objects(self, req, res):
        ok, visible = self.comm.get_visible_objects(self.camera)
        if not ok:
            raise RuntimeError("Unable to query visible objects")
        graph = self.nodes()
        nodes = [graph[int(key)] for key in visible if int(key) in graph]
        res.ids = [n["id"] for n in nodes]
        res.classnames = [n["class_name"] for n in nodes]
        res.prefabnames = [n["prefab_name"] for n in nodes]

    def candidates(self, text):
        classes = query_classes(text)
        return [n for n in self.nodes().values() if short_name(n["class_name"]) in classes]

    def detect_virtual_home_object(self, req, res):
        ids, image = self.detect(self.candidates(req.query_text), 5 if self.long_range else 2)
        res.ids = ids
        res.images = [ros_image(image)]
        res.success = bool(ids)

    def find_object(self, req, res):
        nodes = self.candidates(req.query_text)
        ids, _ = self.detect(nodes, 5 if self.long_range else 2)
        res.visible_instances = [n["prefab_name"] for n in nodes if n["id"] in ids]
        if len(ids) == 1:
            node = next(n for n in nodes if n["id"] == ids[0])
            res.id = ids[0]
            res.position.x, res.position.y, res.position.z = map(float, node["obj_transform"]["position"])
            res.success = True

    def act(self, action, req, res):
        node = self.nodes().get(int(req.instance_id))
        if node is None:
            return
        res.instance_uid = node["prefab_name"]
        # The original tall-camera pick is a visibility/depth check.
        tall_pick = action == "Grab" and self.tall
        if self.long_range or tall_pick:
            ids, _ = self.detect([node], 2)
            if not ids:
                return
        if tall_pick:
            res.success = True
            return
        script = [f"<char0> [{action}] <{node['class_name']}> ({node['id']})"]
        self.cache.clear()
        ok, message = self.comm.render_script(
            script,
            find_solution=False,
            processing_time_limit=60,
            skip_animation=True,
            recording=False,
            save_pose_data=False,
        )
        res.success = bool(ok)
        if hasattr(res, "message"):
            res.message = str(message)

    def pick_object(self, req, res):
        self.act("Grab", req, res)

    def open_object(self, req, res):
        self.act("Open", req, res)

    def call(self, service, req, res):
        with self.lock:
            try:
                if service != "change_virtualhome_graph" and self.camera is None:
                    raise RuntimeError("Load an apartment before calling " + service)
                getattr(self, service)(req, res)
            except Exception as exc:
                self.error(f"{service}: {exc}")
                if hasattr(res, "success"):
                    res.success = False
                if hasattr(res, "message"):
                    res.message = str(exc)
        return res


def callback(bridge, key, srv, version):
    if version == 1:

        def ros1(req):
            return bridge.call(key, req, srv._response_class())

        return ros1

    def ros2(req, res):
        return bridge.call(key, req, res)

    return ros2


def main(version=None):
    version = version or int(os.environ.get("ROS_VERSION", "2"))
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="8080")
    p.add_argument("--graph_path", type=Path)
    p.add_argument("--parallel", action="store_true")
    p.add_argument("--snapshot_obs", action="store_true")
    p.add_argument("--long_range_detect", action="store_true")
    p.add_argument("--audit", type=Path)
    if version == 1:
        import rospy

        args = p.parse_args(rospy.myargv()[1:])
        rospy.init_node("starbench_mounted_camera", anonymous=True)
        log_error, register, spin = rospy.logerr, rospy.Service, rospy.spin
    else:
        import rclpy
        from rclpy.utilities import remove_ros_args

        args = p.parse_args(remove_ros_args()[1:])
        rclpy.init()
        node = rclpy.create_node(f"starbench_mounted_camera_{args.port}")
        log_error = node.get_logger().error

        def register(name, srv, cb):
            return node.create_service(srv, name, cb)

        def spin():
            rclpy.spin(node)

    from amrl_msgs import srv

    comm = UnityCommunication(port=args.port, timeout_wait=180)
    prefix = "/moma_" + args.port if args.parallel else "/moma"
    try:
        with args.audit.open("x", buffering=1) if args.audit else nullcontext() as audit:
            bridge = Bridge(comm, log_error, audit, args.snapshot_obs, args.long_range_detect)
            if args.graph_path:
                bridge.load(args.graph_path)
            services = []
            for key, type_name in SERVICES.items():
                kind = getattr(srv, type_name)
                handler = callback(bridge, key, kind, version)
                services.append(register(prefix + "/" + key, kind, handler))
            print(f"Serving STARBench ROS {version} on {prefix}", flush=True)
            spin()
    except KeyboardInterrupt:
        pass
    finally:
        if version == 2:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
