"""Local pipeline checks. These tests do not need Unity, ROS, GPUs or the dataset."""

import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "virtualhome" / "demo" / "pose_replay"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "virtualhome" / "helper_scripts"))
import audit_dataset
import extract_poses
import models
import placement_views
import record
import starbench_hf as hub
import visibility

BAG = "scene4_1234567890abcdef"


def test_unity_pose_includes_yaw_and_requires_simulator_readback():
    calls = []
    actual = {"root_position": [1, 2, 3], "root_rotation": [0, 2**-0.5, 0, 2**-0.5]}

    class Simulator:
        def post_command(self, request):
            calls.append(request)
            return {"success": True, "message": json.dumps(actual) if len(calls) == 1 else ""}

    move = record.UnityCommunication.move_character_pose
    sim = Simulator()
    assert move(sim, 0, [1, 2, 3], 90) == actual
    assert calls[0]["action"] == "move_character"
    config, yaw = calls[0]["stringParams"]
    assert json.loads(config) == {"char_index": 0, "character_position": {"x": 1, "y": 2, "z": 3}}
    assert float(yaw) == 90
    # A stock simulator can accept the move but ignore its orientation.
    with pytest.raises(RuntimeError, match="must support root pose playback"):
        move(sim, 0, [1, 2, 3], 180)
    with pytest.raises(ValueError, match="finite"):
        move(sim, 0, [1, 2, 3], float("nan"))
    assert len(calls) == 2


def fixture_poses(tmp_path, monkeypatch, camera="FIRST_PERSON"):
    folder = tmp_path / BAG / "0"
    folder.mkdir(parents=True)
    (folder / f"pd_{BAG}.txt").write_text("LastBone UpperChest\n0 1 2 3 0 0 1\n2 1 2 3 1 0 0\n")
    (folder / "sceneInfo.json").write_text('{"sceneName":"Scene_4","frameRate":5}')
    (folder / f"ftaa_{BAG}.txt").write_text("0 OPEN 0 1" if camera == "tall_camera" else "0 TURNTO 0 1")
    for frame in ["0000", "0002"]:
        for stream in hub.STREAMS:
            (folder / f"Action_{frame}_0_{stream}").touch()
    monkeypatch.setattr(sys, "argv", ["extract_poses", "--folder", str(folder), "--camera", camera])
    extract_poses.main()
    return folder


@pytest.mark.parametrize("camera,height,offset", [("FIRST_PERSON", 1.8, 0.15), ("tall_camera", 2.3, 0.0)])
def test_pose_coordinate_order_and_mounted_turn(tmp_path, monkeypatch, camera, height, offset):
    folder = fixture_poses(tmp_path, monkeypatch, camera)
    assert visibility.validate_poses(folder) == ["0000", "0002"]
    poses = json.loads((folder / "poses.json").read_text())["frames"]
    assert poses["0000"]["nav_position"] == poses["0002"]["nav_position"] == [1, 3, 2]
    assert poses["0000"]["theta"] == pytest.approx(np.pi / 2)
    assert poses["0002"]["theta"] == 0
    assert poses["0000"]["camera_position"] == pytest.approx([1, 2 + height, 3 + offset])
    assert poses["0002"]["camera_position"] == pytest.approx([1 + offset, 2 + height, 3])
    (folder / "Action_0002_0_depth.exr").unlink()
    with pytest.raises(ValueError, match="frame IDs"):
        visibility.validate_poses(folder)


def test_pose_rejects_stock_skeleton(tmp_path, monkeypatch):
    folder = fixture_poses(tmp_path, monkeypatch)
    (folder / f"pd_{BAG}.txt").write_text("LastBone UpperChest\n0 1 2 3 0 0 0\n")
    with pytest.raises(SystemExit, match="no root pose"):
        extract_poses.main()


def test_recorded_route_preserves_real_walk_and_removes_only_implicit_steps(tmp_path):
    p = tmp_path / "ftaa.txt"
    p.write_text("0 GRAB 0 0\n1 PUTBACK 0 0\n0 WALK 0 24\n1 WALK 24 26\n1 OPEN 27 30\n2 TURNTO 31 33\n")
    assert record.recorded_actions(p) == ["WALK", "OPEN", "TURNTO"]
    p.write_text("0 GRAB 0 3\n1 PUTBACK 3 3\n0 WALK 4 24")
    with pytest.raises(ValueError):
        record.recorded_actions(p)


def test_walk_first_has_narrow_scope(monkeypatch):
    script = ["other"] * 35 + [
        "<char0> [LookAt] <coffeetable> (202)",
        "<char0> [LookAt] <bed> (201)",
        "<char0> [Walk] <bed> (201)",
        "<char0> [LookAt] <bed> (201)",
    ]
    monkeypatch.setattr(record, "load_script", lambda source: script.copy())
    assert record.recording_route(Path(BAG)) == script
    got = record.recording_route(Path("scene10_1234567890abcdef"))
    assert got[36:38] == script[36:38][::-1]
    assert sorted(got) == sorted(script)


def test_repeated_callback_is_distinct_from_stationary_pose():
    assert audit_dataset.repeated_pairs([1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6]) == 6
    assert audit_dataset.repeated_pairs([4] * 25) == 1


def test_placement_detection_excludes_ambiguous_colors_and_tiny_or_distant_views():
    box = [1, 2, 12, 12]
    seen = placement_views.candidates({"0011": [([4, 5], 144, box)], "0012": [([5], 144, box)]})
    assert seen == {5: [(144, "0012", box)]}
    mask = np.zeros((16, 16), dtype=np.uint8)
    mask[:12, :12] = 255
    depth = np.ones_like(mask, dtype=np.float32)
    assert placement_views.ranges(mask, depth) == (True, True)
    assert placement_views.ranges(mask, depth * 2) == (False, True)
    assert placement_views.ranges(mask, depth * 5) == (False, False)
    mask[11] = 0
    assert placement_views.ranges(mask, depth) == (False, False)


def test_oracle_context_does_not_include_hidden_objects():
    context = ({1: "book", 2: "coffeetable", 3: "toy", 4: "folder"}, {1: [("on", 2)]})
    rows = [([1], 23, [0, 0, 12, 15])]
    assert models.visible_context(context, rows) == "book (top left)"
    labels = models.visible_context(context, rows + [([2], 1100, [0, 0, 620, 470])])
    assert "book on coffee table" in labels and "toy" not in labels and "folder" not in labels


def test_caption_retry_does_not_substitute_another_model(monkeypatch, tmp_path):
    fake = tmp_path / "test.png"
    fake.write_bytes(b"fixture")
    calls = []

    def answer(url, body):
        calls.append(body["model"])
        out = "非英文输出" if len(calls) == 1 else "A book rests on the table."
        return {"model": models.QWEN, "choices": [{"finish_reason": "stop", "message": {"content": out}}]}

    monkeypatch.setattr(models, "post", answer)
    assert models.generate(fake) == "A book rests on the table."
    assert calls == [models.QWEN] * 2
    assert not models.usable_caption("red red red red")


def test_archive_regular_files_only_and_repeatability(tmp_path):
    source = tmp_path / "source"
    source.write_bytes(b"test bytes")
    bundle = hub.Bundle("captions", BAG)
    contents = {bundle.prefix + name: source for name in bundle.names()}
    a, b = tmp_path / "a.tar.zst", tmp_path / "b.tar.zst"
    hub.create_archive(a, contents)
    hub.create_archive(b, contents)
    assert a.read_bytes() == b.read_bytes()
    b.write_bytes(a.read_bytes()[:-1])
    with pytest.raises(ValueError, match="Truncated"):
        hub.read_archive(b, bundle)
    b.write_bytes(a.read_bytes() + b"junk")
    with pytest.raises(ValueError, match="Unexpected data"):
        hub.read_archive(b, bundle)
    out = tmp_path / "out"
    for _ in range(2):
        assert hub.read_archive(a, bundle, sources=contents, target=out) == 2
    (out / next(iter(contents))).write_bytes(b"different")
    with pytest.raises(FileExistsError):
        hub.read_archive(a, bundle, target=out)
    for bad in ["../unsafe", "/etc/passwd", bundle.prefix + "../../other", bundle.prefix + "README.md"]:
        hub.create_archive(b, {bad: source})
        with pytest.raises(ValueError, match="Unsafe archive"):
            hub.read_archive(b, bundle, target=out)


def test_archive_cannot_write_through_existing_links(tmp_path):
    bundle = hub.Bundle("frames", BAG)
    source = tmp_path / "test"
    source.write_bytes(b"123")
    dest = tmp_path / "out"
    dest.mkdir()
    (dest / "starbench_data").symlink_to(tmp_path)
    package = tmp_path / "data.tar.zst"
    hub.create_archive(package, {bundle.prefix + "Action_0000_0_normal.png": source})
    with pytest.raises(ValueError, match="Symlink"):
        hub.read_archive(package, bundle, target=dest)
    assert not (tmp_path / BAG).exists()
