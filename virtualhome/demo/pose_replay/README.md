# STARBench mounted-camera pose replay

The pilot uses the published scene 4 recording `scene4_134e5fdd2ccdea8b` and its 40-action walking and looking script. The original graph and object placement are the inputs for both the new recording and the separate playback simulator. Each capture uses the stock `FIRST_PERSON` camera mounted on Female2, 640×480, at 5 fps.

## Simulator

Start with the [v2.3.0 root-pose recorder build](https://github.com/TieJean/virtualhome/releases/tag/sim-v2.3.0-p1p2). Its managed assembly SHA-256 is `1555717955aea1a38278a2dbe53878e66ffcd02793863b9f3a56c0397771562a`. It writes the root position and forward vector to the skeleton file at each captured frame. To add body-heading playback, use a private copy of this simulator and the .NET 8 SDK. From the VirtualHome checkout, run

```bash
managed=linux_exec.v2.3.0_Data/Managed
virtualhome/simulation/unity_simulator/pose_extension/build.sh \
    "$RECORDER_SIM/$managed" "$PLAYBACK_SIM/$managed"
```

Use separate recorder and playback Unity processes. Mount an empty collection output directory as `/Output` in the recorder. The Python collector expects the same host directory in `--output`.

## Recording and replay

With the usual VirtualHome Python environment and both simulators running, execute from this directory

```bash
python record.py "$SOURCE_BAG" --port 28741 --output "$PILOT/new"
```

The native frame directory is `$PILOT/new/<bag>/0`. Its `poses.json` uses Unity world coordinates. For an upright avatar, `root_rotation` is the yaw quaternion in XYZW order. The camera transform is derived from the fixed mount. Frame numbers are preserved, including gaps between action batches.

Source ROS 2 and the AMRL service definitions, with the public STARBench package on `PYTHONPATH`. Start the bridge in one terminal, then the client in a second terminal on the same ROS domain.

```bash
mkdir -p "$PILOT/playback"
python navigation.py "$SOURCE_BAG" --port 28742 --audit "$PILOT/playback/transforms.jsonl"
python playback.py "$PILOT/new/$(basename "$SOURCE_BAG")/0/poses.json" "$PILOT/playback"
```

The public `navigate(pos, theta)` client calls `/moma/navigate`. Supply `pos=[Unity X, Unity Z, Unity Y]` and `theta=atan2(forward_Z, forward_X)` in radians. The bridge converts this to Unity yaw, warps the avatar, sets its root rotation, and returns a single BGR image in the service's existing `pano_images` array. With `--audit`, each line records the root transform read back from Unity and the live camera matrix queried after capture.

`review.py "$SOURCE_BAG" "$PILOT"` checks frame IDs, verifies the independent live transforms, and encodes the original, new, playback and comparison videos. It requires ffmpeg, OpenCV, NumPy and SciPy. The comparison pairs new and playback frames exactly and resamples the original within each corresponding scripted action to account for different action durations.

### ROS 1 playback

Source ROS 1 and the ROS 1 `amrl_msgs` workspace, start `roscore`, and run the same `navigation.py` and `playback.py` commands above in ROS 1 shells. Use a new output directory for this run. The scripts select `rospy` when `ROS_VERSION=1`. Playback uses the public `starbench.action_utils.navigate` client. The patched simulator, pose file, coordinate order, and single-camera response are shared with ROS 2.
