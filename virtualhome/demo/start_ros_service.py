"""Start the STARBench ROS 1 bridge with a single character-mounted camera."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "pose_replay"))
from service import main

if __name__ == "__main__":
    main(version=1)
