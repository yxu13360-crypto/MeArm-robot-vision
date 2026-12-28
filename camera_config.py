"""Camera source shared by camera_test.py, color_detect.py and pick_place.py.

Resolution order:
1. an explicit ``--source`` command-line argument (where supported);
2. the ``ROBOT_VISION_CAMERA_SOURCE`` environment variable;
3. ``ROBOT_VISION_CAMERA_SOURCE`` in a local ``.env`` file (git-ignored);
4. ``"0"`` -- the first local USB camera.

Copy ``.env.example`` to ``.env`` and fill in your own RTSP URL or camera
index.  Never commit the real RTSP URL: it can contain a username and password.
"""

from __future__ import annotations

import os
from pathlib import Path

ENV_NAME = "ROBOT_VISION_CAMERA_SOURCE"
ENV_FILE = Path(__file__).with_name(".env")
FALLBACK_CAMERA_SOURCE = "0"


def _value_from_dotenv(path: Path) -> str:
    try:
        lines = path.read_text(encoding="utf-8-sig").splitlines()
    except (OSError, UnicodeError):
        return ""
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].lstrip()
        key, separator, value = line.partition("=")
        if not separator or key.strip() != ENV_NAME:
            continue
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        return value.strip()
    return ""


def get_camera_source() -> str:
    """Return the configured camera source without exposing it in the repo."""
    return (
        os.environ.get(ENV_NAME, "").strip()
        or _value_from_dotenv(ENV_FILE)
        or FALLBACK_CAMERA_SOURCE
    )


CAMERA_SOURCE = get_camera_source()
