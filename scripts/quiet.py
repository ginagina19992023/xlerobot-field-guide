"""Import first to silence the torchcodec fallback warning LeRobot prints on every command on Jetson boards.

Usage:
    import quiet  # noqa: F401
"""
import logging
logging.getLogger('lerobot.utils.import_utils').setLevel(logging.ERROR)
