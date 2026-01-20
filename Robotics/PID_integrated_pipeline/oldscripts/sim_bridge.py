import os
import sys


def _repo_root():
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def _add_task09_to_path():
    root = _repo_root()
    task09 = os.path.join(root, "task09_robotics_environment")
    if task09 not in sys.path:
        sys.path.insert(0, task09)
    return task09


TASK09_DIR = _add_task09_to_path()

os.chdir(TASK09_DIR)

from sim_class import Simulation  # noqa: E402