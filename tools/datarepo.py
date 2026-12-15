"""Where the robot logs and test data live: the separate BiobuzzLogs repo (gearsincorg/BiobuzzLogs).

Since 2026-12-15 logs are kept out of this repo. Clone BiobuzzLogs next to it:
    C:\\GitHub\\FtcRobotController   (this repo)
    C:\\GitHub\\BiobuzzLogs          (git clone https://github.com/gearsincorg/BiobuzzLogs.git)
or set the environment variable BIOBUZZ_LOGS to where it is.
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REPO = Path(os.environ.get("BIOBUZZ_LOGS") or ROOT.parent / "BiobuzzLogs")
URL = "https://github.com/gearsincorg/BiobuzzLogs.git"


def data_dir(name):
    """A folder in the logs repo (made if missing). Exits with how to get the repo if it isn't there."""
    if not REPO.is_dir():
        sys.exit(f"The logs repo is not at {REPO}.\n"
                 f"Clone it next to FtcRobotController:  git clone {URL} \"{ROOT.parent / 'BiobuzzLogs'}\"\n"
                 f"or set BIOBUZZ_LOGS to where it is.")
    d = REPO / name
    d.mkdir(parents=True, exist_ok=True)
    return d
