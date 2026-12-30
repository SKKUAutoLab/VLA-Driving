"""Stop Gazebo GUI sessions launched by this workspace, even after the parent exits."""
import os
from pathlib import Path
import signal
import sys

marker = f"COURSE_VLA_GAZEBO_GUI={Path(sys.argv[1]).resolve()}".encode()
groups = set()
for proc in Path("/proc").iterdir():
    if not proc.name.isdecimal():
        continue
    try:
        if proc.stat().st_uid != os.getuid() or marker not in (proc / "environ").read_bytes().split(b"\0"):
            continue
        pid = int(proc.name)
        group = os.getpgid(pid)
        if group == os.getsid(pid) and group != os.getpgrp():
            groups.add(group)
    except OSError:
        continue

for group in groups:
    try:
        os.killpg(group, signal.SIGKILL)
    except ProcessLookupError:
        pass
