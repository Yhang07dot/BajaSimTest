"""Own and reap Gazebo's session within the ROS launch shutdown budget."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


def session_groups(session):
    """Live groups in the isolated session we created, excluding zombies."""
    groups = set()
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            pid = int(entry.name)
            if os.getsid(pid) != session:
                continue
            state = (entry/'stat').read_text().rsplit(')', 1)[1].split()[0]
            if state != 'Z':
                groups.add(os.getpgid(pid))
        except (ProcessLookupError, FileNotFoundError, PermissionError):
            continue
    return groups


def stop_group(process, stages=((signal.SIGINT, 3), (signal.SIGTERM, 2),
                                (signal.SIGKILL, 1))):
    # All callers create this child with start_new_session=True. Gazebo's
    # server/GUI create additional process groups inside that same session.
    if process.pid == os.getsid(0):
        raise ValueError('Refusing to clean up the caller session')
    for sig, timeout in stages:
        process.poll()
        groups = session_groups(process.pid)
        if not groups:
            return
        for group in groups:
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            process.poll()  # Reap the direct child as soon as it exits.
            if not session_groups(process.pid):
                return
            time.sleep(0.05)
    try:
        process.wait(timeout=0.5)
    except subprocess.TimeoutExpired:
        pass


def main():
    stopping=False

    def stop(_signum,_frame):
        nonlocal stopping
        stopping=True

    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    process=subprocess.Popen(sys.argv[1:],start_new_session=True)
    try:
        while process.poll() is None and not stopping:time.sleep(0.1)
        return 0 if stopping else process.returncode
    finally:
        stop_group(process)


if __name__=='__main__':raise SystemExit(main())
