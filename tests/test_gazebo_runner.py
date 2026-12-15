"""Exercise ownership of real POSIX descendants without needing Gazebo."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from baja_perception_sim.gazebo_runner import stop_group


@pytest.mark.skipif(os.name != 'posix', reason='Gazebo runner owns a POSIX process group')
@pytest.mark.parametrize('own_group', [False, True])
def test_cleanup_descendant_when_launcher_already_exited(tmp_path, own_group):
    pidfile = tmp_path / 'child.pid'
    child = ('import os,signal,time; from pathlib import Path; '
             'signal.signal(signal.SIGINT,signal.SIG_IGN); '
             'signal.signal(signal.SIGTERM,signal.SIG_IGN); '
             f'Path({str(pidfile)!r}).write_text(str(os.getpid())); time.sleep(60)')
    launcher = (f'import subprocess,sys,os; subprocess.Popen([sys.executable,"-c",{child!r}], '
                f'preexec_fn={"os.setpgrp" if own_group else "None"})')
    process = subprocess.Popen([sys.executable, '-c', launcher], start_new_session=True)
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                                 start_new_session=True)
    try:
        process.wait(timeout=5)
        deadline = time.monotonic() + 5
        while not pidfile.exists() and time.monotonic() < deadline:
            time.sleep(.02)
        assert pidfile.exists()
        descendant = int(pidfile.read_text())
        stop_group(process, ((signal.SIGINT, .1), (signal.SIGTERM, .1),
                             (signal.SIGKILL, .5)))
        stat = Path(f'/proc/{descendant}/stat')
        assert not stat.exists() or stat.read_text().split()[2] == 'Z'
        assert unrelated.poll() is None
    finally:
        unrelated.kill()
        unrelated.wait(timeout=5)
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def test_cleanup_already_gone_group():
    process = subprocess.Popen([sys.executable, '-c', 'pass'], start_new_session=True)
    process.wait(timeout=5)
    if os.name == 'posix':
        stop_group(process)
