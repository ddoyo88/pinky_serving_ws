import os
import time

from pinky_dashboard.procs import Proc


def wait(cond, timeout=20.0):
    end = time.time() + timeout
    while time.time() < end and not cond():
        time.sleep(0.05)
    return cond()


def test_stop_reaches_the_whole_process_group(tmp_path):
    # a parent that exits on SIGINT and a grandchild that ignores SIGINT and SIGTERM
    script = "trap '' INT TERM; sleep 300 & echo child $!; wait"
    p = Proc('r', 'x', ['bash', '-c', script], dict(os.environ), str(tmp_path / 'x.log'))
    assert wait(lambda: any(line.startswith('child ') for line in p.lines))
    child = int(next(line for line in p.lines if line.startswith('child ')).split()[1])
    p.stop()
    assert wait(lambda: not p.alive())
    assert wait(lambda: not os.path.exists(f'/proc/{child}') or open(f'/proc/{child}/stat').read().split()[2] == 'Z')
    assert p.status()['state'] == 'stopped'


def test_task_exit_code_and_log(tmp_path):
    p = Proc('r', 'x', ['bash', '-c', 'echo hello; exit 3'], dict(os.environ), str(tmp_path / 'y.log'))
    assert wait(lambda: p.code is not None)
    assert p.status()['state'] == 'failed' and p.code == 3
    assert 'hello' in list(p.lines)
    assert wait(lambda: 'exit 3' in (tmp_path / 'y.log').read_text())
