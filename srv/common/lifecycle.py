import os
import signal
from pathlib import Path


class GracefulKiller:
    def __init__(self):
        self._running = True
        signal.signal(signal.SIGTERM, self._handle)
        signal.signal(signal.SIGINT, self._handle)

    def _handle(self, signum, frame):
        self._running = False

    @property
    def running(self) -> bool:
        return self._running


def write_pid_file(pid_file: str, pid: int = None):
    if pid is None:
        pid = os.getpid()
    Path(pid_file).parent.mkdir(parents=True, exist_ok=True)
    with open(pid_file, "w") as f:
        f.write(str(pid))


def read_pid_file(pid_file: str) -> int | None:
    try:
        with open(pid_file) as f:
            return int(f.read().strip())
    except (FileNotFoundError, ValueError):
        return None


def cleanup_pid_file(pid_file: str):
    try:
        os.remove(pid_file)
    except FileNotFoundError:
        pass


def check_pid_file(pid_file: str) -> tuple[bool, int | None]:
    pid = read_pid_file(pid_file)
    if pid is None:
        return False, None
    try:
        os.kill(pid, 0)
        return True, pid
    except OSError:
        return False, None


def kill_existing(pid_file: str):
    alive, pid = check_pid_file(pid_file)
    if alive:
        os.kill(pid, signal.SIGTERM)
        try:
            os.waitpid(pid, 0)
        except ChildProcessError:
            pass
        cleanup_pid_file(pid_file)
        return pid
    return None
