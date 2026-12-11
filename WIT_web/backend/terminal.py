"""Loopback-only PTY sessions for the Motion Studio browser terminal."""

from __future__ import annotations

import asyncio
import fcntl
import os
from pathlib import Path
import pty
import signal
import struct
import sys
import termios
from urllib.parse import urlsplit


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
# Use the exact interpreter that runs Motion Studio.  The installer creates
# WIT_web/.venv, whereas a user's interactive .bashrc may automatically select
# Conda ``base`` and hide that environment again.
PROJECT_PYTHON_BIN = Path(sys.executable).absolute().parent
LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}


def same_loopback_origin(origin: str | None, host: str | None) -> bool:
    """Accept browser WebSockets only from the loopback HTTP origin itself."""
    if not origin or not host:
        return False
    try:
        parsed = urlsplit(origin)
        origin_host = parsed.hostname
    except ValueError:
        return False
    if parsed.scheme not in {"http", "https"} or origin_host not in LOOPBACK_HOSTS:
        return False
    try:
        host_name = urlsplit(f"//{host}").hostname
    except ValueError:
        return False
    return host_name in LOOPBACK_HOSTS and parsed.netloc.lower() == host.lower()


class TerminalSession:
    """One interactive Bash process attached to a private pseudo-terminal."""

    def __init__(
        self,
        cwd: Path = REPOSITORY_ROOT,
        extra_environment: dict[str, str] | None = None,
    ) -> None:
        self.cwd = cwd.resolve()
        self.extra_environment = dict(extra_environment or {})
        self.pid: int | None = None
        self.master_fd: int | None = None
        self._closed = False

    def start(self, columns: int = 120, rows: int = 32) -> None:
        if self.pid is not None:
            raise RuntimeError("terminal session has already started")
        if self.cwd != REPOSITORY_ROOT.resolve() or not self.cwd.is_dir():
            raise RuntimeError("terminal working directory is unavailable")

        pid, master_fd = pty.fork()
        if pid == 0:
            os.chdir(self.cwd)
            environment = dict(os.environ)
            if (PROJECT_PYTHON_BIN / "python").is_file():
                environment["PATH"] = os.pathsep.join((
                    str(PROJECT_PYTHON_BIN),
                    environment.get("PATH", ""),
                ))
            environment.update({
                "TERM": "xterm-256color",
                "COLORTERM": "truecolor",
                "PWD": str(self.cwd),
                "VIRTUAL_ENV": str(PROJECT_PYTHON_BIN.parent),
                "PS1": "(wit-rebot-web) \\u@\\h:\\w\\$ ",
            })
            environment.update(self.extra_environment)
            # Do not source ~/.bashrc here: Conda's automatic ``base`` hook
            # would overwrite PATH and make repository demos miss PyYAML and
            # the SDK packages installed by Wit_Rebot_setup_ubuntu.sh.
            os.execvpe(
                "/bin/bash",
                ["/bin/bash", "--noprofile", "--norc", "-i"],
                environment,
            )
        self.pid = pid
        self.master_fd = master_fd
        self.resize(columns, rows)

    async def read(self, size: int = 65536) -> bytes:
        """Read one PTY chunk without blocking the FastAPI event loop."""
        fd = self._fd()
        loop = asyncio.get_running_loop()
        ready: asyncio.Future[bytes] = loop.create_future()

        def on_readable() -> None:
            if ready.done():
                return
            try:
                ready.set_result(os.read(fd, size))
            except OSError:
                ready.set_result(b"")

        loop.add_reader(fd, on_readable)
        try:
            return await ready
        finally:
            loop.remove_reader(fd)

    def write(self, data: str) -> None:
        payload = data.encode("utf-8")
        if len(payload) > 65536:
            raise ValueError("terminal input exceeds 64 KiB")
        os.write(self._fd(), payload)

    def resize(self, columns: int, rows: int) -> None:
        columns = max(20, min(int(columns), 500))
        rows = max(5, min(int(rows), 200))
        fcntl.ioctl(
            self._fd(),
            termios.TIOCSWINSZ,
            struct.pack("HHHH", rows, columns, 0, 0),
        )
        if self.pid:
            try:
                os.killpg(self.pid, signal.SIGWINCH)
            except ProcessLookupError:
                pass

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        fd, pid = self.master_fd, self.pid
        self.master_fd = None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        if pid is None:
            return
        try:
            os.killpg(pid, signal.SIGHUP)
        except ProcessLookupError:
            pass
        for _ in range(20):
            try:
                finished, _ = os.waitpid(pid, os.WNOHANG)
            except ChildProcessError:
                return
            if finished:
                return
            await asyncio.sleep(0.05)
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            await asyncio.to_thread(os.waitpid, pid, 0)
        except ChildProcessError:
            pass

    def _fd(self) -> int:
        if self._closed or self.master_fd is None:
            raise OSError("terminal session is closed")
        return self.master_fd


class TerminalRegistry:
    """Track browser-owned PTYs so application shutdown can reap every shell."""

    def __init__(self) -> None:
        self.sessions: set[TerminalSession] = set()

    def create(
        self,
        ros_session_id: str | None = None,
        witd_endpoint: str = "127.0.0.1:8765",
    ) -> TerminalSession:
        sdk_root = REPOSITORY_ROOT / "WIT_sdk"
        python_path = os.environ.get("PYTHONPATH", "")
        terminal_environment = {
            "WIT_REBOT_ROOT": str(REPOSITORY_ROOT),
            "WITD_ENDPOINT": witd_endpoint,
            "PYTHONPATH": os.pathsep.join(
                value for value in (
                    str(REPOSITORY_ROOT / "WIT_core"), str(sdk_root), python_path
                ) if value
            ),
        }
        if ros_session_id:
            terminal_environment.update({
                "WTZN_ROS_SESSION_ID": ros_session_id,
                "WTZN_WEB_ENDPOINT": "http://127.0.0.1:8088",
            })
        session = TerminalSession(extra_environment=terminal_environment)
        session.start()
        self.sessions.add(session)
        return session

    async def discard(self, session: TerminalSession) -> None:
        self.sessions.discard(session)
        await session.close()

    async def shutdown(self) -> None:
        sessions = tuple(self.sessions)
        self.sessions.clear()
        await asyncio.gather(*(session.close() for session in sessions))
