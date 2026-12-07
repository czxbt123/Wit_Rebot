"""Wait for a localhost simulator bridge, then replace this process with witd."""

from __future__ import annotations

import argparse
import os
import socket
import time


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", required=True, type=int)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.host not in {"127.0.0.1", "localhost"}:
        parser.error("only a localhost simulator bridge is allowed")
    if not 1 <= args.port <= 65535 or args.timeout <= 0.0:
        parser.error("invalid bridge port or timeout")
    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if not command:
        parser.error("a command after -- is required")

    deadline = time.monotonic() + args.timeout
    try:
        while True:
            try:
                with socket.create_connection((args.host, args.port), timeout=0.5):
                    break
            except OSError:
                if time.monotonic() >= deadline:
                    raise SystemExit(
                        f"simulator bridge {args.host}:{args.port} was not ready "
                        f"within {args.timeout:g} s"
                    )
                time.sleep(0.1)
    except KeyboardInterrupt:
        return
    # Let the bridge finish the short readiness connection before witd opens
    # its persistent control session. This avoids racing two connection
    # handlers during simulator startup.
    time.sleep(0.25)
    # witd is built against the project's cmeel Pinocchio stack. A sourced
    # ROS 2 overlay prepends Humble's incompatible Pinocchio/Coal/Boost ABI
    # to LD_LIBRARY_PATH and can crash witd before it prints its banner. The
    # executable carries the correct RUNPATH, so do not inherit ROS paths.
    os.environ.pop("LD_LIBRARY_PATH", None)
    os.execv(command[0], command)


if __name__ == "__main__":
    main()
