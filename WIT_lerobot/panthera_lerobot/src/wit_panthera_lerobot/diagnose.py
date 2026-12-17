"""Sample both witd instances over read-only RPC and emit timestamped JSON lines."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime
from typing import Any

from .common import BridgeDataError, positions_from_snapshot
from .rpc_client import WitRpcClient, WitRpcError


def sample(client: WitRpcClient) -> dict[str, Any]:
    timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
    record = {"time": timestamp, "instance_id": client.expected_instance_id, "port": client.port}
    try:
        if not client.is_connected:
            client.connect()
        started = time.monotonic()
        snapshot = client.telemetry()
        rtt_ms = (time.monotonic() - started) * 1000
    except WitRpcError as error:
        client.close()
        return {**record, "rpc_error": str(error)}

    state = snapshot.get("state")
    fault = snapshot.get("fault")
    issues = []
    if fault:
        issues.append(str(fault))
    if state not in {"ready", "active"}:
        issues.append(f"runtime state: {state}")
    # Idle polling has a different cadence from the active control loop.
    try:
        positions_from_snapshot(snapshot, 150.0 if state == "ready" else 100.0)
    except BridgeDataError as error:
        issues.append(str(error))

    return {
        **record,
        "rpc_rtt_ms": round(rtt_ms, 3),
        "state": state,
        "fault": fault,
        "task": snapshot.get("task"),
        "issues": issues,
        "motors": snapshot.get("motors"),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--watch", action="store_true", help="Continue sampling at 5 Hz until Ctrl+C.")
    args = parser.parse_args()
    clients = (
        WitRpcClient("127.0.0.1", 8766, timeout_s=0.25, expected_instance_id="panthera_leader"),
        WitRpcClient("127.0.0.1", 8767, timeout_s=0.25, expected_instance_id="panthera_follower"),
    )
    try:
        while True:
            started = time.monotonic()
            records = [sample(client) for client in clients]
            for record in records:
                print(json.dumps(record, ensure_ascii=False, separators=(",", ":")), flush=True)
            if not args.watch:
                return int(any(record.get("rpc_error") or record.get("issues") for record in records))
            time.sleep(max(0.0, 0.2 - (time.monotonic() - started)))
    except KeyboardInterrupt:
        return 0
    finally:
        for client in clients:
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
