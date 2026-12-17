"""LeRobot plugin registration for WIT-controlled Panthera-HT arms.

The lightweight RPC and coordinate helpers intentionally remain importable in
commissioning/test environments where LeRobot itself is not installed.
"""

from importlib.util import find_spec


if find_spec("lerobot") is None:
    __all__: list[str] = []
else:
    from .panthera_follower import PantheraFollower, PantheraFollowerConfig
    from .panthera_leader import PantheraLeader, PantheraLeaderConfig

    __all__ = [
        "PantheraFollower",
        "PantheraFollowerConfig",
        "PantheraLeader",
        "PantheraLeaderConfig",
    ]
