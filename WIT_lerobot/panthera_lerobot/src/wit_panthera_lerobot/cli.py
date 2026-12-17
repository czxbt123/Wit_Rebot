"""Launch the LeRobot 0.7.0 commands with the Panthera package loaded."""


def record_main() -> None:
    from lerobot.scripts.lerobot_record import main
    main()


def teleoperate_main() -> None:
    from lerobot.scripts.lerobot_teleoperate import main
    main()


def replay_main() -> None:
    from lerobot.scripts.lerobot_replay import main
    main()
