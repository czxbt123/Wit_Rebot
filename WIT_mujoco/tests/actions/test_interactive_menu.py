from __future__ import annotations

from pathlib import Path

from WIT_mujoco.wit_mujoco.cli import build_parser

from WIT_mujoco.wit_mujoco.interactive import (
    ACTION_MENU,
)


def test_no_cli_arguments_selects_interactive_menu() -> None:
    assert build_parser().parse_args([]).command is None
    assert build_parser().parse_args(["menu"]).command == "menu"
    assert build_parser().parse_args(["menu"]).product == "panthera_ht_rebot_v1"


def test_cli_product_selection_defaults_to_wit() -> None:
    assert build_parser().parse_args(["run"]).product == "panthera_ht_rebot_v1"
    assert build_parser().parse_args(["serve"]).product == "panthera_ht_rebot_v1"
    assert build_parser().parse_args(["validate"]).product == "panthera_ht_rebot_v1"


def test_every_interactive_action_script_exists() -> None:
    root = Path(__file__).resolve().parents[2] / "examples" / "actions"
    assert len(ACTION_MENU) == 6
    for item in ACTION_MENU:
        assert (root / item.filename).is_file()
