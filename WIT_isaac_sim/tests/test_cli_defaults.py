from wit_isaac_sim.cli import build_parser
from wit_isaac_sim.registry import DEFAULT_PRODUCT_ID


def test_run_defaults_to_wit_product() -> None:
    args = build_parser().parse_args(["run"])

    assert args.product == DEFAULT_PRODUCT_ID == "panthera_ht_rebot_v1"
