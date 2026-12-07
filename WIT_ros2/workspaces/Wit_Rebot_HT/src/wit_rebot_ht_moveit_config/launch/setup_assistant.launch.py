from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_setup_assistant_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("wit_rebot_ht_description", package_name="wit_rebot_ht_moveit_config").to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)
