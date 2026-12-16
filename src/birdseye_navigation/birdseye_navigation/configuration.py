"""One configuration source; works from source or a ROS installed entry point.

The file is config/robot.yaml in the package source folder
"""
import os
from pathlib import Path

import yaml

DEFAULT_ROOT = Path.home() / 'ros2_ws/src/birdseye_navigation'
SOURCE_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = Path(os.environ.get('RACETRACK_CONFIG', str(
    SOURCE_ROOT / 'config/robot.yaml' if (SOURCE_ROOT / 'config/robot.yaml').is_file()
    else DEFAULT_ROOT / 'config/robot.yaml'))).expanduser().resolve()
ROOT = CONFIG_PATH.parent.parent


def resolvePath(value):
    p = Path(value).expanduser()
    return p if p.is_absolute() else ROOT / p


with CONFIG_PATH.open('r', encoding='utf-8') as file:
    CONFIG = yaml.safe_load(file)

ROBOT = CONFIG['robot']
CAMERA = CONFIG['camera']
BIRDSEYE = CONFIG['birdseye']
TRACK = CONFIG['track']
NAVIGATION = CONFIG['navigation']
MEMORY = CONFIG['memory']
SPEED_PROFILES = CONFIG['speed_profiles']
NEURAL = CONFIG.get('neural_network', {})      # only for segmentation_mode:=neural
