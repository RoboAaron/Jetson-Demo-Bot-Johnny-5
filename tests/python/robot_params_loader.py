#!/usr/bin/env python3
"""Load robot parameters from config/robot_params.yaml"""

import yaml
from pathlib import Path

def get_robot_params_path():
    """Return path to robot_params.yaml"""
    repo_root = Path(__file__).parent.parent.parent
    return repo_root / "johnny5_bringup" / "config" / "robot_params.yaml"

def load_robot_params():
    """Load robot parameters from YAML file"""
    path = get_robot_params_path()
    with open(path, 'r') as f:
        return yaml.safe_load(f)

def get_value(params, key, default=None):
    """Get parameter value, returning default if None or missing"""
    value = params.get('johnny5', {}).get('ros__parameters', {}).get(key, default)
    return value if value is not None else default
