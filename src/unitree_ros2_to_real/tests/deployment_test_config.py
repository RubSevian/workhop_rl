## @file deployment_test_config.py
# @brief Resolve the same local deployment profile used by terminal and web launch.
"""Resolve the same local deployment profile used by terminal and web launch."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT))
from tools.environment.deployment import render


## @brief Compute mission config path using `render` and the supplied data.
# @return The result produced by `render` after the preceding validation/projection steps.
def mission_config_path():
    return render(ROOT)
