"""Load existing flat dataset YAML files for ROS2 launch parameters."""

from __future__ import annotations

import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory


_PACKAGE_FIND = re.compile(r"\$\(find\s+([^)]+)\)")


def load_flat_parameter_yaml(path):
    with open(os.path.expanduser(path), "r") as stream:
        parameters = yaml.safe_load(stream) or {}
    if not isinstance(parameters, dict):
        raise ValueError("retrieval parameter YAML must contain a flat mapping")

    def resolve(value):
        if isinstance(value, str):
            value = _PACKAGE_FIND.sub(
                lambda match: get_package_share_directory(match.group(1).strip()),
                value,
            )
            return os.path.normpath(value) if value.startswith("/") else value
        if isinstance(value, list):
            return [resolve(item) for item in value]
        if isinstance(value, dict):
            return {key: resolve(item) for key, item in value.items()}
        return value

    return {key: resolve(value) for key, value in parameters.items()}
