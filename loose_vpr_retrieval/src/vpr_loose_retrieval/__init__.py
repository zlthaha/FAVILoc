"""Satellite retrieval for loose VIO–VPR coupling.

Importing this package does not load ROS, PyTorch, TensorRT or an encoder.
"""

from pathlib import Path


def dino_weights_directory():
    """Locate repository assets or the equivalent ROS-installed assets."""
    source_package = Path(__file__).resolve().parents[2]
    if (source_package / 'package.xml').is_file():
        return source_package.parent / 'weights' / 'dino'

    # In install space Python modules and ROS package resources are separate.
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('vpr_loose_retrieval')).parent / 'weights' / 'dino'
