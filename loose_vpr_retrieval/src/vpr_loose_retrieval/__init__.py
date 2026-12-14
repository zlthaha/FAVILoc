"""Satellite retrieval for loose VIO–VPR coupling.

Importing this package does not load ROS, PyTorch, TensorRT or an encoder.
"""

from pathlib import Path


def dino_weights_directory():
    """Locate repository assets or the equivalent Catkin-installed assets."""
    source_package = Path(__file__).resolve().parents[2]
    if (source_package / 'package.xml').is_file():
        return source_package.parent / 'weights' / 'dino'

    # In install space Python modules and ROS package resources are separate.
    from rospkg import RosPack
    return Path(RosPack().get_path('vpr_loose_retrieval')).parent / 'weights' / 'dino'
