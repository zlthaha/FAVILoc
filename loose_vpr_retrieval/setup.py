#!/usr/bin/env python3
"""Register retrieval modules for Catkin devel and installation spaces."""

from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup


setup(**generate_distutils_setup(
    packages=[
        'vpr_loose_retrieval',
        'vpr_loose_retrieval.dino',
        'vpr_loose_retrieval.experiments',
        'vpr_loose_retrieval.third_party',
        'vpr_loose_retrieval.third_party.dino',
    ],
    package_dir={'': 'src'},
    package_data={'vpr_loose_retrieval.third_party.dino': ['LICENSE']},
))
