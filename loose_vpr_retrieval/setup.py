#!/usr/bin/env python3
"""Python package metadata for loose VPR retrieval."""

from setuptools import find_packages, setup


setup(
    name='vpr_loose_retrieval',
    version='0.1.0',
    packages=find_packages('src'),
    package_dir={'': 'src'},
    package_data={'vpr_loose_retrieval.third_party.dino': ['LICENSE']},
    zip_safe=False,
)
