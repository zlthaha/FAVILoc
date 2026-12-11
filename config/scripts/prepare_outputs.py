#!/usr/bin/env python3
"""Create output parents for one central sequence without changing parameters."""

import argparse
from pathlib import Path
import re

import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True)
    parser.add_argument('--sequence', required=True)
    args = parser.parse_args()
    root = Path(get_package_share_directory('vins_vpr_config')).resolve()
    folder = (root / args.dataset / args.sequence).resolve()
    if folder.parent.parent != root:
        parser.error('expected a dataset/sequence directly under the config package')

    parents = set()
    for module in ('vins', 'query', 'vpr', 'matcher', 'fusion'):
        path = folder / (module + '_config.yaml')
        text = path.read_text(encoding='utf-8')
        if module == 'vins':
            # VINS uses OpenCV YAML, including !!opencv-matrix tags. Only the
            # output scalars are needed here; do not rewrite this calibration.
            params = {m.group(1): yaml.safe_load(m.group(2))
                      for m in re.finditer(r'^(output_path|\w*diagnostics\w*(?:file|path)):\s*(.+)$',
                                           text, flags=re.M)}
        else:
            params = yaml.safe_load(text)
        for key, value in params.items():
            if not value or not isinstance(value, str):
                continue
            is_output = (key == 'output_path' or key in (
                'fused_result_file', 'internal_result_file',
                'pose_graph_optimization_audit_file') or
                ('diagnostics' in key and key.endswith('_file')))
            if not is_output:
                continue
            target = Path(value).expanduser()
            if not target.is_absolute():
                raise ValueError('output path must be absolute: ' + value)
            parents.add(target if key == 'output_path' else target.parent)
    for parent in sorted(parents):
        parent.mkdir(parents=True, exist_ok=True)
        print(parent)


if __name__ == '__main__':
    main()
