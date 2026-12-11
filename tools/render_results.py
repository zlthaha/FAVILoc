#!/usr/bin/env python3
"""Render the README trajectory accuracy chart from audited results."""

import argparse
from html import escape
from itertools import groupby
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / "support_files/images/results.svg"


def readme_rmse_m(item):
    if "orin_validation" in item:
        return item["orin_validation"]["release_gt_rescore"]["internal_rmse_m"]
    if item.get("readme_result_source") == "selected_archive":
        return item["internal_rmse_m"]
    return item["current_version_best"]["internal_rmse_m"]


def render():
    index = json.loads((ROOT / "config/sequence_index.json").read_text(encoding="utf-8"))
    rows = index["sequences"]
    groups = [(dataset, list(items)) for dataset, items in
              groupby(rows, key=lambda item: item["dataset"])]
    dataset_styles = {
        "aerialvl": ("AerialVL", "blue"),
        "zhouzhi": ("Zhouzhi", "teal"),
    }
    chart_width = 760
    row_height, group_height = 23, 27
    plot_top = 33
    plot_bottom = plot_top + row_height * len(rows) + group_height * len(groups)
    height = plot_bottom + 40
    left, right = 20, chart_width - 20
    x0, plot_width = 140, 504
    xmax = max(1, math.ceil(max(readme_rmse_m(row) for row in rows)))
    tick_step = max(1, math.ceil(xmax / 8))
    xmax = math.ceil(xmax / tick_step) * tick_step
    scale = plot_width / xmax
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{chart_width}" height="{height}" viewBox="0 0 {chart_width} {height}" role="img" aria-labelledby="title desc">',
        '<title id="title">FAVILoc trajectory accuracy</title>',
        '<desc id="desc">Horizontal trajectory RMSE in metres for AerialVL and Zhouzhi, with Zhouzhi results measured on Jetson Orin. Source: config/sequence_index.json.</desc>',
        '<style>',
        '.canvas{fill:#fff}.text{fill:#1f2328}.muted{fill:#59636e}',
        '.grid{stroke:#d1d9e0;stroke-dasharray:2 4}.rule{stroke:#d1d9e0}',
        '.blue{color:#0969da}.teal{color:#087e78}',
        '@media (prefers-color-scheme:dark){',
        '.canvas{fill:#0d1117}.text{fill:#f0f6fc}.muted{fill:#9198a1}',
        '.grid,.rule{stroke:#3d444d}.blue{color:#58a6ff}.teal{color:#56d4c6}',
        '}',
        '</style>',
        f'<rect class="canvas" width="{chart_width}" height="{height}" rx="6"/>',
        '<g class="text" font-family="system-ui,Arial,sans-serif" font-size="14">',
        f'<text class="muted" x="{left}" y="21" font-size="12" font-weight="600">Sequence</text>',
        f'<text class="muted" x="{right}" y="21" text-anchor="end" font-size="12" font-weight="600">RMSE (m)</text>',
        f'<path class="rule" d="M{left} {plot_top}H{right}"/>',
    ]
    for tick in range(0, xmax + 1, tick_step):
        x = x0 + tick * scale
        line_class = "rule" if tick == 0 else "grid"
        svg.append(f'<path class="{line_class}" d="M{x:.2f} {plot_top}V{plot_bottom}"/>')
        svg.append(f'<text class="muted" x="{x:.2f}" y="{plot_bottom + 21}" text-anchor="middle" font-size="12">{tick}</text>')
    y = plot_top
    for dataset, items in groups:
        label, color = dataset_styles.get(dataset, (dataset, "blue"))
        svg.append(f'<g class="{color}">')
        svg.append(f'<text x="{left}" y="{y + 19}" fill="currentColor" font-weight="700">{escape(label)}</text>')
        y += group_height
        for item in items:
            name = escape(item["sequence"])
            value = readme_rmse_m(item)
            x, cy = x0 + scale * value, y + 10
            svg.append(f'<text x="{left + 12}" y="{cy + 5}">{name}</text>')
            svg.append(f'<path d="M{x0} {cy}H{x:.2f}" stroke="currentColor" stroke-opacity=".32" stroke-width="1.25"/>')
            svg.append(f'<circle cx="{x:.2f}" cy="{cy}" r="4" fill="currentColor"/>')
            svg.append(f'<text x="{right}" y="{cy + 5}" text-anchor="end" font-variant-numeric="tabular-nums">{value:.3f}</text>')
            y += row_height
        svg.append('</g>')
    svg.append('</g></svg>')
    return "\n".join(svg) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Fail if the checked-in SVG is stale")
    args = parser.parse_args()
    expected = render()
    if args.check:
        if not TARGET.exists() or TARGET.read_text(encoding="utf-8") != expected:
            raise SystemExit("Result chart is stale. Run: python3 tools/render_results.py")
        print("Result chart matches the audited metadata.")
    else:
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(expected, encoding="utf-8")
        print(TARGET.relative_to(ROOT))


if __name__ == "__main__":
    main()
