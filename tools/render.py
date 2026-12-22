#!/usr/bin/env python3
"""Vẽ bố cục ra SVG (trục y lật lại cho đúng hệ toạ độ của đề: y hướng lên).

Dùng: python tools/render.py input.json output.json layout.svg [--scale 0.2]
"""
import argparse
import colorsys
import json


def color(i, n):
    r, g, b = colorsys.hsv_to_rgb((i * 0.618033988) % 1.0, 0.45, 0.92)
    return f"#{int(r * 255):02x}{int(g * 255):02x}{int(b * 255):02x}"


def render(inp, out, scale=0.2, title=None):
    L, W = inp.get("L", 6000), inp.get("W", 1500)  # đề cho phép bỏ trống L, W (mặc định 6000 × 1500)
    types = {p["id"]: k for k, p in enumerate(inp["pieces"])}
    radius = {p["id"]: p.get("radius") for p in inp["pieces"]}
    pad = 10
    w, h = L * scale + 2 * pad, W * scale + 2 * pad + (24 if title else 0)
    top = 24 if title else 0
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0f}" height="{h:.0f}" viewBox="0 0 {w:.1f} {h:.1f}">',
             '<rect width="100%" height="100%" fill="#ffffff"/>']
    if title:
        parts.append(f'<text x="{pad}" y="17" font-family="sans-serif" font-size="14" fill="#222">{title}</text>')
    parts.append(f'<g transform="translate({pad},{pad + top + W * scale}) scale({scale},{-scale})">')
    parts.append(f'<rect x="0" y="0" width="{L}" height="{W}" fill="#f3efe6" stroke="#555" stroke-width="{1 / scale:.2f}"/>')
    for pl in out.get("placements", []):
        k = types.get(pl["piece_id"], 0)
        c = color(k, len(types))
        if "center" in pl:
            x, y = pl["center"]
            parts.append(f'<circle cx="{x:.3f}" cy="{y:.3f}" r="{radius[pl["piece_id"]]}" fill="{c}" stroke="#333" stroke-width="{0.6 / scale:.2f}"/>')
        else:
            pts = " ".join(f"{x:.3f},{y:.3f}" for x, y in pl["vertices"])
            parts.append(f'<polygon points="{pts}" fill="{c}" stroke="#333" stroke-width="{0.6 / scale:.2f}"/>')
    parts.append("</g></svg>")
    return "\n".join(parts)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("svg")
    ap.add_argument("--scale", type=float, default=0.2)
    ap.add_argument("--title", default=None)
    a = ap.parse_args()
    inp = json.load(open(a.input, encoding="utf-8-sig"))
    out = json.load(open(a.output, encoding="utf-8-sig"))
    open(a.svg, "w", encoding="utf-8").write(render(inp, out, a.scale, a.title))
