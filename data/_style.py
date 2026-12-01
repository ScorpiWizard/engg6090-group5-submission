"""Shared figure style for the ENGG*6090 Group 5 report (all figures).

Use at the top of every figure generator, before any plotting:

    import sys, pathlib
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))   # or the path to report/figures
    from _style import fig_style, COLORS, save
    fig_style()

Rules:
- Times New Roman for every piece of text, mathtext in STIX (Times-like).
- Draw at final print width: figsize width = the {width=} used in the markdown.
- Text 9 pt, ticks/legend 8 pt, panel letters 10 pt bold, never under 7 pt.
- PNG at 300 dpi, white background, no top/right spines.
- Okabe-Ito colours with fixed meanings (see COLORS).
- SVG keeps text as text with font-family "Times New Roman, Times, serif".

fig_style() raises RuntimeError if Times New Roman does not resolve (no silent fallback).
Needs matplotlib (on this Mac: /usr/local/bin/python3.12).
"""
from __future__ import annotations

import warnings

FONT = "Times New Roman"
SVG_FONT_FAMILY = "Times New Roman, Times, serif"
DPI = 300

# Okabe-Ito palette with fixed meanings across all figures.
COLORS = {
    "black": "#000000",
    "blue": "#0072B2",
    "orange": "#E69F00",
    "green": "#009E73",
    "vermillion": "#D55E00",
    "sky": "#56B4E9",
    "yellow": "#F0E442",
    "purple": "#CC79A7",
    "grey": "#7F7F7F",
    # meanings
    "power": "#D55E00",       # vermillion
    "i2c": "#0072B2",         # blue
    "pwm": "#E69F00",         # orange (PWM / motor)
    "motor": "#E69F00",
    "serial": "#009E73",      # green (UART / USB)
    "usb": "#009E73",
    "ground": "#7F7F7F",      # grey
    "measured": "#0072B2",    # measured data: black or blue
    "reference": "#7F7F7F",   # model / reference: grey dashed (use REF_STYLE)
}
CYCLE = ["#0072B2", "#D55E00", "#009E73", "#E69F00", "#56B4E9", "#CC79A7", "#000000"]
REF_STYLE = {"color": "#7F7F7F", "linestyle": "--", "linewidth": 0.8}

TEXT_PT = 9
TICK_PT = 8
PANEL_PT = 10
MIN_PT = 7


def check_font() -> str:
    """Return the path of the Times New Roman file; raise if it does not resolve."""
    from matplotlib import font_manager as fm

    try:
        path = fm.findfont(fm.FontProperties(family=FONT), fallback_to_default=False)
    except ValueError as exc:  # matplotlib raises ValueError when not found
        raise RuntimeError(
            "Times New Roman not found by matplotlib. Install it or rebuild the font "
            "cache (rm ~/.matplotlib/fontlist-*.json). Figures must not fall back to another font."
        ) from exc
    name = fm.FontProperties(fname=path).get_name()
    if name != FONT:
        raise RuntimeError(f"findfont returned {path!r} ({name}), not {FONT}")
    return path


def fig_style() -> str:
    """Apply the report figure style to matplotlib rcParams. Returns the TNR font path."""
    import matplotlib as mpl

    path = check_font()
    mpl.rcParams.update({
        "font.family": "serif",
        "font.serif": [FONT],
        "font.size": TEXT_PT,
        "axes.titlesize": TEXT_PT,
        "axes.labelsize": TEXT_PT,
        "xtick.labelsize": TICK_PT,
        "ytick.labelsize": TICK_PT,
        "legend.fontsize": TICK_PT,
        "legend.title_fontsize": TICK_PT,
        "figure.titlesize": PANEL_PT,
        "mathtext.fontset": "stix",
        "mathtext.rm": "serif",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.linewidth": 0.6,
        "axes.edgecolor": "#333333",
        "axes.prop_cycle": mpl.cycler(color=CYCLE),
        "axes.grid": False,
        "grid.color": "#DDDDDD",
        "grid.linewidth": 0.4,
        "lines.linewidth": 0.8,
        "lines.markersize": 3,
        "xtick.major.width": 0.6,
        "ytick.major.width": 0.6,
        "xtick.major.size": 2.5,
        "ytick.major.size": 2.5,
        "legend.frameon": False,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "savefig.dpi": DPI,
        "figure.dpi": 100,
        "savefig.bbox": "tight",
        "savefig.pad_inches": 0.02,
        "svg.fonttype": "none",       # keep SVG text as text
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
    })
    # Any later fallback to another font is an error, not a warning.
    warnings.filterwarnings("error", message=r"findfont: Font family .* not found")
    return path


def panel_label(ax, letter: str, x: float = -0.12, y: float = 1.04):
    """Bold panel letter, e.g. panel_label(ax, 'a') -> (a)."""
    ax.text(x, y, f"({letter})", transform=ax.transAxes, fontsize=PANEL_PT,
            fontweight="bold", va="bottom", ha="left")


def save(fig, path, svg: bool = False):
    """Save PNG at 300 dpi (and optionally an SVG beside it with TNR font-family)."""
    import pathlib

    path = pathlib.Path(path)
    fig.savefig(path.with_suffix(".png"), dpi=DPI)
    if svg:
        svg_path = path.with_suffix(".svg")
        fig.savefig(svg_path)
        txt = svg_path.read_text(encoding="utf-8")
        import re

        # matplotlib writes 'Times New Roman' or 'Times New Roman', serif in style attributes
        txt = re.sub(r"'Times New Roman'(?:, serif)?", "'Times New Roman', Times, serif", txt)
        txt = txt.replace('font-family="Times New Roman"', f'font-family="{SVG_FONT_FAMILY}"')
        svg_path.write_text(txt, encoding="utf-8")


if __name__ == "__main__":
    print("Times New Roman:", fig_style())
