"""Matplotlib publication styling with automatic Noto CJK font registration."""

from __future__ import annotations

from pathlib import Path

import matplotlib as mpl
import matplotlib.font_manager as fm

# Colorblind-safe Okabe-Ito inspired palette
PALETTE = {
    "blue": "#2563eb",
    "orange": "#ea580c",
    "teal": "#0d9488",
    "purple": "#7c3aed",
    "red": "#dc2626",
    "green": "#16a34a",
    "slate": "#475569",
    "dark": "#0f172a",
    "gold": "#d97706",
    "gray": "#94a3b8",
}

_FONT_REGISTERED = False
_CHINESE_FONT_NAME = "DejaVu Sans"


def _register_cjk_fonts() -> str:
    global _FONT_REGISTERED, _CHINESE_FONT_NAME
    if _FONT_REGISTERED:
        return _CHINESE_FONT_NAME

    candidates = [
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    ]
    chosen = None
    for p in candidates:
        path = Path(p)
        if path.exists():
            try:
                fm.fontManager.addfont(str(path))
                if "Regular" in path.name and chosen is None:
                    chosen = fm.FontProperties(fname=str(path)).get_name()
            except Exception:
                pass

    # Fallback scan through matplotlib font list for any Noto Sans CJK face
    if chosen is None:
        for f in fm.fontManager.ttflist:
            if "Noto Sans CJK SC" in f.name or "Noto Sans CJK" in f.name:
                chosen = f.name
                break

    if chosen:
        _CHINESE_FONT_NAME = chosen

    _FONT_REGISTERED = True
    return _CHINESE_FONT_NAME


def apply_style(font_size: float = 10.5) -> str:
    """Apply clean publication Matplotlib defaults with CJK glyph support."""
    cjk_name = _register_cjk_fonts()
    mpl.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": [cjk_name, "Noto Sans CJK SC", "Noto Sans CJK JP", "DejaVu Sans"],
            "axes.unicode_minus": False,
            "font.size": font_size,
            "axes.titlesize": font_size + 1.8,
            "axes.titleweight": "bold",
            "axes.labelsize": font_size + 0.2,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#cbd5e1",
            "axes.linewidth": 0.9,
            "axes.grid": True,
            "grid.color": "#e2e8f0",
            "grid.linewidth": 0.7,
            "grid.alpha": 0.85,
            "legend.frameon": True,
            "legend.facecolor": "#ffffff",
            "legend.edgecolor": "#e2e8f0",
            "legend.framealpha": 0.92,
            "figure.facecolor": "#ffffff",
            "axes.facecolor": "#ffffff",
            "savefig.facecolor": "#ffffff",
            "svg.fonttype": "path",
            "lines.linewidth": 1.8,
        }
    )
    return cjk_name
