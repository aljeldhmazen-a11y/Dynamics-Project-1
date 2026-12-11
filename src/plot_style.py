"""Shared colours and matplotlib styling. Each point of interest keeps one colour."""
import matplotlib as mpl

COLOR_O = "#6b6b6b"   # crank axis (fixed)
COLOR_A = "#257de0"   # crank pin
COLOR_G = "#00a383"   # rod centre of mass / connecting rod
COLOR_B = "#f47230"   # wrist pin / piston
TEXT = "#191919"
TEXT2 = "#666666"
GRID = "#e6e6e6"
REF = "#8a8a8a"       # approximation / reference lines (dashed)
METAL = "#4a4f57"
METAL_LIGHT = "#c9ccd1"


def apply():
    mpl.rcParams.update({
        "figure.facecolor": "white", "axes.facecolor": "white",
        "axes.edgecolor": GRID, "axes.labelcolor": TEXT2, "axes.titlecolor": TEXT,
        "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
        "axes.labelsize": 9.5, "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
        "xtick.color": TEXT2, "ytick.color": TEXT2, "xtick.labelsize": 8.5, "ytick.labelsize": 8.5,
        "legend.frameon": False, "legend.fontsize": 9, "lines.linewidth": 2.0,
        "font.family": "DejaVu Sans", "text.color": TEXT,
        "savefig.dpi": 150, "savefig.bbox": "tight",
    })


def crank_angle_axis(ax, label=True):
    """x-axis in crank degrees since TDC, with TDC/BDC marked."""
    ax.set_xlim(0, 360)
    ax.set_xticks([0, 90, 180, 270, 360])
    if label:
        ax.set_xticklabels(["0°\nTDC", "90°", "180°\nBDC", "270°", "360°\nTDC"])
        ax.set_xlabel("Crank angle θ since TDC")
    else:
        ax.set_xticklabels([])
