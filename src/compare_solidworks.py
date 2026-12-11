"""
Validate the Python model against the SolidWorks Motion Analysis export.

The SolidWorks study ran the crank at 60 rpm (one revolution in 1 s, 361 frames,
1 degree per frame), clockwise seen from +z, starting at TDC. Motion is purely
kinematic, so every quantity scales with omega (velocity ~ omega, acceleration
~ omega^2): matching at 60 rpm validates the 6000 rpm results too.

SolidWorks reports velocity and acceleration as backward differences of the
sampled positions, so its velocity lags the exact value by half a frame and its
acceleration by one frame. The model is evaluated at those shifted times. The
first 3 frames are start-up artifacts of the solver and are left out of the
error statistics (they are still plotted).

Run:  python compare_solidworks.py
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import engine_params as P
import plot_style as S
from kinematics import slider_crank

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "solidworks"
OUT = ROOT / "results"
OUT.mkdir(exist_ok=True)
S.apply()

SW_RPM = 60.0
OMEGA_SW = SW_RPM * 2 * np.pi / 60.0
SKIP = 3


def load(name):
    """SolidWorks CSV: a plot-name line, a header line, then (time, value) rows."""
    return np.loadtxt(DATA / f"{name}.csv", delimiter=",", skiprows=2)


disp, vel, acc, angvel = (load(n) for n in
                          ("LinearDisplacement", "LinearVelocity", "LinearAcceleration", "AngularVelocity"))
t = disp[:, 0]
dt = t[1] - t[0]


def model(lag_frames):
    return slider_crank(OMEGA_SW * (t - lag_frames * dt), omega=OMEGA_SW)


# (title, unit, SolidWorks column, model values, lag used)
rows = [
    ("Wrist pin position y_B", "mm", disp[:, 1], model(0)["yB"] * 1e3 + P.Y_CRANK_AXIS_MM, 0),
    ("Wrist pin velocity v_B", "mm/s", vel[:, 1], model(0.5)["vB_y"] * 1e3, 0.5),
    ("Wrist pin acceleration a_B", "mm/s²", acc[:, 1], model(1)["aB_y"] * 1e3, 1),
    ("Rod angular velocity ω_AB", "deg/s", angvel[:, 1], np.degrees(model(0.5)["w_AB"]), 0.5),
]

lines = [
    "SolidWorks Motion Analysis vs Python model",
    f"Study: {SW_RPM:.0f} rpm, clockwise about +z, {len(t)} frames, dt = {dt:.6f} s (1 deg per frame)",
    f"Errors exclude the first {SKIP} start-up frames. Model shifted by the lag shown.",
    "",
    f"{'Quantity':<36}{'lag (frames)':>13}{'SW range':>12}{'max |error|':>13}{'error/range':>13}",
]
for title, unit, sw, mod, lag in rows:
    err = np.abs(sw[SKIP:] - mod[SKIP:])
    rng = np.ptp(sw[SKIP:])
    lines.append(f"{title + ' (' + unit + ')':<36}{lag:>13}{rng:>12.3f}{err.max():>13.4f}{err.max() / rng:>13.1e}")

stroke = disp[:, 1].max() - disp[:, 1].min()
lines += ["", f"Stroke from SolidWorks: {stroke:.4f} mm (model {2 * P.r * 1e3:.4f} mm)",
          f"TDC position: {disp[:, 1].max():.4f} mm, BDC position: {disp[:, 1].min():.4f} mm (assembly frame)",
          "",
          "Scaling to 6000 rpm (factor 100 in speed, 10,000 in acceleration):",
          f"  SW a_B at t = 0 (TDC)  {acc[0, 1]:.2f} mm/s^2  ->  {acc[0, 1] * 1e4 / 1e3:,.0f} m/s^2   "
          f"(model {slider_crank(0.0)['aB_y']:,.0f} m/s^2)"]
report = "\n".join(lines)
(OUT / "solidworks_comparison.txt").write_text(report + "\n")
print(report)

# ---------------------------------------------------------------- figure
deg = np.degrees(OMEGA_SW * t)
fig, axs = plt.subplots(2, 2, figsize=(10, 6.8), sharex=True)
fig.suptitle(f"SolidWorks Motion Analysis (dots) vs Python model (line)  ·  {SW_RPM:.0f} rpm",
             x=0.02, ha="left", fontsize=12, fontweight="bold", color=S.TEXT)
colors = [S.COLOR_B, S.COLOR_B, S.COLOR_B, S.COLOR_G]
for ax, (title, unit, sw, mod, lag), col in zip(axs.ravel(), rows, colors):
    ax.plot(deg, mod, color=col, lw=2, label="Python model", zorder=2)
    ax.plot(deg[::8], sw[::8], "o", ms=4.5, mfc="white", mec=S.TEXT, mew=1, label="SolidWorks", zorder=3)
    err = np.abs(sw[SKIP:] - mod[SKIP:]).max()
    ax.set_title(title, fontsize=10)
    ax.set_ylabel(unit)
    ax.text(1.0, 1.035, f"max error {err:.3g} {unit}", transform=ax.transAxes, ha="right",
            va="bottom", fontsize=8.5, color=S.TEXT2)
for ax in axs[1]:
    S.crank_angle_axis(ax)
handles, labels = axs[0, 0].get_legend_handles_labels()
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.legend(handles, labels, loc="upper center", ncol=2, bbox_to_anchor=(0.5, 0.955))
fig.savefig(OUT / "05_solidworks_validation.png")
plt.close(fig)
print(f"\nSaved {OUT / '05_solidworks_validation.png'}")
