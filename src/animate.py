"""
Animated simulation of the crank, rod and piston at 6000 rpm.

Left: front view from +z (crank turns clockwise on screen) with the paths of
A, G and B, the reference frame at each point, and each point's velocity vector.
Right: piston position, velocity and acceleration with a marker that follows
the crank. One loop of the GIF is one crank revolution (10 ms of real time at
6000 rpm, slowed down so it can be watched).

Run:  python animate.py          -> results/slider_crank_6000rpm.gif
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Rectangle

import engine_params as P
import plot_style as S
from kinematics import slider_crank

OUT = Path(__file__).resolve().parent.parent / "results"
OUT.mkdir(exist_ok=True)
S.apply()

STEP_DEG = 4
FPS = 30
V_SCALE = 2.0                       # mm of arrow per m/s
FRAME_LEN = 13.0                    # mm, length of reference-frame axes

deg_all = np.linspace(0, 360, 721)
k_all = slider_crank(np.radians(deg_all))
frames = np.arange(0, 360, STEP_DEG)

fig = plt.figure(figsize=(10.2, 6.4))
gs = fig.add_gridspec(3, 2, width_ratios=[1.0, 1.25], hspace=0.35, wspace=0.18,
                      left=0.03, right=0.98, top=0.90, bottom=0.10)
ax = fig.add_subplot(gs[:, 0])
axp = [fig.add_subplot(gs[i, 1]) for i in range(3)]
fig.suptitle(f"Bultaco 250 slider-crank  ·  {P.rpm:.0f} rpm, crank turning clockwise",
             x=0.03, ha="left", fontsize=12.5, fontweight="bold", color=S.TEXT)

# ---------------------------------------------------------------- static scene
ax.set_aspect("equal")
ax.set_xlim(-112, 68)
ax.set_ylim(-52, 192)
ax.axis("off")
half_bore = P.bore * 500
for xw in (-half_bore - 1.2, half_bore + 1.2):          # cylinder walls
    ax.plot([xw, xw], [78, 188], color=S.METAL, lw=2.2, solid_capstyle="butt", zorder=1)
ax.plot(k_all["rA"][0] * 1e3, k_all["rA"][1] * 1e3, color=S.COLOR_A, lw=1, alpha=0.45, zorder=1)
ax.plot(k_all["rG"][0] * 1e3, k_all["rG"][1] * 1e3, color=S.COLOR_G, lw=1, alpha=0.45, zorder=1)
ax.plot([0, 0], [k_all["yB"].min() * 1e3, k_all["yB"].max() * 1e3], color=S.COLOR_B, lw=1,
        alpha=0.6, zorder=1)
ax.add_patch(Circle((0, 0), P.FLYWHEEL_R, fc=S.METAL_LIGHT, ec=S.METAL, lw=1, alpha=0.45, zorder=0))

# ---------------------------------------------------------------- moving parts
piston = Rectangle((-half_bore, 0), 2 * half_bore, P.PISTON_BELOW_PIN + P.PISTON_ABOVE_PIN,
                   fc=S.METAL_LIGHT, ec=S.METAL, lw=1.2, zorder=2)
ax.add_patch(piston)
crank_line, = ax.plot([], [], color=S.METAL, lw=2, ls=":", zorder=3)
web_mark, = ax.plot([], [], color=S.METAL, lw=1.4, zorder=1)        # shows the flywheel turning
rod, = ax.plot([], [], color=S.METAL, lw=7, solid_capstyle="round", zorder=3)
pin_patch = Circle((0, 0), P.CRANKPIN_R, fc="white", ec=S.METAL, lw=1.4, zorder=4)
ax.add_patch(pin_patch)
dots = {n: ax.plot([], [], "o", color=c, ms=8, mec="white", mew=1.8, zorder=7)[0]
        for n, c in (("O", S.COLOR_O), ("A", S.COLOR_A), ("G", S.COLOR_G), ("B", S.COLOR_B))}
labels = {n: ax.text(0, 0, n, fontsize=11, fontweight="bold", zorder=8) for n in "OAGB"}
vel = ax.quiver(np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3),
                color=[S.COLOR_A, S.COLOR_G, S.COLOR_B], angles="xy", scale_units="xy",
                scale=1 / V_SCALE, width=0.012, headwidth=3.2, headlength=4, zorder=6)
frame_q = ax.quiver(np.zeros(8), np.zeros(8), np.zeros(8), np.zeros(8),
                    color=[S.TEXT2] * 8, angles="xy", scale_units="xy", scale=1,
                    width=0.005, headwidth=4, headlength=4.5, zorder=5)
readout = ax.text(-110, 188, "", fontsize=8.5, family="DejaVu Sans Mono", va="top", color=S.TEXT, zorder=9)
ax.text(-110, -36, f"thick arrows: velocity\n(1 m/s = {V_SCALE:.0f} mm)\n\nthin arrows:\nreference frames",
        ha="left", va="top", fontsize=8, color=S.TEXT2)

# ---------------------------------------------------------------- right-hand plots
specs = [("y_B (mm)", k_all["yB"] * 1e3), ("v_B (m/s)", k_all["vB_y"]), ("a_B (km/s²)", k_all["aB_y"] / 1e3)]
markers = []
for i, (a, (lab, data)) in enumerate(zip(axp, specs)):
    a.plot(deg_all, data, color=S.COLOR_B)
    a.set_ylabel(lab)
    S.crank_angle_axis(a, label=(i == 2))
    a.axhline(0, color=S.TEXT2, lw=0.6) if i else None
    markers.append((a.axvline(0, color=S.TEXT2, lw=0.8, ls="--"),
                    a.plot([], [], "o", color=S.COLOR_B, ms=7, mec="white", mew=1.5, zorder=5)[0]))
axp[0].set_title("Wrist pin B (piston)", fontsize=10)


def unit(v):
    return v / np.linalg.norm(v)


def update(d):
    th = np.radians(d)
    k = slider_crank(th)
    O = np.zeros(2)
    A, G, B = (k[n].ravel() * 1e3 for n in ("rA", "rG", "rB"))
    piston.set_y(B[1] - P.PISTON_BELOW_PIN)
    crank_line.set_data([0, A[0]], [0, A[1]])
    opp = -unit(A) * (P.FLYWHEEL_R - 4)
    web_mark.set_data([0, opp[0]], [0, opp[1]])
    rod.set_data([A[0], B[0]], [A[1], B[1]])
    pin_patch.center = A
    for n, p in zip("OAGB", (O, A, G, B)):
        dots[n].set_data([p[0]], [p[1]])
    offs = {"O": (-11, -11), "A": (6, -12), "G": (-14, -3), "B": (-14, 4)}
    for n, p in zip("OAGB", (O, A, G, B)):
        labels[n].set_position((p[0] + offs[n][0], p[1] + offs[n][1]))

    vel.set_offsets(np.array([A, G, B]))
    V = np.array([k["vA"].ravel(), k["vG"].ravel(), k["vB"].ravel()])
    vel.set_UVC(V[:, 0], V[:, 1])

    er = unit(A)
    et = np.array([er[1], -er[0]])
    t_rod = unit(B - A)
    n_rod = np.array([-t_rod[1], t_rod[0]])
    ex, ey = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    base = np.array([O, O, A, A, G, G, B, B])
    dirs = np.array([ex, ey, er, et, n_rod, t_rod, ex, ey]) * FRAME_LEN
    frame_q.set_offsets(base)
    frame_q.set_UVC(dirs[:, 0], dirs[:, 1])

    readout.set_text(f"θ    {d:6.0f}°\n"
                     f"y_B  {k['yB'][()]*1e3:6.1f} mm\n"
                     f"v_B  {k['vB_y'][()]:6.2f} m/s\n"
                     f"a_B  {k['aB_y'][()]/1e3:6.2f} km/s²\n"
                     f"ω_AB {k['w_AB'][()]:6.1f} rad/s")
    for (vl, mk), (_, data) in zip(markers, specs):
        vl.set_xdata([d, d])
        mk.set_data([d], [np.interp(d, deg_all, data)])
    return []


if __name__ == "__main__":
    update(0)
    anim = FuncAnimation(fig, update, frames=frames, blit=False)
    path = OUT / f"slider_crank_{P.rpm:.0f}rpm.gif"
    anim.save(path, writer=PillowWriter(fps=FPS), dpi=80)
    update(60)
    fig.savefig(OUT / "06_animation_still.png", dpi=110)
    print(f"Saved {path}")
