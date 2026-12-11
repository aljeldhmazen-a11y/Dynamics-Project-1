"""
Generate the results figures and CSV.  Run:  python make_plots.py
Outputs go to ../results/.
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

import engine_params as P
import plot_style as S
from kinematics import slider_crank, piston_approximations

OUT = Path(__file__).resolve().parent.parent / "results"
OUT.mkdir(exist_ok=True)
S.apply()

deg = np.linspace(0, 360, 3601)
th = np.radians(deg)
k = slider_crank(th)
approx = piston_approximations(th)
subtitle = f"{P.rpm:.0f} rpm, r = {P.r*1e3:.0f} mm, l = {P.l*1e3:.0f} mm"


def dot(ax, x, y, color):
    ax.plot(x, y, "o", color=color, ms=6, mec="white", mew=1.5, zorder=5)


# ------------------------------------------------- 1. piston (point B)
fig, axs = plt.subplots(3, 1, figsize=(8, 8.2), sharex=True)
fig.suptitle(f"Wrist pin B (piston motion)  ·  {subtitle}", x=0.02, ha="left",
             fontsize=12, fontweight="bold", color=S.TEXT)

ax = axs[0]
ax.plot(deg, k["yB"] * 1e3, color=S.COLOR_B, label="Exact (rod l = 116 mm)")
ax.plot(deg, approx["y_sine"] * 1e3, color=S.REF, ls="--", lw=1.5, label="Infinitely long rod (pure sine)")
ax.set_ylabel("Height above crank axis y_B (mm)")
ax.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.22))

ax = axs[1]
ax.plot(deg, k["vB_y"], color=S.COLOR_B)
ax.plot(deg, approx["v_sine"], color=S.REF, ls="--", lw=1.5)
i = np.argmin(k["vB_y"])
dot(ax, deg[i], k["vB_y"][i], S.COLOR_B)
ax.annotate(f"peak {abs(k['vB_y'][i]):.2f} m/s at {deg[i]:.1f}°\n(not 90°: the rod's tilt shifts it)",
            (deg[i], k["vB_y"][i]), xytext=(14, 9), fontsize=8.5,
            arrowprops=dict(arrowstyle="-", color=S.TEXT2, lw=0.8))
ax.set_ylabel("Velocity v_B (m/s)")

ax = axs[2]
ax.plot(deg, k["aB_y"] / 1e3, color=S.COLOR_B)
ax.plot(deg, approx["a_sine"] / 1e3, color=S.REF, ls="--", lw=1.5)
for d in (0, 180):
    dot(ax, d, k["aB_y"][int(d * 10)] / 1e3, S.COLOR_B)
ax.text(10, k["aB_y"][0] / 1e3 - 0.2, f"TDC: −{abs(k['aB_y'][0]):,.0f} m/s² = −rω²(1 + r/l)", fontsize=8.5, va="top")
ax.text(180, 13.0, f"BDC: +{k['aB_y'][1800]:,.0f} m/s² = rω²(1 − r/l)", fontsize=8.5, ha="center")
ax.set_ylim(-17, 15.5)
ax.set_ylabel("Acceleration a_B (km/s²)")
S.crank_angle_axis(ax)
fig.tight_layout()
fig.savefig(OUT / "01_piston_kinematics.png")
plt.close(fig)

# ------------------------------------------------- 2. connecting rod
fig, axs = plt.subplots(3, 1, figsize=(8, 7.6), sharex=True)
fig.suptitle(f"Connecting rod (general plane motion)  ·  {subtitle}", x=0.02, ha="left",
             fontsize=12, fontweight="bold", color=S.TEXT)
axs[0].plot(deg, np.degrees(k["phi"]), color=S.COLOR_G)
axs[0].set_ylabel("Rod tilt φ (°)")
axs[0].set_ylim(-18, 21)
axs[0].text(90, 16.6, f"max {np.degrees(k['phi']).max():.1f}° = asin(r/l) at θ = 90°", fontsize=8.5, ha="center")
axs[1].plot(deg, k["w_AB"], color=S.COLOR_G)
axs[1].set_ylabel("Angular velocity ω_AB (rad/s)")
axs[1].text(4, k["w_AB"][0] + 8, f"±{k['w_AB'][0]:.1f} rad/s = ±rω/l at TDC and BDC", fontsize=8.5)
axs[1].set_ylim(-190, 200)
axs[2].plot(deg, k["alpha_AB"] / 1e3, color=S.COLOR_G)
axs[2].set_ylabel("Angular accel. α_AB (krad/s²)")
for ax in axs:
    ax.axhline(0, color=S.TEXT2, lw=0.8)
S.crank_angle_axis(axs[2])
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.text(0.02, 0.01, "Counter-clockwise positive (z-component). The crank itself turns clockwise at a constant "
         f"{P.omega:.1f} rad/s.", fontsize=8.5, color=S.TEXT2)
fig.savefig(OUT / "02_connecting_rod.png")
plt.close(fig)

# ------------------------------------------------- 3. paths of the points + frames
snap = np.radians(230)
ks = slider_crank(snap)
fig, ax = plt.subplots(figsize=(6.2, 8.6))
ax.set_title(f"Paths of the points of interest\nfront view from +z, mechanism shown at θ = {np.degrees(snap):.0f}°", pad=12)
O = np.zeros(2)
A, G, B = (ks[n].ravel() * 1e3 for n in ("rA", "rG", "rB"))
ax.add_patch(Circle(O, P.FLYWHEEL_R, fc=S.METAL_LIGHT, ec=S.METAL, lw=1, alpha=0.35, zorder=1))
ax.add_patch(Rectangle((-P.bore * 500, B[1] - P.PISTON_BELOW_PIN), P.bore * 1e3,
                       P.PISTON_BELOW_PIN + P.PISTON_ABOVE_PIN, fc=S.METAL_LIGHT, ec=S.METAL,
                       lw=1, alpha=0.5, zorder=1))
ax.plot(k["rA"][0] * 1e3, k["rA"][1] * 1e3, color=S.COLOR_A, label="A  crank pin: circle (rotation)")
ax.plot(k["rG"][0] * 1e3, k["rG"][1] * 1e3, color=S.COLOR_G, label="G  rod centre of mass: oval (general plane motion)")
ax.plot(k["rB"][0] * 1e3, k["rB"][1] * 1e3, color=S.COLOR_B, lw=6, alpha=0.4, solid_capstyle="round",
        label="B  wrist pin: straight line (translation)")
ax.plot([A[0], B[0]], [A[1], B[1]], color=S.METAL, lw=6, solid_capstyle="round", zorder=2)
ax.plot([O[0], A[0]], [O[1], A[1]], color=S.METAL, lw=2, ls=":", zorder=2)
for p, col in ((O, S.COLOR_O), (A, S.COLOR_A), (G, S.COLOR_G), (B, S.COLOR_B)):
    ax.plot(*p, "o", color=col, ms=9, mec="white", mew=2, zorder=6)


def frame(p, e1, e2, labels, color, L=22, offsets=((0, 0), (0, 0))):
    for e, lab, off in zip((e1, e2), labels, offsets):
        ax.annotate("", p + L * e, p, arrowprops=dict(arrowstyle="-|>", color=color, lw=1.6), zorder=7)
        q = p + (L + 7) * e + np.array(off)
        ax.text(*q, lab, fontsize=9, ha="center", va="center", color=S.TEXT, zorder=7,
                bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.8))


ex, ey = np.array([1.0, 0]), np.array([0, 1.0])
er = A / np.linalg.norm(A)
et = np.array([er[1], -er[0]])           # direction of motion (clockwise)
t_rod = (B - A) / np.linalg.norm(B - A)
n_rod = np.array([-t_rod[1], t_rod[0]])
frame(O, ex, ey, ("X", "Y"), S.COLOR_O)
frame(A, er, et, ("e_r", "e_θ"), S.COLOR_A)
frame(G, n_rod, t_rod, ("e_n", "e_t"), S.COLOR_G, offsets=((0, 0), (-8, 0)))
frame(B, ex, ey, ("x_B", "y_B"), S.COLOR_B, offsets=((0, 0), (9, -4)))
for p, lab, off in ((O, "O", (4, -13)), (A, "A", (4, -12)), (G, "G", (5, -11)), (B, "B", (-15, 3))):
    ax.text(p[0] + off[0], p[1] + off[1], lab, fontsize=12, fontweight="bold", zorder=8)
arc = np.linspace(np.pi / 2, np.pi / 2 - snap, 60)          # clockwise from +Y to OA
ax.plot(11 * np.cos(arc), 11 * np.sin(arc), color=S.TEXT2, lw=1.2, zorder=4)
mid = np.pi / 2 - snap / 2
ax.text(16 * np.cos(mid), 16 * np.sin(mid), "θ", fontsize=11, ha="center", va="center", zorder=8)
ax.set_aspect("equal")
ax.set_xlim(-70, 70)
ax.set_ylim(-55, 200)
ax.set_xlabel("x (mm)")
ax.set_ylabel("y (mm), from the crank axis")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), fontsize=8.5)
fig.tight_layout()
fig.savefig(OUT / "03_point_paths.png")
plt.close(fig)

# ------------------------------------------------- 4. speed and acceleration of A, G, B
fig, axs = plt.subplots(2, 1, figsize=(8, 6.4), sharex=True)
fig.suptitle(f"Speed and acceleration magnitude of each point  ·  {P.rpm:.0f} rpm", x=0.02,
             ha="left", fontsize=12, fontweight="bold", color=S.TEXT)
series = [("A  crank pin", "vA", "aA", S.COLOR_A), ("G  rod centre of mass", "vG", "aG", S.COLOR_G),
          ("B  wrist pin", "vB", "aB", S.COLOR_B)]
for name, v, a, col in series:
    axs[0].plot(deg, np.hypot(*k[v]), color=col, label=name)
    axs[1].plot(deg, np.hypot(*k[a]) / 1e3, color=col, label=name)
axs[0].set_ylabel("Speed |v| (m/s)")
axs[0].set_ylim(0, 23)
axs[0].legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.2))
axs[1].set_ylabel("Acceleration |a| (km/s²)")
axs[1].set_ylim(0, 16.5)
S.crank_angle_axis(axs[1])
fig.tight_layout(rect=(0, 0.06, 1, 1))
fig.text(0.02, 0.012, f"A moves at a constant {P.r*P.omega:.2f} m/s with a constant {P.r*P.omega**2:,.0f} m/s² "
         "(pure centripetal). B stops at TDC and BDC and peaks at\n"
         f"{abs(k['vB_y']).max():.2f} m/s; its acceleration is largest at TDC. G's motion is a blend of the two.",
         fontsize=8.5, color=S.TEXT2, ha="left", va="bottom")
fig.savefig(OUT / "04_speed_acceleration.png")
plt.close(fig)

# ------------------------------------------------- CSV export (1-degree steps)
cols = {
    "theta_deg": deg,
    "xA_mm": k["rA"][0] * 1e3, "yA_mm": k["rA"][1] * 1e3,
    "vAx_m_s": k["vA"][0], "vAy_m_s": k["vA"][1], "aAx_m_s2": k["aA"][0], "aAy_m_s2": k["aA"][1],
    "xG_mm": k["rG"][0] * 1e3, "yG_mm": k["rG"][1] * 1e3,
    "vGx_m_s": k["vG"][0], "vGy_m_s": k["vG"][1], "aGx_m_s2": k["aG"][0], "aGy_m_s2": k["aG"][1],
    "yB_mm": k["yB"] * 1e3, "vB_m_s": k["vB_y"], "aB_m_s2": k["aB_y"],
    "phi_deg": np.degrees(k["phi"]), "w_AB_rad_s": k["w_AB"], "alpha_AB_rad_s2": k["alpha_AB"],
}
step = slice(None, None, 10)
np.savetxt(OUT / "kinematics_6000rpm.csv",
           np.column_stack([v[step] + 0.0 for v in cols.values()]),
           delimiter=",", header=",".join(cols), comments="", fmt="%.6g")
print(f"Saved figures and CSV to {OUT}")
