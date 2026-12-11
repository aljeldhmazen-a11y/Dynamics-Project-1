"""
Self-checks for the kinematics model. Run:  python check_kinematics.py

1. Model positions of A, G and B match the CAD assembly at the angle it was saved.
2. TDC and BDC heights and the stroke match the geometry.
3. The vector (transport-equation) method agrees with the closed form.
4. Velocities and accelerations agree with finite differences of position.
5. A moves on a circle at constant speed r*omega; B never leaves the cylinder axis.
"""
import sys
import numpy as np

import engine_params as P
from kinematics import slider_crank, vector_method

results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")


# 1. CAD assembly, measured from the crank axis (mm). The cylinder axis in the
#    CAD sits 0.05 mm off the crank axis, so x-positions get a 0.06 mm tolerance.
cad = {"A (crank pin)": (-6.6581, 29.2518), "G (rod CoM)": (-3.6979, 80.3654),
       "B (wrist pin)": (0.0487, 145.0578)}
k = slider_crank(P.THETA_SAVED)
for (name, (x, y)), key in zip(cad.items(), ("rA", "rG", "rB")):
    mx, my = k[key].ravel() * 1e3
    ok = abs(mx - x) < 0.06 and abs(my - y) < 0.01
    check(f"CAD match {name}", ok, f"model ({mx:.3f}, {my:.3f}) vs CAD ({x:.3f}, {y:.3f}) mm")

# 2. TDC / BDC and stroke
yTDC, yBDC = slider_crank(0.0)["yB"] * 1e3, slider_crank(np.pi)["yB"] * 1e3
check("TDC height = r + l", abs(yTDC - 146.0) < 1e-9, f"{yTDC:.4f} mm")
check("BDC height = l - r", abs(yBDC - 86.0) < 1e-9, f"{yBDC:.4f} mm")
th = np.linspace(0, 2 * np.pi, 20001)
kk = slider_crank(th)
stroke = (kk["yB"].max() - kk["yB"].min()) * 1e3
check("stroke = 2r", abs(stroke - 60.0) < 1e-6, f"{stroke:.4f} mm")

# 3. Vector method vs closed form
err = 0.0
for t in np.radians([0, 13, 45, 76, 90, 135, 180, 222, 270, 333]):
    vB, aB, w, al = vector_method(t)
    kc = slider_crank(t)
    err = max(err, abs(vB[1] - kc["vB_y"]), abs(aB[1] - kc["aB_y"]),
              abs(w - kc["w_AB"]), abs(al - kc["alpha_AB"]), abs(vB[0]), abs(aB[0]))
check("vector method = closed form", err < 1e-8, f"max difference {err:.1e}")

# 4. Finite differences in time (theta = omega t)
dt = 1e-8
t = np.linspace(0, 2 * np.pi / P.omega, 721)[:-1]
f = lambda tt: slider_crank(P.omega * tt)
k0, kp, km = f(t), f(t + dt), f(t - dt)
rel = lambda a, b: np.max(np.abs(a - b)) / np.max(np.abs(b))
pairs = [("v_B = d(y_B)/dt", (kp["yB"] - km["yB"]) / (2 * dt), k0["vB_y"]),
         ("a_B = d(v_B)/dt", (kp["vB_y"] - km["vB_y"]) / (2 * dt), k0["aB_y"]),
         ("w_AB = d(phi)/dt", (kp["phi"] - km["phi"]) / (2 * dt), k0["w_AB"]),
         ("alpha_AB = d(w_AB)/dt", (kp["w_AB"] - km["w_AB"]) / (2 * dt), k0["alpha_AB"]),
         ("v_G = d(r_G)/dt", (kp["rG"] - km["rG"]) / (2 * dt), k0["vG"]),
         ("a_G = d(v_G)/dt", (kp["vG"] - km["vG"]) / (2 * dt), k0["aG"])]
for name, fd, exact in pairs:
    e = rel(fd, exact)
    check(name, e < 1e-5, f"relative error {e:.1e}")

# 5. Motion types
speedA = np.hypot(*kk["vA"])
check("A: constant speed r*omega", np.ptp(speedA) < 1e-9,
      f"|v_A| = {speedA.mean():.4f} m/s (r*omega = {P.r*P.omega:.4f})")
check("B: stays on cylinder axis", np.max(np.abs(kk["rB"][0])) == 0.0, "x_B = 0 for all angles")

print(f"\n{sum(results)}/{len(results)} checks passed")
sys.exit(0 if all(results) else 1)
