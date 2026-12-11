"""
Geometry of the Bultaco 250 Pursang crank, connecting rod and piston.

All values were measured from the CAD model (STEP exports of the GrabCAD
assembly "2-Stroke Piston+Crankshaft" by Ken Schulze). See cad_properties.py
to re-measure them.

Coordinate frame (the SolidWorks assembly frame, shifted so the origin is on
the crank axis):
    origin O : on the crankshaft axis (assembly point x = 0, y = -177.70 mm)
    +z       : along the crankshaft, toward the side with the single main bearing
    +y       : up the cylinder (cylinder axis)
    +x       : completes the right-handed set
The crank turns CLOCKWISE when viewed from +z (angular velocity -omega k),
matching the SolidWorks Motion study. The crank angle theta is the angle the
crank has turned since top dead centre (TDC), so theta increases with time.
"""
import numpy as np

# ------------------------------------------------------------- geometry [m]
r = 0.030        # crank radius: crank-pin centre to crank axis (stroke 60 mm)
l = 0.116        # connecting rod, big-end centre to small-end centre
a_G = 0.051199   # rod centre of mass, measured from the big end along the rod
bore = 0.072     # piston diameter

# Assembly-frame height of the crank axis [mm], used to compare with SolidWorks
Y_CRANK_AXIS_MM = -177.70

# Crank angle at which the GrabCAD assembly was saved (before we moved it to
# TDC): the crank pin sits at x = -6.658 mm, i.e. 12.82 deg before TDC.
THETA_SAVED = -np.arcsin(6.6581 / 30.0)

# ------------------------------------------------------- operating point
rpm = 6000.0
omega = rpm * 2 * np.pi / 60     # crank speed magnitude [rad/s], constant

# Drawing-only dimensions [mm] (used by the animation)
FLYWHEEL_R = 46.0
CRANKPIN_R = 9.0
MAIN_SHAFT_R = 12.5
PISTON_BELOW_PIN = 28.4    # piston skirt bottom to wrist-pin centre
PISTON_ABOVE_PIN = 35.9    # wrist-pin centre to piston crown


def summary():
    rows = [
        ("crank radius r", f"{r*1e3:.1f} mm"),
        ("rod length l", f"{l*1e3:.1f} mm"),
        ("l / r", f"{l/r:.3f}"),
        ("rod G from big end", f"{a_G*1e3:.1f} mm"),
        ("bore x stroke", f"{bore*1e3:.0f} x {2*r*1e3:.0f} mm"),
        ("displacement", f"{np.pi/4*bore**2*2*r*1e6:.0f} cc"),
        ("crank speed", f"{rpm:.0f} rpm = {omega:.1f} rad/s"),
    ]
    w = max(len(a) for a, _ in rows)
    return "\n".join(f"{a:<{w}}  {b}" for a, b in rows)


if __name__ == "__main__":
    print(summary())
