"""
Measure the geometry used in engine_params.py directly from the STEP files.

Optional: needs the OpenCascade bindings (pip install cadquery-ocp). The rest
of the project only needs numpy and matplotlib.

Run:  python cad_properties.py
"""
from pathlib import Path

import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

STEP = Path(__file__).resolve().parent.parent / "cad" / "step"


def load(name):
    reader = STEPControl_Reader()
    reader.ReadFile(str(STEP / name))
    reader.TransferRoots()
    return reader.OneShape()


def volume_centroid(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    c = g.CentreOfMass()
    return g.Mass(), np.array([c.X(), c.Y(), c.Z()])


def cylinders(shape):
    """Distinct cylindrical faces: (radius, axis direction, a point on the axis)."""
    found = {}
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        s = BRepAdaptor_Surface(TopoDS.Face(ex.Current()))
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder()
            p, d = c.Axis().Location(), c.Axis().Direction()
            p, d = np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()])
            p = p - p.dot(d) * d                       # foot of the axis nearest the origin
            key = (round(c.Radius(), 3), *np.round(p, 2))
            found[key] = (c.Radius(), d, p)
        ex.Next()
    return list(found.values())


def axis(cyls, radius, tol=1e-3):
    """(direction, point) of the first cylinder axis with this radius."""
    return next((d, p) for r, d, p in cyls if abs(r - radius) < tol)


def axis_distance(ax1, ax2):
    """Distance between two parallel axes."""
    d, dp = ax1[0], ax2[1] - ax1[1]
    return np.linalg.norm(dp - dp.dot(d) * d)


def solids(shape):
    out = []
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    while ex.More():
        out.append(volume_centroid(ex.Current()))
        ex.Next()
    return out


print("Crankshaft (BT_Crankshaft.step)")
crank = load("BT_Crankshaft.step")
cyl = cylinders(crank)
r = axis_distance(axis(cyl, 12.5), axis(cyl, 9.0))
print(f"  crank-pin radius 9.0 mm, main shaft radius 12.5 mm")
print(f"  crank throw r = {r:.3f} mm  ->  stroke {2 * r:.2f} mm")

print("\nConnecting rod (BT_Con-Rod-116.step)")
rod = load("BT_Con-Rod-116.step")
cyl = cylinders(rod)
big, small = axis(cyl, 12.0), axis(cyl, 9.0)
l = axis_distance(big, small)
V, G = volume_centroid(rod)
d = big[0]
u = (small[1] - big[1]) - (small[1] - big[1]).dot(d) * d      # big end -> small end, normal to the axes
u /= np.linalg.norm(u)
rel = (G - big[1]) - (G - big[1]).dot(d) * d
aG = rel.dot(u)
off = np.linalg.norm(rel - aG * u)
print(f"  big-end bore 24 mm, small-end bore 18 mm")
print(f"  centre-to-centre l = {l:.3f} mm,  l/r = {l / r:.3f}")
print(f"  centre of mass {aG:.3f} mm from the big end along the rod "
      f"(off the line by {off:.3f} mm), a_G/l = {aG / l:.4f}")

print("\nPiston (KT_72_Piston.step) and wrist pin (rist_pin.step)")
piston = load("KT_72_Piston.step")
radii = sorted({round(rr, 3) for rr, _, _ in cylinders(piston)}, reverse=True)
print(f"  largest cylindrical radius {radii[0]:.2f} mm -> bore {2 * radii[0]:.1f} mm")
cyl_p = cylinders(piston)
bore_axis = max(cyl_p, key=lambda c: c[0])[1]
pin_bore = max(rr for rr, d, _ in cyl_p if abs(d.dot(bore_axis)) < 1e-6)      # largest hole across the piston
print(f"  wrist-pin hole in the piston {2 * pin_bore:.2f} mm "
      "(the pin is 18 mm: the piston was scaled from another model, see README)")
radii = sorted({round(rr, 3) for rr, _, _ in cylinders(load("rist_pin.step"))}, reverse=True)
print(f"  wrist pin outer diameter {2 * radii[0]:.1f} mm, inner {2 * radii[-1]:.1f} mm")
print(f"  displacement {np.pi / 4 * 72**2 * 2 * r / 1000:.0f} cc")

print("\nAssembly as saved (BT-Crankshaft_Asm.step), relative to the crank axis")
asm = solids(load("BT-Crankshaft_Asm.step"))
bearings = [c for v, c in asm if abs(c[0]) < 1e-3 and abs(c[2]) > 20]
O = np.array([0.0, np.mean([c[1] for c in bearings]), 0.0])
pick = lambda vol: min(asm, key=lambda vc: abs(vc[0] - vol))[1] - O
A, Gr, B = pick(11946), pick(27140), pick(7852)            # crank pin, rod, wrist pin by volume
print(f"  crank axis at assembly y = {O[1]:.2f} mm")
for name, p in (("A crank pin", A), ("G rod CoM ", Gr), ("B wrist pin", B)):
    print(f"  {name}: x = {p[0]:8.4f}  y = {p[1]:9.4f} mm")
theta = np.degrees(np.arctan2(A[0], A[1]))
print(f"  saved crank angle: {theta:.2f} deg from TDC")
print(f"  cylinder axis offset from crank axis: {B[0]:.3f} mm")
