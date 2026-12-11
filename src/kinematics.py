"""
Slider-crank kinematics for the Bultaco crank, rod and piston.

Points of interest (frame defined in engine_params.py):
    O  crank axis           - fixed
    A  crank-pin centre     - rotation about O
    G  rod centre of mass   - general plane motion
    B  wrist-pin centre     - translation along the cylinder axis (y)

Two independent derivations:
  * slider_crank()  - closed form, differentiating the loop-closure equation
  * vector_method() - rigid-body transport equations from class:
        v_B = v_A + w_AB x r_B/A
        a_B = a_A + alpha_AB x r_B/A + w_AB x (w_AB x r_B/A)
check_kinematics.py confirms they agree.

Sign conventions: the crank turns clockwise seen from +z, so its angular
velocity vector is -omega k. Rod angular velocity/acceleration are reported
as z-components (counter-clockwise positive), the same as SolidWorks reports.
"""
import numpy as np

import engine_params as P


def slider_crank(theta, omega=P.omega, r=P.r, l=P.l, a_G=P.a_G):
    """Closed-form kinematics at crank angle(s) theta [rad] (theta = omega t).

    Returns a dict. Vectors have shape (2, N) as [x, y]; units m, m/s, m/s^2.
    """
    theta = np.asarray(theta, dtype=float)
    s, c = np.sin(theta), np.cos(theta)

    # A: crank pin. Clockwise rotation moves +y toward +x.
    rA = np.array([r * s, r * c])
    vA = omega * np.array([r * c, -r * s])
    aA = -omega**2 * rA                         # constant speed: centripetal only

    # Loop closure: B stays on x = 0. The rod tilts by phi (counter-clockwise
    # from +y) with l sin(phi) = r sin(theta).
    phi = np.arcsin(r / l * s)
    sp, cp = np.sin(phi), np.cos(phi)
    phi_d = r * omega * c / (l * cp)
    phi_dd = (l * sp * phi_d**2 - r * omega**2 * s) / (l * cp)

    # B: wrist pin, y_B = r cos(theta) + l cos(phi)
    yB = r * c + l * cp
    vB = -r * omega * s - l * sp * phi_d
    aB = -r * omega**2 * c - l * cp * phi_d**2 - l * sp * phi_dd
    zero = np.zeros_like(theta)
    rB, vB_vec, aB_vec = (np.array([zero, q]) for q in (yB, vB, aB))

    # G: on AB, a distance a_G from A
    k = a_G / l
    rG = (1 - k) * rA + k * rB
    vG = (1 - k) * vA + k * vB_vec
    aG = (1 - k) * aA + k * aB_vec

    return dict(theta=theta, phi=phi, w_AB=phi_d, alpha_AB=phi_dd,
                rA=rA, vA=vA, aA=aA, rG=rG, vG=vG, aG=aG,
                rB=rB, vB=vB_vec, aB=aB_vec, yB=yB, vB_y=vB, aB_y=aB)


def vector_method(theta, omega=P.omega, r=P.r, l=P.l):
    """Kinematics at one crank angle using the transport equations from class.

    Returns (v_B, a_B, w_AB, alpha_AB); vectors are 3D, w and alpha are z-components.
    """
    k = np.array([0.0, 0.0, 1.0])
    w_crank = -omega * k                                   # clockwise about +z
    rA = r * np.array([np.sin(theta), np.cos(theta), 0.0])
    vA = np.cross(w_crank, rA)
    aA = np.cross(w_crank, np.cross(w_crank, rA))          # alpha_crank = 0

    # Position: B on the cylinder axis (x = 0) with |B - A| = l
    rB = np.array([0.0, rA[1] + np.sqrt(l**2 - rA[0]**2), 0.0])
    rBA = rB - rA

    # Velocity: v_B = v_A + w_AB k x r_B/A, and v_B,x = 0
    # (k x r_B/A)_x = -r_B/A,y  ->  0 = v_A,x - w_AB r_B/A,y
    w_AB = vA[0] / rBA[1]
    vB = vA + np.cross(w_AB * k, rBA)

    # Acceleration: a_B = a_A + alpha_AB k x r_B/A - w_AB^2 r_B/A, and a_B,x = 0
    alpha_AB = (aA[0] - w_AB**2 * rBA[0]) / rBA[1]
    aB = aA + np.cross(alpha_AB * k, rBA) + np.cross(w_AB * k, np.cross(w_AB * k, rBA))
    return vB, aB, w_AB, alpha_AB


def piston_approximations(theta, omega=P.omega, r=P.r, l=P.l):
    """Common approximations, for comparison with the exact piston motion."""
    theta = np.asarray(theta, dtype=float)
    return dict(
        y_sine=l + r * np.cos(theta),            # infinitely long rod: pure SHM
        v_sine=-r * omega * np.sin(theta),
        a_sine=-r * omega**2 * np.cos(theta),
        a_two_term=-r * omega**2 * (np.cos(theta) + r / l * np.cos(2 * theta)),
    )
