# Bultaco 250 Pursang Slider-Crank: Kinematics of a Two-Stroke Single

**Mazen Al Jeldh** · Course: Dynamics · Final Project

![Animated simulation at 6000 rpm](results/slider_crank_6000rpm.gif)

*One crank revolution at 6000 rpm (10 ms of real time, slowed down). Thick arrows are the velocities of points A, G and B; thin arrows are the reference frames at O, A, G and B.*

This project takes the crankshaft, connecting rod and piston of a 1975 Bultaco 250 Pursang two-stroke motocross engine, measures the mechanism from a CAD model, and derives the position, velocity and acceleration of four points on it at 6000 rpm. The Python model is checked against a SolidWorks Motion Analysis study of the same assembly and agrees to within 0.02 %.

---

## Contents
1. [The system](#1-the-system)
2. [CAD model](#2-cad-model)
3. [Points of interest and frames](#3-points-of-interest-and-frames)
4. [Derivation](#4-derivation)
5. [Results at 6000 rpm](#5-results-at-6000-rpm)
6. [Simulation](#6-simulation)
7. [Validation](#7-validation)
8. [Repository structure](#8-repository-structure)
9. [How to run](#9-how-to-run)
10. [Assumptions and limitations](#10-assumptions-and-limitations)
11. [References](#11-references)
12. [AI acknowledgment](#12-ai-acknowledgment)

---

## 1. The system

A single-cylinder engine is a slider-crank mechanism with three moving rigid bodies:

| Body | Motion | Joint to the next body |
|---|---|---|
| Crankshaft (two flywheel halves and the crank pin) | rotation about a fixed axis (the crank axis, z) | revolute at the crank pin |
| Connecting rod | general plane motion | revolute at the wrist pin |
| Piston and wrist pin | translation along the cylinder axis (y) | prismatic (piston in the cylinder) |

The crankshaft also turns in the main bearings (a revolute joint to the ground).

**Degrees of freedom.** Each planar rigid body has 3 DOF, so the three moving bodies have 9. Each of the four joints (main bearing, crank pin, wrist pin, piston in cylinder) removes 2, which leaves

```math
\text{DOF} = 3(3) - 4(2) = 1
```

The one coordinate is the crank angle θ. Every position, velocity and acceleration in the mechanism follows from θ and its rate ω. All the constraints are holonomic (they relate positions only).

**Scope.** This project covers the motion only (kinematics): positions, velocities, accelerations, and the rod's angular velocity and angular acceleration. Forces and torques are not computed.

**Operating point.** The crank turns at a constant **6000 rpm (ω = 628.3 rad/s)**, so one revolution takes 10 ms. The motion is one rotation about one axis (the crank axis), which drives everything else.

**Why this system.** I'm interested in engines and would like to work in the automotive industry, so I wanted a project built around a real engine mechanism. A single-cylinder two-stroke is about the simplest engine there is, and that makes it a good place to start. The crank, rod and piston turn the fuel's push on the piston into rotation of the crankshaft, and every piston engine works the same way. It also fits this course well: one 1-DOF mechanism shows all three kinds of planar rigid-body motion from class (fixed-axis rotation, general plane motion and translation). The piston's motion is not a simple sine wave, so the results show things a basic model would miss.

## 2. CAD model

![CAD assembly rendered from the STEP files](cad/images/assembly_render.png)

**Source:** [2-Stroke Piston+Crankshaft](https://grabcad.com/library/2-stroke-piston+crankshaft) by Ken Schulze on GrabCAD (uploaded July 29, 2011), described as the piston and crankshaft of the 1975 Bultaco 250cc Pursang motocross bike. All credit for the model goes to the author.

The native SolidWorks assembly opens with its mates working and moves as a 1-DOF mechanism. I added the Motion Analysis study used for validation (section 7). Files:

| Folder | Contents |
|---|---|
| [`cad/solidworks/`](cad/solidworks/) | native SolidWorks parts and assembly with the motion study (Pack and Go) |
| [`cad/step/`](cad/step/) | STEP exports of every part and the assembly, used to measure the geometry |
| [`cad/images/`](cad/images/) | image of the assembly |

**Measured geometry.** I measured the dimensions directly from the STEP files with OpenCascade ([`src/cad_properties.py`](src/cad_properties.py)) rather than taking them from the GrabCAD description:

| Quantity | Value | How it was measured |
|---|---|---|
| Crank radius r (crank pin to crank axis) | 30.0 mm | distance between the main-shaft and crank-pin cylinder axes |
| Stroke 2r | 60.0 mm | |
| Bore | 72.0 mm | piston outer diameter |
| Connecting rod length l (centre to centre) | 116.0 mm | distance between the big-end and small-end bore axes |
| Ratio l / r | 3.867 | |
| Rod centre of mass from the big end, a_G | 51.2 mm (a_G / l = 0.441) | volume centroid of the rod, which lies on the line between the bores |
| Displacement | 244 cc | π/4 · bore² · stroke |

**Things I found in the model and how I handled them:**
- **Stroke.** The GrabCAD description says 72 × 65 mm, but the crank in the CAD has a 60 mm stroke. 72 × 60 mm (244 cc) is the published bore and stroke of the Bultaco 250 Pursang [4, 5], so the CAD is right and the description is not. I used the CAD value.
- **Piston.** The author notes in the GrabCAD comments that the piston is a "dumb solid" scaled to fit the bore, so its wrist-pin hole is 19.33 mm while the pin is 18 mm. This does not affect the kinematics, which depend only on where the pin centre is.
- **Big-end bearing.** The rod's big-end bore is 24 mm and the crank pin is 18 mm; the needle bearing between them is not modeled. Only the pin centre matters for the kinematics.
- **Small offset.** The cylinder axis sits 0.05 mm off the crank axis in the CAD. I treated it as zero (an in-line slider-crank).
- **Saved position.** The assembly was saved 12.82° before top dead centre (TDC). The first self-check in section 7 uses this position.

## 3. Points of interest and frames

![Paths of the points and their frames](results/03_point_paths.png)

| Point | Where it is | Frame | Kind of motion | Why I chose it |
|---|---|---|---|---|
| **O** | on the crank axis | inertial frame **XYZ**: origin on the crank axis, Y up the cylinder, Z along the crankshaft | fixed | The reference for every other point, and the axis the input rotation happens about. |
| **A** | centre of the crank pin (the rod's big end) | rotating frame **e_r, e_θ** attached to the crankshaft, e_r pointing from O to A | rotation about a fixed axis | This is where the input motion enters the rod. It moves on a circle at constant speed, so it only has centripetal acceleration: the simplest case, and a check on the rest. |
| **G** | centre of mass of the connecting rod, 51.2 mm from A | body-fixed frame **e_t, e_n** on the rod, e_t pointing from A to B | general plane motion | The most complex motion in the mechanism: it combines A's rotation with B's translation. The centre of mass is also the point where Newton's second law would be applied if forces were added later. |
| **B** | centre of the wrist pin (the rod's small end) | translating frame **x_B, y_B**, parallel to XY, moving with the piston | translation along a straight line | This is the output of the mechanism: the piston's position, speed and acceleration. Its peak acceleration is what loads the piston and rod. |

I chose these four points because together they cover every type of planar rigid-body motion from class, and they connect in a chain: O to A is a rotation, A to B is the rod, and B is held on the cylinder axis. That chain is exactly what the relative-velocity and relative-acceleration equations need, so solving for A, then B, then G follows the same steps used in class. Each point also sits at a joint or a mass centre, so the results describe something physical: the crank pin, the wrist pin (piston), and the rod's centre of mass.

## 4. Derivation

**Coordinates and sign convention.** Origin at O, Y up the cylinder, Z along the crankshaft (right-handed). Seen from +Z, the crank turns **clockwise** at constant speed, so its angular velocity is $\boldsymbol{\omega}_{OA} = -\omega\,\mathbf{k}$. The crank angle θ = ωt is measured from TDC in the direction of rotation. Rod angular velocity and angular acceleration are reported as z-components (counter-clockwise positive), the same as SolidWorks reports them.

**Position (loop closure).** The crank pin moves on a circle:

```math
\mathbf{r}_A = r\,(\sin\theta,\ \cos\theta)
```

B must stay on the cylinder axis (x = 0) and be a distance l from A. With φ the rod's angle from the cylinder axis (counter-clockwise positive),

```math
l\sin\phi = r\sin\theta
\qquad\Rightarrow\qquad
y_B = r\cos\theta + l\cos\phi = r\cos\theta + \sqrt{l^2 - r^2\sin^2\theta}
```

G lies on the rod a distance a_G from A:

```math
\mathbf{r}_G = \mathbf{r}_A + \frac{a_G}{l}\left(\mathbf{r}_B - \mathbf{r}_A\right)
```

**Velocity (relative velocity on the rod).** For the crank, $\mathbf{v}_A = \boldsymbol{\omega}_{OA}\times\mathbf{r}_A = r\omega(\cos\theta,\ -\sin\theta)$. For the rod,

```math
\mathbf{v}_B = \mathbf{v}_A + \omega_{AB}\,\mathbf{k}\times\mathbf{r}_{B/A},
\qquad \mathbf{r}_{B/A} = (-r\sin\theta,\ l\cos\phi)
```

B cannot move sideways, so the x-component is zero. That gives the rod's angular velocity, and the y-component gives the piston speed:

```math
\omega_{AB} = \dot\phi = \frac{r\,\omega\cos\theta}{l\cos\phi},
\qquad
v_B = -r\omega\sin\theta - l\sin\phi\;\omega_{AB}
```

**Acceleration (relative acceleration on the rod).** The crank speed is constant, so A has only centripetal acceleration, $\mathbf{a}_A = -\omega^2\mathbf{r}_A$. For the rod,

```math
\mathbf{a}_B = \mathbf{a}_A + \alpha_{AB}\,\mathbf{k}\times\mathbf{r}_{B/A} - \omega_{AB}^2\,\mathbf{r}_{B/A}
```

Setting the x-component to zero and reading off the y-component:

```math
\alpha_{AB} = \frac{l\sin\phi\;\omega_{AB}^2 - r\omega^2\sin\theta}{l\cos\phi},
\qquad
a_B = -r\omega^2\cos\theta - l\cos\phi\;\omega_{AB}^2 - l\sin\phi\;\alpha_{AB}
```

The same equations with $\mathbf{r}_{G/A}$ in place of $\mathbf{r}_{B/A}$ give $\mathbf{v}_G$ and $\mathbf{a}_G$. Because G is on the line AB, this reduces to $\mathbf{v}_G = (1-\kappa)\mathbf{v}_A + \kappa\mathbf{v}_B$ and $\mathbf{a}_G = (1-\kappa)\mathbf{a}_A + \kappa\mathbf{a}_B$ with κ = a_G / l.

**Useful special cases.** At TDC (θ = 0) and BDC (θ = 180°):

```math
a_{B,\text{TDC}} = -r\omega^2\left(1 + \frac{r}{l}\right),
\qquad
a_{B,\text{BDC}} = r\omega^2\left(1 - \frac{r}{l}\right),
\qquad
\omega_{AB} = \pm\frac{r\omega}{l}
```

If the rod were infinitely long, the piston would move as a pure sine wave with peak acceleration rω². The finite rod (r/l = 0.259) makes the acceleration about 26 % larger at TDC and 26 % smaller at BDC.

**Code.** [`src/kinematics.py`](src/kinematics.py) implements this twice: once in closed form (differentiating the loop-closure equation) and once with explicit cross products (the vector equations above). The two agree to 3 × 10⁻¹¹ (section 7).

## 5. Results at 6000 rpm

| Point / body | Quantity | Value |
|---|---|---|
| Crank | angular velocity | 628.3 rad/s clockwise (constant), 10 ms per revolution |
| **A** crank pin | speed | 18.85 m/s, constant |
| | acceleration | 11,844 m/s² toward O, constant (about 1,208 g) |
| **B** wrist pin (piston) | travel | 146 mm (TDC) to 86 mm (BDC) above O, stroke 60 mm |
| | peak speed | 19.47 m/s at θ = 76.3° (down) and 283.7° (up) |
| | mean speed | 12.0 m/s |
| | acceleration at TDC | −14,907 m/s² (about 1,520 g, toward the crank) |
| | acceleration at BDC | +8,781 m/s² (about 895 g) |
| | zero acceleration | θ = 76.3° and 283.7°, where the speed peaks |
| **G** rod centre of mass | speed | 10.53 m/s (at TDC and BDC) to 19.03 m/s (at θ = 80.7°) |
| | acceleration | 6,556 m/s² (at θ = 80.9°) to 13,195 m/s² (at TDC) |
| | path | a closed oval, x between ±16.8 mm, y from 21.2 to 81.2 mm |
| Connecting rod | tilt φ | up to ±15.0° (at θ = 90° and 270°) |
| | angular velocity ω_AB | ±162.5 rad/s at TDC and BDC, zero at 90° and 270° |
| | angular acceleration α_AB | ±105,695 rad/s² at 90° and 270°, zero at TDC and BDC |

Velocities of B are positive up the cylinder. The full results at every degree are in [`results/kinematics_6000rpm.csv`](results/kinematics_6000rpm.csv).

### Piston (point B)

![Piston position, velocity and acceleration](results/01_piston_kinematics.png)

- The piston's motion is close to, but not, a sine wave (dashed line). The finite rod shifts the peak speed to 76.3° instead of 90°, close to where the crank and rod are at right angles.
- The acceleration is sharper at TDC (−14,907 m/s²) than at BDC (+8,781 m/s²), and nearly flat around BDC. The piston is in the top half of its stroke for only 165° of each revolution and in the bottom half for 195°.
- The piston stops twice per revolution (TDC and BDC), which is where its acceleration is largest.

### Connecting rod

![Rod angle, angular velocity and angular acceleration](results/02_connecting_rod.png)

The rod swings ±15° about the cylinder axis. Its angular velocity is largest at TDC and BDC, where the piston is momentarily stopped and all of A's sideways velocity has to be taken up by the rod turning. It is zero at 90° and 270°, where the tilt is largest. The angular acceleration is the reverse: largest at 90° and 270°, zero at TDC and BDC.

### All four points compared

![Speed and acceleration of A, G and B](results/04_speed_acceleration.png)

A moves at a constant speed with a constant centripetal acceleration. B starts and stops twice per revolution. G is in between: it never stops (at TDC its speed is (1 − κ) rω, because B is stationary), and its acceleration is largest at TDC, where both A and B accelerate toward the crank axis. O does not move.

## 6. Simulation

[`src/animate.py`](src/animate.py) builds the animation at the top of this page from the kinematics model. The left side is a front view from +Z: the crank turns clockwise, the rod and piston follow, and the paths of A (circle), G (oval) and B (straight line) are traced behind them. Each point carries its reference frame (thin arrows) and its velocity vector (thick arrows, 1 m/s = 2 mm). The right side shows the piston's position, velocity and acceleration with a marker that follows the crank, and the readout gives the live values. One loop is one revolution, which takes 10 ms at 6000 rpm.

![Still frame of the animation at θ = 60°](results/06_animation_still.png)

The SolidWorks Motion study (section 7) also animates the actual CAD assembly with the motor driving the crankshaft.

## 7. Validation

### Against SolidWorks Motion Analysis

I set up a Motion Analysis study on the native assembly: a rotary motor on the crankshaft at constant speed, 60 rpm for 1 s (one revolution) at 360 frames per second, so each frame is 1° of crank rotation. I plotted the wrist pin's displacement, velocity and acceleration along the cylinder axis and the connecting rod's angular velocity, and exported each plot to CSV ([`data/solidworks/`](data/solidworks/)). The motor turns the crank clockwise seen from +Z, which is why the model uses that direction.

The motion is purely kinematic, so velocities scale with ω and accelerations with ω². Agreement at 60 rpm therefore validates the 6000 rpm results as well (SolidWorks' TDC acceleration of −1,490.65 mm/s², scaled by 100², gives −14,907 m/s², the same as the model).

SolidWorks computes its exported velocity and acceleration as backward differences of the frame positions, so they lag the exact values by half a frame and one frame. [`src/compare_solidworks.py`](src/compare_solidworks.py) evaluates the model at those shifted times and leaves out the first 3 frames (a solver start-up effect).

![SolidWorks vs Python model](results/05_solidworks_validation.png)

| Quantity | Range in SolidWorks | Max difference | Relative |
|---|---|---|---|
| Wrist pin position y_B | 60.000 mm | 0.0037 mm | 0.006 % |
| Wrist pin velocity v_B | 389.4 mm/s | 0.033 mm/s | 0.008 % |
| Wrist pin acceleration a_B | 2,368 mm/s² | 0.31 mm/s² | 0.013 % |
| Rod angular velocity ω_AB | 186.2 deg/s | 0.034 deg/s | 0.018 % |

The largest difference is under 0.02 % of the range, so the model and SolidWorks describe the same motion.

### Self-checks in code

[`src/check_kinematics.py`](src/check_kinematics.py) runs 15 automated checks; all pass:

- At the angle the CAD assembly was saved, the model's A, G and B match the CAD positions (A exactly; G and B to within the 0.05 mm cylinder offset).
- TDC height = r + l = 146 mm, BDC height = l − r = 86 mm, stroke = 60 mm.
- The closed-form and vector (cross-product) methods agree to 3 × 10⁻¹¹.
- Every velocity and acceleration (v_B, a_B, ω_AB, α_AB, v_G, a_G) matches a numerical derivative of the position to about 10⁻¹⁰.
- A moves at a constant speed rω, and B never leaves the cylinder axis.

## 8. Repository structure

```
bultaco-slider-crank/
├── README.md
├── requirements.txt
├── cad/
│   ├── solidworks/            native SolidWorks parts, assembly and motion study
│   ├── step/                  STEP exports of the parts and assembly
│   └── images/                image of the assembly
├── data/
│   └── solidworks/            Motion Analysis results exported to CSV (60 rpm)
├── src/
│   ├── engine_params.py       geometry and operating speed
│   ├── kinematics.py          closed-form and vector-method kinematics
│   ├── check_kinematics.py    15 self-checks
│   ├── make_plots.py          result figures and CSV
│   ├── animate.py             animated simulation (GIF)
│   ├── compare_solidworks.py  validation against SolidWorks
│   ├── cad_properties.py      measures the geometry from the STEP files (optional)
│   └── plot_style.py          shared plot colours and style
└── results/                   figures, GIF, kinematics CSV, validation report
```

## 9. How to run

Python 3.9 or newer:

```bash
pip install -r requirements.txt
cd src
python check_kinematics.py     # 15 self-checks
python make_plots.py           # figures 01-04 and results/kinematics_6000rpm.csv
python animate.py              # results/slider_crank_6000rpm.gif
python compare_solidworks.py   # figure 05 and results/solidworks_comparison.txt
python engine_params.py        # prints the geometry summary
```

To change the speed, edit `rpm` in [`src/engine_params.py`](src/engine_params.py) and rerun. [`src/cad_properties.py`](src/cad_properties.py) additionally needs `pip install cadquery-ocp`.

## 10. Assumptions and limitations

- All parts are rigid; joints have no clearance or friction.
- The crank turns at a perfectly constant speed. In a real engine the speed fluctuates a little within each revolution.
- The motion is planar: everything moves in the XY plane, and the crankshaft's position along Z is fixed.
- The cylinder axis passes through the crank axis (the 0.05 mm CAD offset is ignored).
- The geometry comes from the CAD model. The stroke (60 mm) matches the published engine specification; the piston is approximate, but only the wrist-pin centre enters the kinematics.
- Kinematics only: no forces, torques, balance or port timing.

## 11. References

1. J. L. Meriam and L. G. Kraige, *Engineering Mechanics: Dynamics*, 7th ed., Wiley. Chapter 5, plane kinematics of rigid bodies (relative velocity and relative acceleration).
2. Course lecture notes, Dynamics, Fall 2026.
3. K. Schulze, "2-Stroke Piston+Crankshaft," GrabCAD, 2011. https://grabcad.com/library/2-stroke-piston+crankshaft
4. National Motorcycle Museum, Bultaco Pursang specifications (244 cc, 72 mm × 60 mm). https://nationalmcmuseum.org/2020/12/18/1970-bultaco-mark-iv-pursang-model-68/
5. VintageMX, "Bultaco Pursang" (250 Pursang: 244.29 cc, 72 × 60 mm). https://www.vintagemx.net/bultaco-pursang/
6. Dassault Systèmes, SOLIDWORKS Motion (Motion Analysis study), SOLIDWORKS Student Edition.

## 12. AI acknowledgment

I used **Claude** (Anthropic) as an assistant on this project. The decisions were mine: the system (a single-cylinder two-stroke, specifically this Bultaco model), the scope (motion only), the operating speed (6000 rpm), the four points of interest, and checking the model against my own SolidWorks Motion study.

How I used it, by stage:

- **CAD:** I gave it the STEP exports and the GrabCAD page and asked it to measure the mechanism and point out anything inconsistent. That is how the 60 mm stroke and the scaled piston came up.
- **SolidWorks:** I asked it to walk me through setting up the Motion Analysis study and exporting the result plots. I built and ran the study and exported the data myself.
- **Analysis and code:** I told it to derive the kinematics with the methods from class (loop closure and the relative velocity and acceleration equations) for the points I picked, at 6000 rpm, and to verify the results. It wrote and tested the Python code, the plots and the animation, and compared the model with my SolidWorks data.
- **Report:** it drafted this README from the results, which I reviewed before submitting.
