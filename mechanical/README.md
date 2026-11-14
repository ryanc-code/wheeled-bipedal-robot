# Mechanical Design

Four-bar leg linkage development for the wheeled bipedal robot. The optimizer file uses a least squares optimizer to keep the wheel path close to a vertical line, provide a target amount of vertical travel, and account for the torque required at the driven pivot. This is important because it allows me to experimentally verify different configurations, and also quickly solve for different configuration that value different things (for example, minimizing torque require vs keeping a straight vertical path, or choosing vertical path offset from the CoM)

## Files and folders

| Path | Contents |
| --- | --- |
| [cad/](cad/) | Screenshots of the initial CAD model and sketch visualization. Native CAD files are not currently included. |
| [geometric_optimization/optimize_linkage.py](geometric_optimization/optimize_linkage.py) | Forward kinematics, numerical Jacobian, torque estimates, least-squares optimization, and plotting. |
| [optimization_records/](optimization_records/) | Saved design screenshots and plots, including geometry and torque comparisons with and without torque optimization. |

## Linkage model

The `FourBar` class defines two fixed pivots and four lengths:

| Symbol | Definition |
| --- | --- |
| `O1` | Driven pivot, fixed at `(0, 0)` in the current search. |
| `O2` | Second fixed pivot at `(x_off, y_off)`. |
| `C1` | Moving end of the driven crank. |
| `R1` | Joint between the rocker and coupler. |
| `W` | Wheel point on the extension of the coupler beyond `C1`. |
| `L1` | Crank length from `O1` to `C1`. |
| `L2` | Rocker length from `O2` to `R1`. |
| `L3` | Coupler length from `R1` to `C1`. |
| `L4` | Extension length from `C1` to `W`. |

`theta` is the crank angle measured from the positive x-axis. The `branch` argument selects one of the two circle-intersection solutions used to find `R1`.

Geometry is expressed in centimeters. Kinematics and Jacobian methods take angles in radians, while the sweep settings and plotting inputs use degrees. Forces are in newtons and torque is in N·m; the torque calculation converts the Jacobian from centimeters to meters.

## Run the optimization

From the repository root, use the Python environment described in the [root README](../README.md), then run:

```sh
python mechanical/geometric_optimization/optimize_linkage.py
```

The script prints the optimizer result and displays three plots in sequence using matplotlib:

1. Initial linkage geometry and wheel path, compared with `x = 0`.
2. Optimized linkage geometry and wheel path, compared with `TARGET_X`.
3. Required torque across the optimized linkage's crank-angle sweep.

Close each plot window to advance to the next. The script does not automatically save figures or parameter records.

## Parameters and objective

Edit the configuration block above `residual()` to change the initial geometry, targets, force assumption, and objective weights.

| Setting | Current value | Meaning |
| --- | --- | --- |
| `(x_off, y_off)` | `(4.34, 4.27)` cm | Initial second-pivot position. |
| `(L1, L2, L3, L4)` | `(12.25, 12.46, 3.22, 12.53)` cm | Initial link lengths from CAD. |
| `ANGLE_RANGE` | `[-22.5, -50]` degrees | Endpoints sampled from −50° to −22.5°. |
| `TARGET_X` | `2` cm | Target horizontal wheel coordinate. |
| `Y_TRAVEL` | `10` cm | Target minimum vertical wheel travel. |
| `ROBOT_MASS` | `1.5` kg | Mass used to construct the assumed load `F = (0, mass × g)`. |
| `STRAIGHTNESS_WEIGHT` | `17` | Weight on horizontal wheel-path error. |
| `Y_TRAVEL_WEIGHT` | `12` | Weight on vertical travel below the target. |
| `T_MAX_WEIGHT` | `12` | Weight on the maximum signed torque residual. |
| `T_MEAN_WEIGHT` | `0` | Mean torque term, currently disabled. |

SciPy's `least_squares` varies the second-pivot coordinates and all four link lengths within the bounds supplied in the script. Unreachable configurations receive a penalty. Torque is estimated using the dot product of the applied force and the wheel-position Jacobian.

## Current limitations

- The optimization residual passes sweep angles in degrees to `calculateTorque()`, which expects radians. The final torque plot converts its angles correctly. This mismatch needs to be resolved before using the optimizer's torque objective to choose a design.
- The torque residual uses the maximum signed torque, while the final plot reports peak absolute torque. These measures can differ when torque changes sign.
- The initial and optimized geometry plots use different target x-coordinates, so their displayed RMS errors are not a direct comparison against the same target.
- The load model applies `(0, mass × g)` at the wheel point. Load sharing between legs and dynamic effects are not modeled in this script.

## Saved design records

The [optimization records](optimization_records/) include:

- [CAD sketch with RMS](optimization_records/cad_sketch_with_rms.png).
- [Least-squares optimization, part 1](optimization_records/least_squares_optimization_part_1.png) and [numerical optimization, part 2](optimization_records/numerical_optimization_part_2_with_rms.png).
- Optimized geometry [without](optimization_records/optimized_geometry_without_torque_optimization.png) and [with](optimization_records/optimized_geometry_with_torque_optimization.png) torque optimization.
- Torque curves [without](optimization_records/torque_curve_without_torque_optimization.png) and [with](optimization_records/torque_curve_with_torque_optimization.png) torque optimization.

These are historical snapshots; their exact settings and relationship to the current script are not recorded. For future runs, record the link lengths, pivot positions, angle range, objective weights, load assumption, and code revision alongside the figures so that each result can be reproduced.
