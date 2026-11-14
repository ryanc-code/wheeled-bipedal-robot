# Wheeled Bipedal Robot

Development notes, simulation tools, firmware, and mechanical design optimization for a wheeled bipedal robot.

The repository currently focuses on two areas, which are balancing a wheeled chassis and designing a four-bar leg linkage. The balancing model treats the chassis as a rigid body above the wheel axle, derived from the cart and pole simulation. The mechanical tools explore wheel travel and actuator torque as the linkage moves.

## Repository guide


initial_balancing/
├── dynamics_derivation.py       # Symbolic equations of motion
├── simulation.py                # Numerical simulation and animation
├── interactive_simulation.py    # Plotting interface for controller experiments
└── balancing_controller/
    └── balancing_controller.ino # Hardware balancing controller
mechanical/
├── README.md                   # Linkage model, workflow, and design records
├── cad/                        # Screenshots of the initial CAD design
├── geometric_optimization/
│   └── optimize_linkage.py      # Four-bar geometry and torque optimization
└── optimization_records/        # Saved geometry and torque plots

Required packages:
python -m pip install numpy sympy scipy matplotlib

The plotting tools require a graphical Matplotlib backend.

### Balancing experiments


python -m initial_balancing.interactive_simulation


Choose open-loop or PID control, adjust the gains, duration, and optional disturbance, then click Run simulation. The interface plots chassis angle, axle position, and applied torque.

The simulation uses symbolic chassis and wheel dynamics with RK4 integration. The interactive controller uses a position loop to set the target lean angle and an angle loop to set motor torque.

Current interface limitation: the run callback sets the physical parameters directly in code, overriding the corresponding input boxes. Edit `run_simulation_and_plot()` in [interactive_simulation.py](initial_balancing/interactive_simulation.py) to change those values.

To inspect the equations or play the default open-loop animation:

python -m initial_balancing.dynamics_derivation
python -m initial_balancing.simulation


### Mechanical optimization


python mechanical/geometric_optimization/optimize_linkage.py


See the [mechanical README](mechanical/README.md) for geometry definitions, units, parameters, and current limitations.

## Hardware controller

[balancing_controller.ino](initial_balancing/balancing_controller/balancing_controller.ino) contains the Arduino balancing firmware. It uses SimpleFOC and MPU6050_light, two BLDC motors, AS5600 magnetic encoders, and an MPU6050 IMU. Its outer control loop regulates velocity; the inner loop regulates lean angle.

The sketch includes pin assignments, motor configuration, filtering, controller gains, and serial tuning commands. Board selection, wiring, and upload instructions still need to be documented before the hardware setup is reproducible.

## Project status

This repository contains development tools and saved design studies. The balancing and linkage models are separate, and the saved mechanical screenshots do not include a complete record of the parameters used to generate them.
