# Lower Limb Exoskeleton

Graduation project, B.Sc. Mechanical Engineering (Mechatronics Program), Badr University in Cairo, 2023/2024.

A lower limb exoskeleton for gait rehabilitation, with four actuated joints: hip and knee on each leg. This repository holds the CAD parts, the Simscape Multibody model of the walking cycle, the motor control model and the inverse dynamics script.

![Gait cycle simulation](docs/images/gait_cycle.gif)

## Contents

| Folder | What is in it |
| --- | --- |
| `simulation/` | `gaitcyclesimulation.slx`: both legs and the waist, built from the CAD parts and driven through the gait cycle. `dc_motor_pid_tuning.slx`: DC motor position loop with a tuned PID controller. |
| `analysis/` | `inverse_dynamics.m`: forward kinematics, Jacobian and Newton-Euler joint torques |
| `cad/step/` | STEP parts; the gait model loads them from here |
| `cad/stl/` | Earlier STL export of the parts |
| `results/` | Motor step responses, joint output plots and the simulation video |

## Running the simulation

Needs MATLAB R2022b or newer with Simulink, Simscape and Simscape Multibody. The inverse dynamics script also needs Symbolic Math Toolbox.

Two input files belong to another project and are not included here. Download them from [Nsarob/Modelling_lower_Limb_Exoskeleton](https://github.com/Nsarob/Modelling_lower_Limb_Exoskeleton/tree/main/Modelling_and_Simulation) into `simulation/`:

- `robotParameters.m`: dimensions and contact parameters
- `torso.mat`: joint angle trajectories

Then, in MATLAB:

```matlab
setup_project            % adds the folders to the path and loads the parameters
open_system('gaitcyclesimulation')
sim('gaitcyclesimulation')
```

![Simulink model](docs/images/simulink_model.png)

For the inverse dynamics, run `inverse_dynamics`. At a hip angle of 45° it gives 20.91 N·m for the first joint and 2.63 N·m for the second.

## Design summary

| | |
| --- | --- |
| Reference user | 71 kg, 178 cm |
| Joint range used | hip 0–30°, knee 0–40° |
| Required torque, with 1.2 safety factor | hip 36.24 N·m, knee 22.44 N·m |
| Controller | Arduino Mega 2560 |
| Motor drivers | BTS7960 |
| Sensors | encoders, EMG, heel micro switches, knee limit switches |

The full calculations are in the project book, which is not included here.

## Firmware status

The Arduino code is not included. It is a draft that does not compile yet: some encoder pins are not set and `loop()` is empty. The EMG and switch logic is designed but not implemented.

## Known limitations

- **Knee motor:** the motor listed in the book (ST-81009, 8 N·m locked torque) is below the calculated knee requirement of 22.44 N·m.
- **Inverse dynamics:** the script applies gravity perpendicular to the plane of leg motion and uses identity matrices for the link inertias. Its torques should not be used to size motors.
- **Gait model:** the waist is fixed in space and the joints follow prescribed angles. The model shows the motion; it does not test balance or whether the motors can carry the load.
- **PID model:** the saved gains are not the ones behind `results/hip_motor_step_response.pdf`. The saved model responds faster than that plot.

## Team

- Abdelaziz Momen Abdelaziz
- Ahmed Hammam Metwaly
- Alaa Ramadan Nabih
- Nouran Mosaad Zein
- Yassin Khaled Yassin
- Ziad Mohamed Gaber Othman

Supervisors: Assoc. Prof. Moatassem Shahin and Assoc. Prof. Atef A. Ishak

## Third-party material

The gait model uses parameters and joint trajectories from [Nsarob/Modelling_lower_Limb_Exoskeleton](https://github.com/Nsarob/Modelling_lower_Limb_Exoskeleton). `robotParameters.m` in that project is copyright The MathWorks, Inc.
