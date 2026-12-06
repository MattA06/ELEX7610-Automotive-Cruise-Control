# Modelling and Performance Analysis of an Automotive Cruise Control System

**Author:** Matthew Angeles  
**Institution:** British Columbia Institute of Technology (BCIT)  
**Course:** ELEX 7610 – Linear Physical Systems  
**Term:** Fall 2026

## Project Overview

This project investigates the performance of an automotive cruise control system using MATLAB and Simulink. The vehicle model is based on representative specifications of the 2026 Toyota GR Supra.

The project extends the cruise control example provided by the University of Michigan's Control Tutorials for MATLAB and Simulink (CTMS).

## Project Objectives

- Investigate the effects of vehicle mass and motion resistance on vehicle response.
- Compare open-loop, proportional (P), and proportional-integral (PI) control systems.
- Investigate the effects of integral gain and damping.
- Evaluate controller performance under increasing road gradients.
- Determine and verify the theoretical maximum sustainable road gradient under a driving-force constraint.

## Repository Contents

| File or Folder | Description |
|---|---|
| CruiseControl.m | MATLAB script containing calculations, controller design, simulations, plots, and numerical results. |
| CruiseControlPI.slx | Simulink model containing the PI controller, road gradient disturbance, driving-force saturation, and anti-windup mechanism. |
| Engineering_Notes.md | Engineering decisions, observations, lessons learned, and potential improvements. |
| Initial Written Notes/ | Original handwritten calculations, mathematical derivations, and block diagrams developed throughout the project. |
| Simulation Results/ | All 17 figures generated through MATLAB and Simulink. |
| README.md | Project overview and reproduction instructions. |

## Software Requirements

- MATLAB
- Simulink
- Control System Toolbox

## Reproduction Instructions

1. Download the repository by selecting **Code > Download ZIP**.
2. Extract the ZIP file.
3. Open MATLAB and set the current folder to the extracted repository folder.
4. Ensure that `CruiseControl.m` and `CruiseControlPI.slx` are located in the same folder.
5. Open `CruiseControl.m` and run the entire script.
6. Review the generated figures and numerical results in the MATLAB Command Window.

The MATLAB script automatically executes the Simulink model for the road gradient verification.

## Baseline Model Parameters

| Parameter | Value |
|---|---:|
| Vehicle mass | 1617 kg |
| Motion resistance coefficient | 17.14 N·s/m |
| Initial velocity | 100 km/h |
| Reference velocity | 120 km/h |
| Maximum driving force | 9229 N |
| Proportional gain | 1599.86 N·s/m |
| Selected integral gain | 404.25 N/m |

## Key Findings

- Increasing vehicle mass increased the response time without affecting the steady-state velocity when motion resistance remained constant.
- Increasing motion resistance decreased the time constant and steady-state velocity deviation.
- Proportional control significantly improved the response time but maintained a steady-state velocity error.
- PI control eliminated steady-state velocity error when sufficient driving force was available.
- Increasing the integral gain improved response time but increased overshoot.
- The theoretical maximum sustainable road gradient was approximately 65.14% under the selected model assumptions.
- Simulink results agreed with the theoretical maximum road gradient calculation.

## Model Limitations

The vehicle model assumes constant equivalent motion resistance, a constant maximum driving force, and no active braking. Therefore, the results represent the behaviour of the simplified mathematical model rather than the exact performance of the Toyota GR Supra.

## Acknowledgements

The project was developed using ELEX 7610 course materials, automotive engineering resources, and the University of Michigan's Control Tutorials for MATLAB and Simulink.

ChatGPT was used to assist with mathematical derivations, technical resource identification, MATLAB and Simulink development, and project documentation.
