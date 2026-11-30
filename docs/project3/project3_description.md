## Project 3 Overview

## • Project 3

- = Guidance Algorithm Development for Reusable Launch Vehicles

## • Objective

- = Develop closed-loop guidance algorithms using the simulator and navigation system

- = Generate feasible accel., thrust, or trajectory commands from the estimated vehicle state

- = Satisfy specified terminal position and velocity conditions

- = Evaluate guidance performance under initial-condition, model, and navigation uncertainties

- = Prepare the guidance module for Control and integrated GNC design in Project 4

## • Key Question

- = Can we generate guidance commands that safely and accurately drive the vehicle from its current estimated state to the desired terminal condition?


## Why This Project?

- From State Estimation to Autonomous Guidance

- Project 2 answers where the vehicle is

- Project 3 determines where the vehicle should go next

- A guidance algorithm must determine

- = What acceleration or thrust direction should be commanded

- = How terminal position and velocity errors should be corrected

- How the guidance law should respond to trajectory dispersions

- = Whether the desired terminal state is reachable within vehicle constraints

- Course Project Flow

- \* P1 Vehicle & GNC Reverse Engineering - P2 Simulator & Navigation

- \- P3 Guidance Algorithm P4 Control & Integrated GNC


## What Should You Build?

## • Two Major Components

- 1. Analytical Feedback Guidance — ZEM/ZEV

- Use estimated position and velocity, target state, and time-to-go

- Compute ZEM and ZEV and generate a closed-loop acceleration command

- Include gravity compensation and acceleration or thrust saturation

## 2. Optimization-Based Powered Descent Guidance

- Formulate terminal descent as a constrained trajectory optimization problem

- Include thrust limits and terminal position and velocity constraints

- Minimize fuel use or control effort while maintaining feasibility

- Use the estimated state from Project 2 as the guidance input

- Do not use hidden truth states inside the guidance algorithm


## Baseline & Advanced Options

## • Baseline — Required

- 3-DOF translational guidance model

- ZEM/ZEV guidance with time-to-go estimation

- Terminal position and velocity targeting

- Acceleration or thrust saturation

- Powered descent optimization with fixed terminal time

- Thrust magnitude and terminal-state constraints

## • Advanced — Stretch Goals

- Tilt-angle or glide-slope constraints

- Variable aerodynamic drag, or throttle-rate constraints mass,

- Free-final-time optimization or successive convexification

- Online replanning with navigation uncertainty

- Monte Carlo robustness study


## Simulation & Verification

## • Demonstrate That Your Guidance Algorithm Works

- Nominal case — verify convergence to the desired terminal state

- = Initial-condition dispersion — position and velocity errors

- = Navigation error — use the estimated state from Project 2

- = Model mismatch — mass, thrust, drag, or gravity uncertainty when applicable

## • Required Plots and Metrics

- = Trajectory / position / velocity histories

- = Guidance acceleration and thrust magnitude / direction

- = ZEM and ZEV histories

- = Terminal position and velocity errors

- Propellant or control effort / constraint histories

- = Computation time


## Deliverables, Presentation & Evaluation

## • Deliverables

## = Each team will submit

- Report — manual-style technical document

- Guidance problem formulation and architecture

- Mathematical derivation of the selected algorithms

- ZEM/ZEV implementation and optimization-based guidance formulation

- Simulation results and robustness / sensitivity tests

- Comparison of the two guidance approaches

- Assumptions, limitations, and data sources

- Guidance code and reproducible test scripts integrated with Project 2

## • Presentation

- 12-15 min presentation + Q&A

- Due date: To be announced


## Evaluation

| Category | Weight |
| --- | --- |
| Guidance problem formulation | 15% |
| ZEM/ZEV algorithm design & implementation | 20% |
| Optimization-based guidance | 25% |
| Simulator / navigation integration | 10% |
| Verification & robustness analysis | 15% |
| Technical reasoning & assumptions | 10% |
| Report & presentation quality | 5% |

## • Final Question

- = If this guidance algorithm were used on a real reusable launch vehicle, which assumptions, uncertainties, or constraints would be most likely to cause mission failure, and how would you redesign the algorithm to address them?



## • Team members
Team B: Philipp, Kwanwoo, Jaehyun, Anand
