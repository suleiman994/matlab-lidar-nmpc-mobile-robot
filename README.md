# Simulated LiDAR-Based NMPC for 2D Mobile Robot in MATLAB

This project implements a simulated LiDAR-based obstacle-aware Nonlinear Model Predictive Controller (NMPC) for a 2D mobile robot in MATLAB.

The robot uses a unicycle/differential-drive kinematic model. A simulated 2D LiDAR detects a circular obstacle, and the detected obstacle information is passed to the NMPC controller.

## Features

- 2D mobile robot kinematic model
- Simulated 2D LiDAR sensor
- Obstacle detection from LiDAR hit points
- NMPC with velocity and angular-rate constraints
- Obstacle avoidance using nonlinear constraints
- Comparison between reactive P controller and NMPC
- MATLAB visualization and result plots

## Control Pipeline

World obstacle -> Simulated LiDAR -> Obstacle detection -> NMPC -> v, omega -> Robot motion

## How to Run

Run the NMPC simulation:

main

Run the P vs NMPC comparison:

compare_p_vs_nmpc

Run the MATLAB toolbox visualization demo:

main_toolbox_visual_demo

## Requirements

- MATLAB
- Optimization Toolbox
- Robotics System Toolbox for the toolbox visualization demo

## Notes

This is a MATLAB simulation project. The LiDAR sensor is simulated, not a real physical sensor.

## Author

Suleiman Thyabat
