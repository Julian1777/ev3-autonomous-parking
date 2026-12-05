# Vision-Based Autonomous Parking

An end-to-end autonomous box-parking pipeline for a 2-wheeled differential-drive robot implemented in **MATLAB**. Developed as a university project for **Smart Systems Engineering (Fall 2026)**, this system integrates Computer Vision, Path Planning with Model Predictive Control (MPC), and Low-Level Motion Control.

---

## Project Overview

The goal of this project is to autonomously detect an empty parking bay using camera feedback, compute a collision-free trajectory, and park a 2-wheeled robot accurately inside the target box.

* **Minimum Viable Product (MVP):** Rule-based computer vision for bay detection, pixel-to-world coordinate projection, kinematic Model Predictive Control (MPC) for trajectory generation, and closed-loop wheel velocity control.
* **Stretch Extensions:** Custom U-Net semantic segmentation for parking line detection and a custom Convolutional Neural Network (CNN) for parking spot occupancy classification.

---

## EV3 USB connection on macOS

Connect one powered EV3 brick by USB and run `run('src/test_connection.m')`
from the repository root in MATLAB. The test stops the motors and reads both
wheel encoders. Turn the wheels by hand during the test to check that the
readings change.

The first run builds the USB HID bridge using the C compiler from Apple's
Xcode Command Line Tools. Install the tools with `xcode-select --install` in
Terminal if needed. The bridge uses the EV3's stock firmware and macOS IOKit
without the MathWorks EV3 add-on.

---

## System Architecture

    ┌─────────────────────────────────────────────────────────────┐
    │                                                             │
    │   ┌──────────────┐                                          │
    │   │    CAMERA    │                                          │
    │   │  Image Input │                                          │
    │   └──────┬───────┘                                          │
    │          │                                                  │
    │          ▼                                                  │
    │   ┌───────────────────────┐                                 │
    │   │      PERCEPTION       │                                 │
    │   │                       │                                 │
    │   │                       │                                 │
    │   │  • Image acquisition  │                                 │
    │   │  • Parking bay        │                                 │
    │   │    detection          │                                 │
    │   │  • Coordinate mapping │                                 │
    │   └───────────┬───────────┘                                 │
    │               │                                             │
    │               │ target_pose [x, y, θ]                       │
    │               ▼                                             │
    │   ┌───────────────────────┐                                 │
    │   │       PLANNING        │                                 │
    │   │                       │                                 │
    │   │                       │                                 │
    │   │  • Trajectory         │                                 │
    │   │    generation         │                                 │
    │   │  • Robot dynamics     │                                 │
    │   │  • Model Predictive   │                                 │
    │   │    Control (MPC)      │                                 │
    │   └───────────┬───────────┘                                 │
    │               │                                             │
    │               │ control_cmd [v, ω]                          │
    │               ▼                                             │
    │   ┌───────────────────────┐                                 │
    │   │    MOTION CONTROL     │                                 │
    │   │                       │                                 │
    │   │                       │                                 │
    │   │  • Differential drive │                                 │
    │   │    mapping            │                                 │
    │   │  • Wheel velocity PID │                                 │
    │   │  • Motor commands                                       │
    │   └───────────┬──────────┘                                  │
    │               │                                             │
    │               │ left/right PWM                              │
    │               ▼                                             │
    │   ┌───────────────────────┐                                 │
    │   │     MOTOR DRIVER      │                                 │
    │   └───────────┬───────────                                  │
    │               │                                             │
    │               ▼                                             │
    │   ┌───────────────────────┐                                 │
    │   │    ROBOT PLATFORM     │                                 │
    │   │                       │                                 │
    │   │  • Differential drive │                                 │
    │   │  • Wheel encoders     │                                 │
    │   └───────────┬───────────┘                                 │
    │               │                                             │
    │               │ Feedback: robot state                       │
    │               │ [x, y, θ, v, ω]                             │
    │               └──────────────────────────────┐              │
    │                                              │              │
    └──────────────────────────────────────────────┼──────────────┘
                                                   │
                                                   ▼
                                      ┌────────────────────────┐
                                      │   CLOSED-LOOP UPDATE   │
                                      │                        │
                                      │  • State estimation    │
                                      │  • Tracking error      │
                                      │  • Control update      │
                                      │  • Parking validation  │
                                      └────────────┬───────────┘
                                                   │
                                                   └──────▶ Repeat
