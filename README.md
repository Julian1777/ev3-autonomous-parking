# Vision-Based Autonomous Parking

An end-to-end autonomous box-parking pipeline for a 2-wheeled differential-drive robot implemented in **MATLAB**. Developed as a university project for **Smart Systems Engineering (Fall 2026)**, this system integrates Computer Vision, Path Planning with Model Predictive Control (MPC), and Low-Level Motion Control.

---

## Project Overview

The goal of this project is to autonomously detect an empty parking bay using camera feedback, compute a collision-free trajectory, and park a 2-wheeled robot accurately inside the target box.

* **Pipeline:** Rule-based computer vision for bay detection, calibrated homography pixel-to-world projection, two-stage nonlinear Model Predictive Control (MPC) with CasADi/IPOPT, and closed-loop PI + feedforward wheel velocity control on a LEGO Mindstorms EV3.

---

## Demo & Results

![Autonomous Parking Demo](media/parking_demo.jpg)

* **Top-left (Live MPC & Odometry Plot):** Shows the detected parking bay (black), encoder-odometry trajectory and estimated robot footprint (orange), MPC predicted horizon (dashed blue), and active goal (green `x`), settling to **0.7 cm** goal error.
* **Top-right (Camera Perception):** Shows the Microsoft LifeCam view with the detected free parking bay (`x = 48.2 cm, y = 5.3 cm`) projected into the robot frame.
* **Bottom (Physical Robot):** The LEGO Mindstorms EV3 differential-drive robot parked inside the taped bay.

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

![System Architecture](media/pipeline_architecture.png)

---

## Requirements

* **MATLAB** (tested on R2025b)
* **Image Processing Toolbox**
* **CasADi** (with IPOPT solver)
* **USB Webcam** (Microsoft LifeCam) & **LEGO Mindstorms EV3**

---

## Quick Start

* **Test MPC simulation:** `run('src/planning/test/run_mpc_sim.m')`
* **Calibrate camera homography:** `run('src/perception/calibrate_robot_camera.m')`
* **Live webcam perception preview:** `run('src/perception/run_parking_camera.m')`
* **Full autonomous parking run:** `run('main_autonomous_park.m')`

---

## Repository Structure

```text
├── config/                 # Centralized robot & MPC parameters
├── src/
│   ├── perception/         # Camera calibration, bay detection & live preview
│   ├── planning/           # CasADi/IPOPT nonlinear MPC & offline simulation
│   └── control/            # EV3 USB HID driver, odometry & wheel PI control
├── media/                  # Architecture diagram & demo figures
└── main_autonomous_park.m  # Unified closed-loop autonomous parking script
```
