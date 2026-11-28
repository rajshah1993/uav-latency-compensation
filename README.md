#### Latency-Aware Micro-UAV Stabilization in GPS-Denied Environments

**Discrete-Time Smith Predictor Compensation for High-Latency Visual Odometry in Real-Time Flight Control Loops** 

 

#### Executive Summary

In GPS-denied indoor navigation, autonomous micro-UAVs rely on compute-intensive perception pipelines—such as Visual-Inertial Odometry (VIO) or Vision-Language-Action (VLA) models—for state estimation. However, variable inference and transport delays (150ms–300ms) erode closed-loop phase margin, causing severe lateral oscillations and catastrophic wall collisions in confined corridors. 

This repository provides a reproducible, discrete-time control framework demonstrating how a **model-based Smith Predictor** compensates for transport lag by forward-propagating delayed pose measurements across a buffered actuator command window—restoring asymptotic stability without requiring high-compute onboard GPUs. 

**Research Status:** Active solo research manuscript in preparation for IEEE submission (*Independent Researcher — Embedded Controls & Robotics*). 

#### Key Engineering Highlights

* **Phase-Margin Restoration:** Eliminates delay-induced instability under 260ms (26 control cycles at 100 Hz) vision transport lag where standard cascaded PD controllers diverge and impact corridor boundaries (±0.80 m) within 1.98 s.
* **Deterministic Embedded Footprint:** Implemented using lightweight discrete-time state propagation and circular command buffers (O(N) memory over delay horizon N), suitable for deterministic microcontroller/RTOS deployment.
* **Transferable Controls Architecture:** While validated on a quadrotor corridor-centering benchmark, the delay-compensation architecture directly addresses sensor-to-actuator latency bottlenecks across **robotics, aerospace, medical devices, and autonomous systems**.

#### Benchmark Results (100 Hz Control Loop, 260 ms Vision Delay)

MetricBaseline PD ControllerProposed Smith PredictorImprovement
****Corridor Survival (±0.80 m width)****
**Failed** (Wall impact @ t = 1.98 s)**100% Stable** (Full 10.0 s run)**Collision Eliminated**
****Steady-State Centerline Error****
Divergent (> 0.80 m)< 0.01 m**Asymptotic Convergence**
****Peak Actuator Saturation****
Continuous (±6.0 m/s² limit)Smoothly damped**Reduced Control Effort**
****Computational Complexity****
O(1)O(N) (N = 26 steps)**Deterministic Real-Time**

#### Repository Structure

text

uav-latency-compensation/
├── uav_latency_sim_crash.py     # Standalone 100Hz discrete-time simulation & GIF generator
├── uav_latency_showcase.gif     # Side-by-side trajectory comparison (Baseline vs. Smith Predictor)
├── ros2_px4_bridge/             # [In Progress] ROS 2 Humble + PX4 SITL 3D Gazebo validation nodes
└── README.md                    # Project architecture, results, and setup instructions

Use code with caution.

Copy code text to clipboard.

#### Quick Start (Reproduce the Simulation)

##### 1. Prerequisites

* Python 3.9+
* numpy, matplotlib, pillow

##### 2. Installation & Execution

bash

git clone https://github.com/<your-username>/uav-latency-compensation.git
cd uav-latency-compensation
pip install numpy matplotlib pillow
python uav_latency_sim_crash.py

Use code with caution.

Copy code text to clipboard.

Running the script executes both control architectures under identical random sensor noise (seed = 42) and outputs uav_latency_showcase.gif. 

#### System Architecture & Roadmap

1. **Phase 1 — Discrete-Time Validation (Completed):** 2D lateral dynamics prototype verifying phase-margin collapse under 260 ms delay and stabilization via circular command-buffer state prediction.
2. **Phase 2 — 3D Nonlinear Flight Dynamics (In Progress):** Porting the delay-injection and Smith Predictor ROS 2 node (C++/Python) to **ROS 2 Humble + Gazebo + PX4 SITL** in a GPS-denied indoor corridor environment.
3. **Phase 3 — IEEE Manuscript & Preprint (Upcoming):** Publishing full Monte Carlo jitter robustness results, Bode/Nyquist stability proofs, and open-source Docker reproducibility scripts.

#### Author & Contact

**Raj Shah** — *Senior Embedded Controls Software Engineer* 

* **Focus Areas:** Real-Time Embedded Controls, State Estimation, HIL/SIL Validation, Autonomous Robotics
* **ORCID:** [https://orcid.org/<your-orcid-id>](https://orcid.org/0009-0005-0284-2388)
* **LinkedIn:** https://www.linkedin.com/in/<your-linkedin-handle>
* **Portfolio:** https://github.com/rajshah1993

#### License & IP Notice

Released under the **MIT License**. This project was developed independently on personal hardware using 100% open-source simulation tools and mathematical formulations.
