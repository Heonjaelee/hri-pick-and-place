# HRI Pick-and-Place: HMD-Based Multimodal Intent-Aware Robotic Arm Shared Control

**2026 DGIST UGRP (Jang Yeong-sil Course)**  
*국문 과제명: HMD 기반 멀티모달 의도 인식형 로봇팔 원격 시스템 개발*

An integrated human–robot interaction (HRI) system combining **Meta Quest Pro** head-direction & hand pointing, 3-class hand gestures, monocular overhead vision, and a collision- and joint-limit-aware motion planner on an **AgileX PiPER 6-DoF robotic arm**, benchmarked against a VR-controller manual teleoperation baseline (`N = 112` main trials across 14 layouts).

## System Overview

| Component | Hardware / Stack | Role |
| :--- | :--- | :--- |
| **HMD Interface** | Meta Quest Pro (Unity) | Live overhead video display (WS `:8765`), head/hand ray pointing, 3-class gesture or controller input (WS `:8766` via USB `adb reverse`) |
| **Workstation** | Ubuntu 22.04 / ROS 2 Humble | Vision pipeline, shared-control FSM, collision/joint-limit-aware motion planner, teleop server, trial logger |
| **Robotic Arm** | AgileX PiPER 6-DoF w/ Gripper (CAN 1 Mbps) | Physical pick-and-place execution (`grasp_tcp` offset 97.55 mm; URDF limits J1–J6) |
| **Overhead Camera** | oCamS-1CGN-U (mounted 636 mm above board) | Monocular RGB capture of 8×8 checkerboard (269.0 × 269.0 mm) & 48 mm pieces |

## Key Experimental Results (14 Layouts, `N = 112`, 4 Participants)

| Metric | Shared Control (`n = 48` executed / 56) | Manual Teleop (`N = 56`) |
| :--- | :---: | :---: |
| **Task Completion Rate** | 85.7% (48/56; R1–R2 8/8 safely refused) | 100.0% (56/56) |
| **Contact-Free Success Rate** | **100.0% (48/48 executed)** / 85.7% overall | 78.6% (44/56) |
| **Neighbor Piece Contact** | **0 / 48 (0.0%)** | 12 / 56 (21.4%) |
| **Total Time (Median, IQR)** | **51.7 s** (48.2–54.7) | 64.1 s (52.2–79.3) |
| **Human Active Manipulation Time** | **13.7 s** (−77.0%, *p* = 0.0068) | 59.6 s (50.0–77.6) |
| **Placement Error (Median)** | **3.21 mm** (1.72–4.36) | 4.38 mm (3.08–7.30) |
| **Joint Near-Limit Time Fraction** | **0.38** | 0.66 |
| **Joint Limit Hits (< 0.5°)** | **0** (min margin 4.80°) | 26 hits across 10 trials (min −0.15°) |
| **Raw NASA-TLX (0–10, lower is better)** | **2.13 ± 0.42** (−64.8%, *p* = 0.0105) | 6.04 ± 0.98 |

## Repository Structure

```text
hri-pick-and-place/
├── config/                     # Calibrated board, camera, gripper, and workspace YAMLs
├── tools/                      # Vision, calibration, DH kinematics, planner, shared-control FSM
├── baseline/                   # VR controller manual teleoperation server & launch scripts
├── experiment/                 # 14-layout experiment runner, scenario definitions, joint logger, scoring
├── perception/                 # Synthetic dataset generator, YOLO11 training/eval, unit tests
├── scripts/                    # CAN interface & AgileX PiPER ROS 2 driver scripts
├── quest_app_shared/           # Meta Quest Pro Unity project (Assets, Packages, ProjectSettings)
├── results/                    # Summary CSVs (all_trials.csv, nasa_tlx.csv) & photo-diff script
├── environment.yml             # Conda environment specification
└── requirements-perception.txt # Python perception dependencies
```

## Quick Start

### 1. Environment Setup (Ubuntu 22.04 / ROS 2 Humble)

```bash
conda env create -f environment.yml
conda activate ugrp_hri
pip install -r requirements-perception.txt
```

### 2. Hardware & USB Bridge Setup

```bash
# Bring up 1 Mbps CAN interface and enable AgileX PiPER
bash scripts/can_up.sh
bash scripts/piper_enable.sh
bash scripts/run_driver.sh

# Forward WebSocket ports (8765 video, 8766 input) to Meta Quest Pro over USB
bash tools/quest_usb_connect.sh
```

### 3. Running Shared Control vs. Manual Teleoperation

- **Shared Control:** Launch the vision + FSM + motion planner bridge (`tools/selection_bridge.py` / `experiment/runner.py`) and open the `quest_app_shared` Unity app on Meta Quest Pro.
- **Manual Teleoperation Baseline:** Follow `baseline/OPERATION.md` and run `baseline/server/run_teleop.sh`.

### 4. Running Unit Tests

```bash
pytest perception/tests/
```

## Team & Affiliation

- **Students:** Heonjae Lee, Wootaek Cho, Hyuntae Joo, Taehoon Hwang (DGIST)
- **Advisor:** Prof. Minho Hwang (Department of Robotics and Mechatronics Engineering, DGIST)
