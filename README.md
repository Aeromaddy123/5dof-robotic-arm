# 🦿 5-DOF Industrial Robotic Arm

> Custom planetary-gear robotic arm with NEMA stepper motors, DRV8825 PCB, and a Python IK → G-code execution pipeline. ±0.5mm positional repeatability.

![DOF](https://img.shields.io/badge/DOF-5%20Axis-blue)
![Gears](https://img.shields.io/badge/Gears-Custom%20Planetary-orange)
![Precision](https://img.shields.io/badge/Repeatability-%C2%B10.5mm-green)
![Status](https://img.shields.io/badge/Status-Active-brightgreen)

---

## 📌 Overview

Industrial pick-and-place robotic arm designed for high-torque, high-precision applications. Unlike hobby arms that use direct-drive servos, this arm uses **custom-designed planetary gear systems** at each joint — dramatically increasing torque density while maintaining positional accuracy.

The control pipeline: define end-effector positions in Cartesian space → Python IK solver converts to joint angles → G-code generated → sent to Arduino Mega running GRBL-style step/direction control.

---

## ⚡ Key Specs

| Parameter | Value |
|-----------|-------|
| Degrees of freedom | 5 (waist, shoulder, elbow, wrist pitch, wrist roll) |
| Gear system | Custom planetary gearbox (custom-designed, 3D printed + metal inserts) |
| Actuators | NEMA 17 stepper motors × 5 |
| Drivers | DRV8825 × 5 on custom 2-layer PCB |
| Positional repeatability | ±0.5mm |
| Reach | ~600mm |
| Payload | ~1.5kg at full extension |
| End effector | Parallel-jaw gripper (servo-actuated) |
| Control | Python IK → G-code → Arduino Mega |
| Power | 24V 10A SMPS |

---

## 🧮 Kinematics

DH Parameters (Denavit-Hartenberg convention):

| Joint | a (mm) | d (mm) | α (deg) | θ (variable) |
|-------|--------|--------|---------|--------------|
| 1 (Waist)    | 0   | 120 | 90  | θ1 |
| 2 (Shoulder) | 250 | 0   | 0   | θ2 |
| 3 (Elbow)    | 210 | 0   | 0   | θ3 |
| 4 (Wrist P.) | 0   | 0   | 90  | θ4 |
| 5 (Wrist R.) | 0   | 80  | 0   | θ5 |

Inverse kinematics solved geometrically (closed-form) for joints 1–3, numerical (Jacobian pseudo-inverse) for joints 4–5.

---

## 🏗️ System Architecture

```
User Input (target XYZ + orientation)
           │
    ┌──────▼──────────────────────┐
    │  Python IK Solver           │
    │  • Forward kinematics (DH)  │
    │  • Geometric IK (J1–J3)     │
    │  • Jacobian IK  (J4–J5)     │
    │  • Trajectory interpolation │
    └──────┬──────────────────────┘
           │  G-code (G0/G1 moves)
    ┌──────▼──────────────────────┐
    │  Serial → Arduino Mega      │
    │  GRBL-style step/dir logic  │
    │  Acceleration profile       │
    └──────┬──────────────────────┘
           │  STEP/DIR pulses × 5
    ┌──────▼──────────────────────┐
    │  Custom PCB (DRV8825 × 5)   │
    │  Microstepping: 1/16        │
    └──────┬──────────────────────┘
           │
    5× NEMA 17 + Planetary Gearbox
```

---

## 🔧 Hardware Components

| Component | Part | Purpose |
|-----------|------|---------|
| Microcontroller | Arduino Mega 2560 | Step/dir generation + G-code parsing |
| Stepper Driver | DRV8825 × 5 | Microstepping motor control |
| Motors | NEMA 17 (2.5A) × 5 | Joint actuation |
| Gearbox | Custom planetary (3D printed) | Torque multiplication |
| PCB | Custom 2-layer (KiCAD) | DRV8825 breakout + power distribution |
| Power | 24V 10A SMPS | Motor power |
| Logic | 5V from LM2596 buck converter | Arduino + drivers logic |
| Gripper | MG996R servo | End effector |
| Chassis | 6061 aluminium + 3D printed PLA | Structural frame |
| Limit switches | Micro switches × 5 | Homing |

---

## 📁 Repository Structure

```
5dof-robotic-arm/
├── firmware/
│   └── arm_controller/
│       ├── arm_controller.ino    # Step/dir G-code interpreter
│       └── kinematics.h          # Forward kinematics (optional onboard)
├── python/
│   ├── ik_solver.py              # Inverse kinematics + trajectory
│   ├── gcode_generator.py        # IK output → G-code string
│   └── serial_runner.py          # Send G-code to Arduino via serial
├── pcb/
│   └── drv8825_pcb_notes.md     # PCB design notes + KiCAD export
├── cad/
│   └── planetary_gear_notes.md  # Gear design calculations
└── README.md
```

---

## 💻 Setup

### Arduino
```bash
# Open arm_controller.ino in Arduino IDE
# Board: Arduino Mega 2560
# Upload
```

### Python (IK + G-code pipeline)
```bash
pip3 install numpy scipy pyserial matplotlib

# Move to target position
python3 python/serial_runner.py --target "300,150,200" --port /dev/cu.usbserial-0001

# Simulate trajectory (no hardware)
python3 python/ik_solver.py --target "300,150,200" --visualize
```

---

## 📜 License
MIT License — Free to use, modify, and distribute.

---

*Built by [AEROMADDY](https://aeromaddy123.github.io) — Kishan Chhari*
