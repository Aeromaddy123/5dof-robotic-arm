#!/usr/bin/env python3
"""
G-code Generator — Convert IK joint angles to Arduino G-code commands
Maps joint angles to stepper motor step counts and generates G0/G1 move commands.

G-code dialect (custom, Arduino GRBL-compatible):
  G0 J1:<deg> J2:<deg> J3:<deg> J4:<deg> J5:<deg>   — rapid move
  G1 J1:<deg> J2:<deg> J3:<deg> J4:<deg> J5:<deg> F<speed>  — feed move
  G28   — home all joints
  M3 S<pwm>  — gripper open (PWM)
  M5         — gripper close

Author: AEROMADDY (Kishan Chhari)
"""

import numpy as np
from ik_solver import solve_ik, forward_kinematics
from typing import Generator

# Steps per degree for each joint (accounting for planetary gear ratio)
# NEMA17 base: 200 steps/rev × 16 microsteps = 3200 steps/rev = 8.889 steps/deg
# Planetary gear ratios: J1=5:1, J2=10:1, J3=7:1, J4=5:1, J5=3:1
GEAR_RATIOS = [5, 10, 7, 5, 3]
BASE_STEPS_PER_DEG = 200 * 16 / 360.0  # 8.889 steps/deg (no gearing)
STEPS_PER_DEG = [BASE_STEPS_PER_DEG * g for g in GEAR_RATIOS]


def angles_to_steps(angles_deg: np.ndarray) -> list[int]:
    """Convert joint angles (degrees) to stepper step counts."""
    return [int(round(angles_deg[i] * STEPS_PER_DEG[i])) for i in range(5)]


def gcode_rapid(angles_deg: np.ndarray) -> str:
    """G0 — rapid move to joint angles."""
    a = angles_deg
    return (f"G0 J1:{a[0]:.2f} J2:{a[1]:.2f} J3:{a[2]:.2f} "
            f"J4:{a[3]:.2f} J5:{a[4]:.2f}")


def gcode_feed(angles_deg: np.ndarray, feedrate_dps: float = 30.0) -> str:
    """G1 — controlled feed move to joint angles at feedrate (deg/s)."""
    a = angles_deg
    return (f"G1 J1:{a[0]:.2f} J2:{a[1]:.2f} J3:{a[2]:.2f} "
            f"J4:{a[3]:.2f} J5:{a[4]:.2f} F{feedrate_dps:.1f}")


def gcode_home() -> str:
    return "G28"


def gcode_gripper_open(pwm: int = 1800) -> str:
    return f"M3 S{pwm}"


def gcode_gripper_close() -> str:
    return "M5"


def gcode_dwell(ms: int) -> str:
    return f"G4 P{ms}"


def trajectory_gcode(waypoints_xyz: list[np.ndarray],
                     feedrate_dps: float = 20.0,
                     seed: np.ndarray = None) -> Generator[str, None, None]:
    """
    Generate G-code for a sequence of Cartesian waypoints.
    Uses IK at each waypoint, interpolates joint space.

    Yields G-code strings one at a time.
    """
    if seed is None:
        seed = np.zeros(5)

    current = seed.copy()

    for i, target_xyz in enumerate(waypoints_xyz):
        angles = solve_ik(target_xyz, seed_angles_deg=current)
        if angles is None:
            yield f"; ERROR: Waypoint {i} unreachable ({target_xyz})"
            continue
        yield gcode_feed(angles, feedrate_dps)
        current = angles.copy()


def pick_and_place_routine(pick_xyz: np.ndarray,
                            place_xyz: np.ndarray,
                            hover_height: float = 50.0) -> list[str]:
    """
    Generate a complete pick-and-place G-code sequence:
    1. Move to hover above pick
    2. Descend to pick
    3. Close gripper
    4. Ascend to hover
    5. Move to hover above place
    6. Descend to place
    7. Open gripper
    8. Ascend to hover
    """
    pick_hover  = pick_xyz  + np.array([0, 0, hover_height])
    place_hover = place_xyz + np.array([0, 0, hover_height])

    cmds = ["; === Pick and Place Routine ==="]
    for line in trajectory_gcode([pick_hover, pick_xyz], feedrate_dps=25):
        cmds.append(line)
    cmds.append(gcode_dwell(200))
    cmds.append(gcode_gripper_close())
    cmds.append(gcode_dwell(500))
    for line in trajectory_gcode([pick_hover, place_hover, place_xyz], feedrate_dps=25):
        cmds.append(line)
    cmds.append(gcode_dwell(200))
    cmds.append(gcode_gripper_open())
    cmds.append(gcode_dwell(500))
    for line in trajectory_gcode([place_hover], feedrate_dps=30):
        cmds.append(line)
    cmds.append("; === Done ===")
    return cmds


if __name__ == "__main__":
    import argparse, sys

    parser = argparse.ArgumentParser(description="Robotic Arm G-code Generator")
    parser.add_argument("--pick",  required=True, help="Pick  XYZ 'x,y,z' mm")
    parser.add_argument("--place", required=True, help="Place XYZ 'x,y,z' mm")
    parser.add_argument("--output", default="-", help="Output file (- for stdout)")
    args = parser.parse_args()

    pick_xyz  = np.array(list(map(float, args.pick.split(","))))
    place_xyz = np.array(list(map(float, args.place.split(","))))

    cmds = pick_and_place_routine(pick_xyz, place_xyz)

    out = sys.stdout if args.output == "-" else open(args.output, "w")
    for cmd in cmds:
        print(cmd, file=out)
    if args.output != "-":
        out.close()
        print(f"G-code written to {args.output}")
