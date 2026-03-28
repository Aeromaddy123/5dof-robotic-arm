#!/usr/bin/env python3
"""
5-DOF Robotic Arm — Inverse Kinematics Solver
Geometric IK for joints 1–3, Jacobian pseudo-inverse for joints 4–5.

DH Parameters:
  Joint | a(mm) | d(mm) | alpha(deg) | theta(var)
    1   |   0   |  120  |     90     |  θ1
    2   | 250   |   0   |      0     |  θ2
    3   | 210   |   0   |      0     |  θ3
    4   |   0   |   0   |     90     |  θ4
    5   |   0   |  80   |      0     |  θ5

Author: AEROMADDY (Kishan Chhari)
"""

import numpy as np
import argparse

# ── DH Parameters ─────────────────────────────────────────────────────────────
# Each row: [a_mm, d_mm, alpha_rad]
DH = np.array([
    [  0,   120, np.pi/2],   # J1 waist
    [250,     0, 0       ],   # J2 shoulder
    [210,     0, 0       ],   # J3 elbow
    [  0,     0, np.pi/2],   # J4 wrist pitch
    [  0,    80, 0       ],   # J5 wrist roll
])

DEG = np.degrees
RAD = np.radians

# Joint limits [deg]
JOINT_LIMITS = np.array([
    [-170, 170],   # J1
    [ -90,  90],   # J2
    [ -135, 135],  # J3
    [ -90,  90],   # J4
    [-180, 180],   # J5
])


def dh_matrix(a, d, alpha, theta):
    """Build 4×4 homogeneous transform from DH parameters."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct,  -st*ca,  st*sa, a*ct],
        [st,   ct*ca, -ct*sa, a*st],
        [ 0,      sa,     ca,    d],
        [ 0,       0,      0,    1]
    ])


def forward_kinematics(joint_angles_deg: np.ndarray) -> np.ndarray:
    """
    Compute end-effector 4×4 homogeneous transform from joint angles.
    joint_angles_deg: array of 5 angles in degrees.
    Returns 4×4 transform matrix.
    """
    T = np.eye(4)
    for i in range(5):
        a, d, alpha = DH[i]
        theta = RAD(joint_angles_deg[i])
        T = T @ dh_matrix(a, d, alpha, theta)
    return T


def geometric_ik_3dof(px, py, pz) -> tuple[float, float, float] | None:
    """
    Geometric IK for joints 1–3 (position only).
    Returns (θ1, θ2, θ3) in degrees or None if unreachable.
    """
    a1, d1 = DH[0][0], DH[0][1]
    a2     = DH[1][0]
    a3     = DH[2][0]

    # J1: waist rotation (XY plane)
    theta1 = np.arctan2(py, px)

    # Project onto reach plane
    r  = np.sqrt(px**2 + py**2)
    pz_adj = pz - d1   # subtract base height

    # Check reachability
    D = (r**2 + pz_adj**2 - a2**2 - a3**2) / (2 * a2 * a3)
    if abs(D) > 1.0:
        return None  # Unreachable

    # J3: elbow (elbow-up configuration)
    theta3 = np.arctan2(-np.sqrt(1 - D**2), D)

    # J2: shoulder
    theta2 = np.arctan2(pz_adj, r) - np.arctan2(
        a3 * np.sin(theta3),
        a2 + a3 * np.cos(theta3)
    )

    return DEG(theta1), DEG(theta2), DEG(theta3)


def jacobian_ik(current_angles_deg: np.ndarray,
                target_xyz: np.ndarray,
                max_iter: int = 200,
                tol: float = 0.5) -> np.ndarray | None:
    """
    Full 5-DOF IK using Jacobian pseudo-inverse (numerical).
    Falls back to full Jacobian when geometric solution needs wrist refinement.
    """
    q = RAD(current_angles_deg.copy())

    for _ in range(max_iter):
        T = forward_kinematics(DEG(q))
        pos = T[:3, 3]
        err = target_xyz - pos

        if np.linalg.norm(err) < tol:
            angles_deg = DEG(q)
            # Clamp to joint limits
            for i in range(5):
                angles_deg[i] = np.clip(angles_deg[i],
                                        JOINT_LIMITS[i][0],
                                        JOINT_LIMITS[i][1])
            return angles_deg

        # Numerical Jacobian (position only, 3×5)
        J = np.zeros((3, 5))
        eps = 1e-4
        for j in range(5):
            q_plus = q.copy(); q_plus[j] += eps
            pos_plus = forward_kinematics(DEG(q_plus))[:3, 3]
            J[:, j] = (pos_plus - pos) / eps

        # Damped least-squares
        lam = 0.01
        dq = J.T @ np.linalg.inv(J @ J.T + lam**2 * np.eye(3)) @ err
        q += 0.5 * dq

    return None  # Did not converge


def solve_ik(target_xyz: np.ndarray,
             seed_angles_deg: np.ndarray = None) -> np.ndarray | None:
    """
    Main IK entry point.
    1. Geometric IK for J1–J3
    2. Jacobian refinement for J4–J5
    Returns joint angles in degrees or None if unreachable.
    """
    x, y, z = target_xyz

    geom = geometric_ik_3dof(x, y, z)
    if geom is None:
        print(f"Target ({x:.1f}, {y:.1f}, {z:.1f}) mm is unreachable")
        return None

    init_angles = np.array([geom[0], geom[1], geom[2], 0.0, 0.0])
    result = jacobian_ik(init_angles, target_xyz)
    return result


def main():
    parser = argparse.ArgumentParser(description="5-DOF IK Solver")
    parser.add_argument("--target", required=True,
                        help="Target position 'x,y,z' in mm (e.g. '300,150,200')")
    parser.add_argument("--visualize", action="store_true",
                        help="Show 3D arm visualisation (requires matplotlib)")
    args = parser.parse_args()

    xyz = np.array(list(map(float, args.target.split(","))))
    print(f"Solving IK for target: {xyz} mm")

    angles = solve_ik(xyz)
    if angles is None:
        print("IK failed — target unreachable")
        return

    print("\nJoint angles (degrees):")
    labels = ["J1 Waist", "J2 Shoulder", "J3 Elbow", "J4 Wrist P.", "J5 Wrist R."]
    for label, angle in zip(labels, angles):
        print(f"  {label:16s}: {angle:+7.2f}°")

    T = forward_kinematics(angles)
    achieved = T[:3, 3]
    error = np.linalg.norm(xyz - achieved)
    print(f"\nAchieved position: ({achieved[0]:.1f}, {achieved[1]:.1f}, {achieved[2]:.1f}) mm")
    print(f"Position error:    {error:.3f} mm")

    if args.visualize:
        try:
            import matplotlib.pyplot as plt
            from mpl_toolkits.mplot3d import Axes3D
            fig = plt.figure(figsize=(8,8))
            ax  = fig.add_subplot(111, projection='3d')
            pts = [np.zeros(3)]
            T_acc = np.eye(4)
            for i in range(5):
                a, d, alpha = DH[i]
                theta = RAD(angles[i])
                T_acc = T_acc @ dh_matrix(a, d, alpha, theta)
                pts.append(T_acc[:3, 3])
            pts = np.array(pts)
            ax.plot(pts[:,0], pts[:,1], pts[:,2], 'bo-', linewidth=3, markersize=8)
            ax.scatter(*xyz, color='red', s=100, zorder=5, label='Target')
            ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)'); ax.set_zlabel('Z (mm)')
            ax.legend(); ax.set_title('5-DOF Arm IK Solution')
            plt.tight_layout(); plt.show()
        except ImportError:
            print("matplotlib not installed — skipping visualisation")

if __name__ == "__main__":
    main()
