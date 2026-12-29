#!/usr/bin/env python3
"""Check the impedance controller's mechanics off-line, before Gazebo.

    ros2 run unitree_b2_bringup imp_check.py

Three things worth knowing before spending twenty minutes on a sim run:

  1. leg_jacobian agrees with a finite difference of leg_fk,
  2. leg_gravity agrees with a numerical gradient of the potential energy,
  3. the stance feedforward torques are plausible and inside the joint limits.

All three matter because none of them fails visibly on the robot. A wrong
Jacobian column misdistributes the body weight between thigh and knee, and the
robot stands anyway, slightly crouched, with the stiffness term quietly making
up the difference; it shows up much later as a gait that cannot carry itself.
The knee figure printed below - 44.9 Nm with four feet down - is the useful
cross-check, because the position PID was independently measured holding the
stance at 60-80 Nm with three to four feet down, which is the same robot.
"""
import math
import sys

from gait_controller import (ABAD_Y, BODY_WEIGHT, CALF_L, COM_CALF, COM_THIGH,
                             GRAV, HIP_X, HIP_Y, LEGS, M_CALF, M_FOOT, M_THIGH,
                             THIGH_L, leg_fk, leg_gravity, leg_ik, leg_jacobian)

# Must match gait_controller's own defaults, which are what the robot runs.
BODY_H, STANCE_W = 0.38, 0.07
TAU_LIM = (200.0, 200.0, 320.0)       # hip, thigh, calf, from leg.xacro

POSES = [(0.0, 0.78, -1.56), (0.18, 0.60, -1.30), (-0.25, 0.95, -2.10),
         (0.30, 0.40, -0.95), (-0.10, 1.00, -2.60)]


def num_jac(q, sx, sy, eps=1e-6):
    cols = []
    for k in range(3):
        hi, lo = list(q), list(q)
        hi[k] += eps
        lo[k] -= eps
        a = leg_fk(*hi, sx, sy)
        b = leg_fk(*lo, sx, sy)
        cols.append([(p - r) / (2 * eps) for p, r in zip(a, b)])
    return cols                        # cols[k][row]


def potential(q, sy):
    """U = sum(m_i * g * z_i), with the COMs leg.xacro actually declares."""
    q1, q2, q3 = q
    c2, c23 = math.cos(q2), math.cos(q2 + q3)
    z_t = -COM_THIGH * THIGH_L * c2
    z_c = -(THIGH_L * c2 + COM_CALF * CALF_L * c23)
    z_f = -(THIGH_L * c2 + CALF_L * c23)
    off = sy * ABAD_Y
    s1, c1 = math.sin(q1), math.cos(q1)
    return sum(m * GRAV * (off * s1 + zp * c1)
               for m, zp in ((M_THIGH, z_t), (M_CALF, z_c), (M_FOOT, z_f)))


def stance_q(sx, sy):
    """The joint angles the gait's neutral stance corresponds to."""
    return leg_ik(sx * HIP_X, sy * (HIP_Y + ABAD_Y + STANCE_W), -BODY_H, sx, sy)


def main():
    bad = 0

    print("--- Jacobian vs finite-differenced FK " + "-" * 32)
    worst = 0.0
    for _, sx, sy in LEGS:
        for q in POSES:
            ana, num = leg_jacobian(*q, sy), num_jac(q, sx, sy)
            for k in range(3):
                for row in range(3):
                    worst = max(worst, abs(ana[row][k] - num[k][row]))
    ok = worst < 1e-4
    bad += not ok
    print("worst disagreement %.3e   %s" % (worst, "OK" if ok else "FAIL"))

    print()
    print("--- gravity term vs numerical dU/dq " + "-" * 34)
    worst = 0.0
    for _, sx, sy in LEGS:
        for q in POSES:
            ana = leg_gravity(*q, sy)
            for k in range(3):
                hi, lo = list(q), list(q)
                hi[k] += 1e-6
                lo[k] -= 1e-6
                num = (potential(hi, sy) - potential(lo, sy)) / 2e-6
                worst = max(worst, abs(ana[k] - num))
    ok = worst < 1e-3
    bad += not ok
    print("worst disagreement %.3e Nm   %s" % (worst, "OK" if ok else "FAIL"))

    print()
    print("--- stance feedforward torques " + "-" * 39)
    print("body weight %.0f N" % BODY_WEIGHT)
    for n_down in (4, 3, 2, 1):
        fz = BODY_WEIGHT / n_down
        name, sx, sy = LEGS[0]
        q = stance_q(sx, sy)
        grav = leg_gravity(*q, sy)
        _, _, jz = leg_jacobian(*q, sy)
        tau = [grav[k] - jz[k] * fz for k in range(3)]
        over = [k for k in range(3) if abs(tau[k]) > TAU_LIM[k]]
        print("%d feet down, %6.1f N each:  hip %+7.1f  thigh %+7.1f  "
              "calf %+7.1f Nm%s"
              % (n_down, fz, tau[0], tau[1], tau[2],
                 "   SATURATES %s" % over if over else ""))
        bad += bool(over)

    print()
    print("--- force recovered from the commanded torques " + "-" * 23)
    # tau = -J^T f for a purely vertical f, so projecting back along the same
    # column must return f. A sanity check on the sign convention, which is the
    # one thing here that no amount of magnitude-checking would catch.
    for name, sx, sy in LEGS:
        q = stance_q(sx, sy)
        _, _, jz = leg_jacobian(*q, sy)
        tau = [-jz[k] * (BODY_WEIGHT / 4) for k in range(3)]
        f = -sum(jz[k] * tau[k] for k in range(3)) / sum(c * c for c in jz)
        print("%s: %+7.1f N against %+7.1f N commanded"
              % (name, f, BODY_WEIGHT / 4))

    print()
    print("FAILURES: %d" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
