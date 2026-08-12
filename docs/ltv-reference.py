#!/usr/bin/env python3
"""Off-robot check of the LTV gain solver in custom/src/path/ltv.cpp.

Run this after changing ANY of the arithmetic in ltv.cpp, and before running
the robot. A wrong gain table is invisible on the field until it is expensive.

    python docs/ltv-reference.py

No dependencies -- plain Python, no numpy, no scipy, because the machine that
needs to run this is whatever laptop is at the competition.

WHAT IT CHECKS, and why each one catches a different mistake:

  1. The scalar closed form for k1 against value iteration on the same problem.
     Catches an algebra slip in the quadratic root.
  2. Every row of the table, solved two ways: the hand-expanded scalar
     arithmetic that ltv.cpp actually runs, and an honest 2x2 matrix version.
     Catches a mis-expansion of A'PA / B'PA -- the easiest thing to get wrong
     and the hardest to see.
  3. The Riccati residual of each solution. Catches "it converged to something,
     but not to the answer".
  4. Closed-loop eigenvalues at the gains the robot will really use, INCLUDING
     the interpolated points between rows. Anything at or outside the unit
     circle is a controller that will not settle.
  5. The reverse sign flip, the low-speed fade, and continuity at both seams of
     the table. Catches the failure mode trajectory.h warns about: fine in a
     straight line, off the field on the first curve.

Keep the constants below in sync with config/tuning.cpp and ltv.cpp.
"""

import math

# ---- from config/tuning.cpp -------------------------------------------------
QX, QY, QTH = 2.5, 5.0, 2.0        # in, in, rad
RV, RW = 40.0, 2.0                 # in/s, rad/s
DT = 0.01                          # s
PATH_MAX_VEL = 40.0                # in/s

# ---- from ltv.cpp -----------------------------------------------------------
ROWS = 41
V_MIN = 2.0
MAX_ITER = 5000
TOL = 1e-13


# ============================================================================
# The honest matrix form -- deliberately NOT the way ltv.cpp does it
# ============================================================================

def _mul(a, b):
    return [[a[0][0] * b[0][0] + a[0][1] * b[1][0], a[0][0] * b[0][1] + a[0][1] * b[1][1]],
            [a[1][0] * b[0][0] + a[1][1] * b[1][0], a[1][0] * b[0][1] + a[1][1] * b[1][1]]]


def _t(a):
    return [[a[0][0], a[1][0]], [a[0][1], a[1][1]]]


def _sys(v, dt):
    return ([[1.0, v * dt], [0.0, 1.0]], [v * dt * dt / 2.0, dt])


def block2_matrix(v, qy, qth, rw, dt):
    """Value iteration on P in full 2x2 matrix form."""
    A, B = _sys(v, dt)
    Q = [[1.0 / (qy * qy), 0.0], [0.0, 1.0 / (qth * qth)]]
    R = 1.0 / (rw * rw)
    P = [[Q[0][0], 0.0], [0.0, Q[1][1]]]

    for _ in range(MAX_ITER):
        PB = [P[0][0] * B[0] + P[0][1] * B[1], P[1][0] * B[0] + P[1][1] * B[1]]
        s = R + B[0] * PB[0] + B[1] * PB[1]
        BPA = [PB[0] * A[0][0] + PB[1] * A[1][0], PB[0] * A[0][1] + PB[1] * A[1][1]]
        APA = _mul(_t(A), _mul(P, A))
        N = [[Q[0][0] + APA[0][0] - BPA[0] * BPA[0] / s,
              APA[0][1] - BPA[0] * BPA[1] / s],
             [APA[1][0] - BPA[1] * BPA[0] / s,
              Q[1][1] + APA[1][1] - BPA[1] * BPA[1] / s]]
        N[0][1] = N[1][0] = 0.5 * (N[0][1] + N[1][0])
        d = max(abs(N[i][j] - P[i][j]) for i in range(2) for j in range(2))
        scale = 1.0 + max(abs(P[i][j]) for i in range(2) for j in range(2))
        P = N
        if d <= TOL * scale:
            break

    PB = [P[0][0] * B[0] + P[0][1] * B[1], P[1][0] * B[0] + P[1][1] * B[1]]
    s = R + B[0] * PB[0] + B[1] * PB[1]
    K = [(PB[0] * A[0][0] + PB[1] * A[1][0]) / s,
         (PB[0] * A[0][1] + PB[1] * A[1][1]) / s]
    return P, K


def residual(v, qy, qth, rw, dt, P):
    """|P - (Q + A'PA - A'PB(R+B'PB)^-1 B'PA)|, which must be ~0."""
    A, B = _sys(v, dt)
    Q = [[1.0 / (qy * qy), 0.0], [0.0, 1.0 / (qth * qth)]]
    R = 1.0 / (rw * rw)
    PB = [P[0][0] * B[0] + P[0][1] * B[1], P[1][0] * B[0] + P[1][1] * B[1]]
    s = R + B[0] * PB[0] + B[1] * PB[1]
    BPA = [PB[0] * A[0][0] + PB[1] * A[1][0], PB[0] * A[0][1] + PB[1] * A[1][1]]
    APA = _mul(_t(A), _mul(P, A))
    out = 0.0
    for i in range(2):
        for j in range(2):
            q = Q[i][j] if i == j else 0.0
            rhs = q + APA[i][j] - BPA[i] * BPA[j] / s
            out = max(out, abs(P[i][j] - rhs))
    return out


def cl_eigs(v, dt, k2, k3):
    """|eig(A - BK)| -- both must be strictly inside the unit circle."""
    A, B = _sys(v, dt)
    M = [[A[0][0] - B[0] * k2, A[0][1] - B[0] * k3],
         [A[1][0] - B[1] * k2, A[1][1] - B[1] * k3]]
    tr = M[0][0] + M[1][1]
    det = M[0][0] * M[1][1] - M[0][1] * M[1][0]
    disc = tr * tr / 4.0 - det
    if disc >= 0:
        return abs(tr / 2.0 + math.sqrt(disc)), abs(tr / 2.0 - math.sqrt(disc))
    m = math.sqrt(abs(det))
    return m, m


# ============================================================================
# Literal transcription of ltv.cpp
# ============================================================================

def cpp_solve_block1(q, r, dt):
    p = q * 0.5 + math.sqrt(q * q * 0.25 + q * r / (dt * dt))
    return dt * p / (r + p * dt * dt)


def block1_value_iteration(q, r, dt):
    """Independent check on the closed form above."""
    p = q
    for _ in range(200000):
        pn = q + p - (p * dt) * (p * dt) / (r + p * dt * dt)
        if abs(pn - p) <= 1e-14 * (1.0 + abs(p)):
            p = pn
            break
        p = pn
    return dt * p / (r + p * dt * dt)


def cpp_solve_block2(v, qy, qth, rw, dt, p_io):
    a12 = v * dt
    b0 = v * dt * dt * 0.5
    b1 = dt
    q0 = 1.0 / (qy * qy)
    q1 = 1.0 / (qth * qth)
    r = 1.0 / (rw * rw)

    p0, p1, p2 = p_io
    converged = False
    for _ in range(MAX_ITER):
        if converged:
            break
        pb0 = p0 * b0 + p1 * b1
        pb1 = p1 * b0 + p2 * b1
        s = r + b0 * pb0 + b1 * pb1
        if not (s > 0):
            return None
        g0 = pb0
        g1 = pb0 * a12 + pb1
        apa0 = p0
        apa1 = p0 * a12 + p1
        apa2 = a12 * (p0 * a12 + p1) + (p1 * a12 + p2)
        n0 = q0 + apa0 - g0 * g0 / s
        n1 = apa1 - g0 * g1 / s
        n2 = q1 + apa2 - g1 * g1 / s
        d = max(abs(n0 - p0), abs(n1 - p1), abs(n2 - p2))
        scale = 1.0 + abs(p0) + abs(p1) + abs(p2)
        p0, p1, p2 = n0, n1, n2
        if d <= TOL * scale:
            converged = True
    if not converged:
        return None
    pb0 = p0 * b0 + p1 * b1
    pb1 = p1 * b0 + p2 * b1
    s = r + b0 * pb0 + b1 * pb1
    return pb0 / s, (pb0 * a12 + pb1) / s, [p0, p1, p2]


def cpp_table_vmax():
    top = PATH_MAX_VEL * 1.15
    return top if top >= V_MIN + 10.0 else V_MIN + 10.0


def cpp_build_table():
    k1 = cpp_solve_block1(1.0 / QX ** 2, 1.0 / RV ** 2, DT)
    vmax = cpp_table_vmax()
    rows = []
    p = [1.0 / QY ** 2, 0.0, 1.0 / QTH ** 2]      # warm start, as in ltv.cpp
    for i in range(ROWS):
        v = V_MIN + (vmax - V_MIN) * (i / (ROWS - 1))
        out = cpp_solve_block2(v, QY, QTH, RW, DT, p)
        if out is None:
            raise SystemExit("FAIL: row did not solve at v = %.2f in/s" % v)
        k2, k3, p = out
        rows.append((v, k2, k3))
    return k1, rows


def cpp_gains_at(v, k1, rows):
    av = abs(v)
    sign = -1.0 if v < 0 else 1.0
    if av <= V_MIN:
        return k1, rows[0][1] * (av / V_MIN) * sign, rows[0][2]
    vmax = rows[ROWS - 1][0]
    if av >= vmax:
        return k1, rows[ROWS - 1][1] * sign, rows[ROWS - 1][2]
    step = (vmax - V_MIN) / (ROWS - 1)
    i = max(0, min(ROWS - 2, int((av - V_MIN) / step)))
    f = (av - rows[i][0]) / step
    return (k1,
            (rows[i][1] + f * (rows[i + 1][1] - rows[i][1])) * sign,
            rows[i][2] + f * (rows[i + 1][2] - rows[i][2]))


# ============================================================================

def main():
    fails = []
    k1, rows = cpp_build_table()

    # 1 -- the closed form for k1
    k1_ref = block1_value_iteration(1.0 / QX ** 2, 1.0 / RV ** 2, DT)
    rel = abs(k1 - k1_ref) / k1_ref
    print("1. k1 closed form %.10f vs value iteration %.10f   rel %.2e"
          % (k1, k1_ref, rel))
    if rel > 1e-9:
        fails.append("k1 closed form disagrees with value iteration")

    # 2 and 3 -- every row, both ways, plus the residual
    worst_diff = 0.0
    worst_res = 0.0
    for (v, k2, k3) in rows:
        P, K = block2_matrix(v, QY, QTH, RW, DT)
        worst_diff = max(worst_diff,
                         abs(k2 - K[0]) / abs(K[0]),
                         abs(k3 - K[1]) / abs(K[1]))
        worst_res = max(worst_res, residual(v, QY, QTH, RW, DT, P))
    print("2. scalar vs matrix form, worst relative difference over %d rows: %.2e"
          % (len(rows), worst_diff))
    print("3. worst Riccati residual: %.2e" % worst_res)
    if worst_diff > 1e-6:
        fails.append("ltv.cpp's expanded arithmetic disagrees with the matrix form")
    if worst_res > 1e-8:
        fails.append("Riccati residual too large -- not converging to the solution")

    # 4 -- stability at the gains actually used, between rows included
    worst_eig = 0.0
    v = V_MIN
    while v <= rows[-1][0]:
        _, k2, k3 = cpp_gains_at(v, k1, rows)
        e1, e2 = cl_eigs(v, DT, k2, k3)
        worst_eig = max(worst_eig, e1, e2)
        v += 0.37                      # off the row spacing on purpose
    print("4. worst |closed-loop eigenvalue|, interpolated: %.9f" % worst_eig)
    if worst_eig >= 1.0:
        fails.append("closed loop is not stable somewhere in the speed range")

    # 5 -- reverse, fade, seams
    f = cpp_gains_at(30.0, k1, rows)
    r = cpp_gains_at(-30.0, k1, rows)
    ok_rev = (abs(f[1] + r[1]) < 1e-12 and f[0] == r[0] and f[2] == r[2])
    print("5. reverse: k2 %+.6f -> %+.6f, k1/k3 unchanged: %s"
          % (f[1], r[1], ok_rev))
    if not ok_rev:
        fails.append("reverse is not a clean sign flip on k2 alone")

    z = cpp_gains_at(0.0, k1, rows)[1]
    print("   fade to zero at standstill: k2(0) = %.9f" % z)
    if abs(z) > 1e-12:
        fails.append("k2 does not fade to zero at v = 0")

    a = cpp_gains_at(V_MIN - 1e-9, k1, rows)
    b = cpp_gains_at(V_MIN + 1e-9, k1, rows)
    c = cpp_gains_at(rows[-1][0] - 1e-9, k1, rows)
    d = cpp_gains_at(rows[-1][0] + 5.0, k1, rows)
    jump = max(abs(a[1] - b[1]), abs(a[2] - b[2]), abs(c[1] - d[1]), abs(c[2] - d[2]))
    print("   worst discontinuity at the table seams: %.2e" % jump)
    if jump > 1e-6:
        fails.append("the gain table jumps at one of its seams")

    print()
    if fails:
        print("FAILED:")
        for f_ in fails:
            print("  - " + f_)
        raise SystemExit(1)
    print("all checks passed -- ltv.cpp's solver is sound for these tolerances.")
    print("Compare the table below against Routine::PathTest's printout:")
    print("v,k2,k3   (k1 = %.6f, speed-independent)" % k1)
    for i in range(0, ROWS, 8):
        print("%.3f,%.6f,%.6f" % rows[i])


if __name__ == "__main__":
    main()
