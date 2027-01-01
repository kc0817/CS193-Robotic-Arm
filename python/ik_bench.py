# inverse kinematics timing benchmark for arm.urdf: ikpy vs calc_ik in analytic_ik.py
# run from the repo root (takes about 40 seconds): uv run python python/ik_bench.py
#
# RESULTS (2026-12-30, ikpy 4.5.0, mujoco-integration branch)
# both solvers get the same 50 motions (5 per level). linear = pitch held, pitch = position held
# reached = final pose within 1 mm and 1 degree of the target; misses are included in the times
#
# ===== ikpy (median of 5 repeats per motion) =====
# solve time           avg dt    median dt        min        max  reached
# 0.05 m          175.6498 ms  254.4554 ms    10.0291   316.3517     3/5
# 0.1625 m         82.8346 ms   26.2834 ms    10.0973   313.6740     3/5
# 0.275 m          20.2980 ms   12.2653 ms     6.4886    59.3414     4/5
# 0.3875 m         27.0498 ms   16.0088 ms     9.7316    74.6788     4/5
# 0.5 m            87.2212 ms   30.9181 ms     8.6747   307.0748     3/5
# 5 deg            76.0665 ms   11.4573 ms     7.3610   337.7362     4/5
# 15 deg           12.2160 ms    9.5813 ms     7.7291    22.8670     5/5
# 25 deg          106.7488 ms   11.8195 ms     8.5130   488.7802     4/5
# 35 deg           77.6815 ms   17.5674 ms    10.6869   327.2155     4/5
# 45 deg          137.9145 ms   90.7616 ms     9.3458   291.9366     4/5
# all linear       78.6107 ms   23.2074 ms     6.4886   316.3517    17/25
# all pitch        82.1255 ms   13.0320 ms     7.3610   488.7802    21/25
# overall          80.3681 ms   15.7460 ms     6.4886   488.7802    38/50
# error               avg pos   median pos      max pos     avg angle  median angle     max angle
# 0.05 m              8.19 mm     0.176 mm        36 mm    0.0408 deg   0.00205 deg     0.147 deg
# 0.1625 m            4.33 mm   0.00096 mm      14.8 mm    0.0286 deg  3.09e-06 deg     0.101 deg
# 0.275 m             27.2 mm  0.000625 mm       136 mm      3.93 deg  1.31e-06 deg      19.7 deg
# 0.3875 m            31.7 mm  0.000239 mm       158 mm      8.95 deg  7.41e-07 deg      44.7 deg
# 0.5 m               72.1 mm  0.000826 mm       336 mm      12.2 deg  2.67e-06 deg      37.5 deg
# 5 deg              0.787 mm  0.000101 mm      3.93 mm   0.00412 deg  7.69e-07 deg    0.0206 deg
# 15 deg          0.000226 mm  8.34e-05 mm  0.000465 mm  6.85e-07 deg   4.9e-07 deg  1.83e-06 deg
# 25 deg             0.979 mm  5.33e-05 mm      4.89 mm   0.00362 deg  4.18e-07 deg    0.0181 deg
# 35 deg             0.578 mm  4.44e-05 mm      2.89 mm   0.00178 deg  2.94e-07 deg   0.00891 deg
# 45 deg              3.82 mm    0.0204 mm      18.5 mm   0.00468 deg  0.000175 deg    0.0183 deg
# all linear          28.7 mm  0.000655 mm       336 mm      5.02 deg  2.67e-06 deg      44.7 deg
# all pitch           1.23 mm  0.000101 mm      18.5 mm   0.00284 deg   4.9e-07 deg    0.0206 deg
# overall               15 mm   0.00021 mm       336 mm      2.51 deg  1.16e-06 deg      44.7 deg
#
# ===== analytic_ik (median of 1000 repeats per motion) =====
# solve time           avg dt    median dt        min        max  reached
# 0.05 m            0.0095 ms    0.0081 ms     0.0078     0.0151     5/5
# 0.1625 m          0.0096 ms    0.0083 ms     0.0080     0.0154     5/5
# 0.275 m           0.0123 ms    0.0148 ms     0.0083     0.0150     5/5
# 0.3875 m          0.0094 ms    0.0082 ms     0.0078     0.0145     5/5
# 0.5 m             0.0099 ms    0.0085 ms     0.0080     0.0153     5/5
# 5 deg             0.0113 ms    0.0088 ms     0.0085     0.0153     5/5
# 15 deg            0.0121 ms    0.0145 ms     0.0081     0.0153     5/5
# 25 deg            0.0120 ms    0.0145 ms     0.0079     0.0151     5/5
# 35 deg            0.0097 ms    0.0085 ms     0.0078     0.0153     5/5
# 45 deg            0.0082 ms    0.0083 ms     0.0078     0.0085     5/5
# all linear        0.0102 ms    0.0083 ms     0.0078     0.0154    25/25
# all pitch         0.0107 ms    0.0085 ms     0.0078     0.0153    25/25
# overall           0.0104 ms    0.0085 ms     0.0078     0.0154    50/50
# error               avg pos   median pos      max pos     avg angle  median angle     max angle
# 0.05 m          4.25e-14 mm  4.16e-14 mm  6.21e-14 mm   1.3e-14 deg  1.42e-14 deg  1.62e-14 deg
# 0.1625 m        3.08e-14 mm  3.47e-14 mm  6.36e-14 mm  1.38e-14 deg  1.15e-14 deg  3.22e-14 deg
# 0.275 m         1.02e-13 mm  1.24e-13 mm  1.45e-13 mm  1.21e-14 deg  1.31e-14 deg  1.43e-14 deg
# 0.3875 m        8.26e-14 mm  6.21e-14 mm  1.71e-13 mm   1.3e-14 deg  1.07e-14 deg  2.65e-14 deg
# 0.5 m           8.52e-14 mm  7.47e-14 mm   1.5e-13 mm  1.53e-14 deg  1.31e-14 deg  3.71e-14 deg
# 5 deg           9.93e-14 mm  7.08e-14 mm  2.36e-13 mm  1.32e-14 deg  1.42e-14 deg  1.91e-14 deg
# 15 deg          6.88e-14 mm  7.41e-14 mm  1.04e-13 mm  7.62e-15 deg  6.36e-15 deg  1.86e-14 deg
# 25 deg          8.32e-14 mm  6.95e-14 mm  1.27e-13 mm  8.56e-15 deg  7.79e-15 deg   1.2e-14 deg
# 35 deg          8.02e-14 mm  7.47e-14 mm  1.13e-13 mm  1.25e-14 deg  1.09e-14 deg  2.04e-14 deg
# 45 deg          7.63e-14 mm  7.85e-14 mm  1.24e-13 mm  9.89e-15 deg  7.11e-15 deg  2.32e-14 deg
# all linear      6.86e-14 mm  6.21e-14 mm  1.71e-13 mm  1.34e-14 deg  1.25e-14 deg  3.71e-14 deg
# all pitch       8.16e-14 mm  7.41e-14 mm  2.36e-13 mm  1.03e-14 deg     9e-15 deg  2.32e-14 deg
# overall         7.51e-14 mm  6.87e-14 mm  2.36e-13 mm  1.19e-14 deg  1.12e-14 deg  3.71e-14 deg

import time, warnings
import numpy as np
from scipy.optimize import least_squares
from ikpy.chain import Chain
from analytic_ik import calc_fk, calc_ik

warnings.filterwarnings("ignore")
chain = Chain.from_urdf_file("arm.urdf")
B = np.array([l.bounds for l in chain.links[1:6]], float)  # t, s, e, wp, wr limits


def full(q):
    return np.r_[0, q, 0]


def pose(q):
    """ikpy FK: tip position, tip direction, elevation angle in degrees"""
    T = chain.forward_kinematics(full(q))
    z = T[:3, 2]
    return T[:3, 3], z, np.degrees(np.arctan2(z[2], np.hypot(z[0], z[1])))


def motion(rng, dist, dpitch):
    """Random start and a goal known to be reachable (untimed). Returns start and goal joint angles.
    The goal joints come from a root solve on FK, so neither benchmarked solver picks the targets.
    Uses calc_fk because it's much faster than ikpy's FK and gives the same poses."""
    while True:
        q0 = rng.uniform(B[:, 0], B[:, 1])
        p0, _, a0 = pose(q0)
        if p0[2] < 0 or abs(a0) > 80:
            continue
        u = rng.normal(size=3)
        u /= np.linalg.norm(u)
        p1 = p0 + dist * u
        a1 = a0 + dpitch * rng.choice([-1, 1])
        if p1[2] < 0 or abs(a1) > 80 or np.linalg.norm(p1 - [0, 0, .0994]) > .43:
            continue

        def f(x):
            p, pitch = calc_fk(x)  # pitch is from vertical, a1 is from horizontal
            return np.r_[p - p1, np.arctan2(np.cos(pitch), abs(np.sin(pitch))) - np.radians(a1)]
        for _ in range(4):
            r = least_squares(f, rng.uniform(B[:4, 0], B[:4, 1]), bounds=B[:4].T)
            if np.abs(r.fun).max() < 1e-6:
                return q0, np.r_[r.x, q0[4]]


# each make_* function prepares the inputs (untimed) and returns the bare solver call to be timed
def make_ikpy(q0, goal):
    p, z, _ = pose(goal)
    start = full(q0)
    return lambda: chain.inverse_kinematics(target_position=p, target_orientation=z,
                                            orientation_mode="Z", initial_position=start)


def make_analytic(q0, goal):
    p, _, _ = pose(goal)
    pitch = float(np.sum(goal[1:4]))  # calc_ik measures pitch from vertical
    start = q0[:4]
    return lambda: calc_ik(p, pitch, start)


def joints(result, q0):
    """Convert either solver's output to 5 joint angles"""
    return result[1:6] if len(result) == 7 else np.r_[result, q0[4]]


def measure(make, reps, q0, goal):
    """Time one motion. Returns (ms, position error in mm, angle error in degrees); errors are nan if no solution"""
    solve, t = make(q0, goal), []
    for _ in range(reps):
        s = time.perf_counter()
        r = solve()
        t.append(time.perf_counter() - s)
    ms = np.median(t) * 1e3
    if r is None:
        return ms, np.nan, np.nan
    (P, Z, _), (p, z, _) = pose(joints(r, q0)), pose(goal)
    return ms, np.linalg.norm(P - p) * 1e3, np.degrees(2 * np.arcsin(min(np.linalg.norm(Z - z) / 2, 1)))


def run(name, make, reps, tests):
    print(f"\n===== {name} (median of {reps} repeats per motion) =====")
    rows, totals = [], []
    for kind, levels in tests:
        group = [(level, np.array([measure(make, reps, *m) for m in motions])) for level, motions in levels]
        rows += group
        totals.append((f"all {kind}", np.vstack([d for _, d in group])))
    rows += totals + [("overall", np.vstack([d for _, d in totals]))]

    print(f"{'solve time':<14}{'avg dt':>13}{'median dt':>13}{'min':>11}{'max':>11}{'reached':>9}")
    for label, d in rows:
        ms = d[:, 0]
        ok = np.sum((d[:, 1] < 1) & (d[:, 2] < 1))
        print(f"{label:<14}{ms.mean():>10.4f} ms{np.median(ms):>10.4f} ms{ms.min():>11.4f}{ms.max():>11.4f}{ok:>6}/{len(d)}")

    print(f"{'error':<14}{'avg pos':>13}{'median pos':>13}{'max pos':>13}{'avg angle':>14}{'median angle':>14}{'max angle':>14}")
    for label, d in rows:
        solved = d[~np.isnan(d[:, 1])]  # motions with no solution have no error to measure
        line = f"{label:<14}"
        for col, unit, w in ((1, "mm", 10), (2, "deg", 10)):
            e = solved[:, col]
            for v in (e.mean(), np.median(e), e.max()) if len(e) else (np.nan,) * 3:
                line += f"{v:>{w}.3g} {unit}"
        print(line + (f"  ({len(d) - len(solved)} no solution)" if len(solved) < len(d) else ""))


def make_tests(kind, unit, levels, to_move, n=5):
    out = []
    for lv in levels:
        rng = np.random.default_rng([1, int(lv * 1e4)])
        out.append((f"{lv:g} {unit}", [motion(rng, *to_move(lv)) for _ in range(n)]))
    return kind, out


if __name__ == "__main__":
    # both solvers get exactly the same motions
    tests = [make_tests("linear", "m", np.linspace(.05, .5, 5), lambda d: (d, 0)),
             make_tests("pitch", "deg", np.linspace(5, 45, 5), lambda a: (0, a))]
    for make in (make_ikpy, make_analytic):  # warm up
        for _ in range(5):
            make(*tests[0][1][0][1][0])()
    run("ikpy", make_ikpy, 5, tests)
    run("analytic_ik", make_analytic, 1000, tests)
