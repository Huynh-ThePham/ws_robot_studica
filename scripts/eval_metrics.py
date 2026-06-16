#!/usr/bin/env python3
"""Compute VIO accuracy metrics from two TUM trajectories (est vs ground truth).

This mirrors the metrics OpenVINS' ov_eval prints, but in one self-contained,
parseable step so a comparison harness can aggregate many runs:

  * ATE  -- Absolute Trajectory Error after SE(3) Umeyama alignment (no scale,
            because a metric VIO must not be scale-corrected). Reports position
            RMSE (m) and orientation RMSE (deg).
  * RPE  -- Relative Pose Error over fixed *distance* segments (8/16/.. m of GT
            arclength), like ov_eval. Reports the median position (m) and
            orientation (deg) error per segment. RPE is invariant to the global
            alignment, so it is computed on the raw (unaligned) poses.

est is associated to GT by nearest timestamp (within --max-dt seconds).

Usage:
  eval_metrics.py EST.txt GT.txt                      # human-readable
  eval_metrics.py EST.txt GT.txt --csv --tag baseline,1   # one CSV row
  eval_metrics.py EST.txt GT.txt --csv --header           # print CSV header only
"""

from __future__ import annotations

import argparse
import sys

import numpy as np

SEGMENTS = [8.0, 16.0, 24.0, 32.0, 40.0]
CSV_FIELDS = (
    ["ate_pos_rmse_m", "ate_ori_rmse_deg", "n_pairs", "gt_path_m", "est_path_m"]
    + [f"rpe{int(s)}_pos_m" for s in SEGMENTS]
    + [f"rpe{int(s)}_ori_deg" for s in SEGMENTS]
)


def load_tum(path: str) -> np.ndarray:
    """Load 'ts tx ty tz qx qy qz qw' rows, ignoring '#' comments and blanks."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            rows.append([float(x) for x in parts[:8]])
    if not rows:
        raise ValueError(f"no poses in {path}")
    return np.asarray(rows)


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    """TUM quaternion (qx, qy, qz, qw) -> 3x3 rotation matrix."""
    x, y, z, w = q
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_matrix(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q)
    T[:3, 3] = p
    return T


def rot_angle_deg(R: np.ndarray) -> float:
    """Geodesic angle of a rotation matrix, in degrees."""
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def associate(est: np.ndarray, gt: np.ndarray, max_dt: float):
    """For each est row, pick the nearest-time gt row (within max_dt).

    Vectorised via searchsorted (O(N log M)); GT need not be pre-sorted.
    """
    et = est[:, 0]
    order = np.argsort(gt[:, 0])
    gts = gt[order, 0]
    pos = np.clip(np.searchsorted(gts, et), 1, len(gts) - 1)
    left, right = gts[pos - 1], gts[pos]
    take_left = np.abs(et - left) <= np.abs(et - right)
    nearest = order[np.where(take_left, pos - 1, pos)]
    mask = np.abs(gt[nearest, 0] - et) <= max_dt
    return np.nonzero(mask)[0], nearest[mask]


def umeyama_no_scale(src: np.ndarray, dst: np.ndarray):
    """Rigid SE(3) that best maps src points onto dst (R, t), no scaling."""
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    sigma = (dst - mu_d).T @ (src - mu_s) / src.shape[0]
    U, _, Vt = np.linalg.svd(sigma)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1.0
    R = U @ D @ Vt
    t = mu_d - R @ mu_s
    return R, t


def path_length(p: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def compute(est: np.ndarray, gt: np.ndarray, max_dt: float, segments):
    e_idx, g_idx = associate(est, gt, max_dt)
    if len(e_idx) < 10:
        raise ValueError(f"too few associated pairs ({len(e_idx)}); check timestamps/max_dt")
    Pe = est[e_idx, 1:4]
    Pg = gt[g_idx, 1:4]
    Qe = est[e_idx, 4:8]
    Qg = gt[g_idx, 4:8]

    # ---- ATE (SE(3)-aligned) ----
    R, t = umeyama_no_scale(Pe, Pg)
    Pe_al = (R @ Pe.T).T + t
    pos_err = np.linalg.norm(Pe_al - Pg, axis=1)
    ate_pos_rmse = float(np.sqrt(np.mean(pos_err ** 2)))
    ori_err = np.array([
        rot_angle_deg((R @ quat_to_rot(Qe[i])).T @ quat_to_rot(Qg[i]))
        for i in range(len(e_idx))
    ])
    ate_ori_rmse = float(np.sqrt(np.mean(ori_err ** 2)))

    # ---- RPE over distance segments (alignment-invariant) ----
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(Pg, axis=0), axis=1))])
    Te = [pose_matrix(Pe[i], Qe[i]) for i in range(len(e_idx))]
    Tg = [pose_matrix(Pg[i], Qg[i]) for i in range(len(e_idx))]
    rpe_pos, rpe_ori = {}, {}
    n = len(e_idx)
    for L in segments:
        pos_e, ori_e = [], []
        j = 0
        for i in range(n):
            if j < i + 1:
                j = i + 1
            while j < n and (s[j] - s[i]) < L:
                j += 1
            if j >= n:
                break
            rel_gt = np.linalg.inv(Tg[i]) @ Tg[j]
            rel_est = np.linalg.inv(Te[i]) @ Te[j]
            err = np.linalg.inv(rel_est) @ rel_gt
            pos_e.append(float(np.linalg.norm(err[:3, 3])))
            ori_e.append(rot_angle_deg(err[:3, :3]))
        rpe_pos[L] = float(np.median(pos_e)) if pos_e else float("nan")
        rpe_ori[L] = float(np.median(ori_e)) if ori_e else float("nan")

    return {
        "ate_pos_rmse_m": ate_pos_rmse,
        "ate_ori_rmse_deg": ate_ori_rmse,
        "n_pairs": len(e_idx),
        "gt_path_m": path_length(Pg),
        "est_path_m": path_length(Pe),
        "rpe_pos": rpe_pos,
        "rpe_ori": rpe_ori,
    }


def to_csv_row(m: dict, segments) -> list:
    row = [
        f"{m['ate_pos_rmse_m']:.6f}",
        f"{m['ate_ori_rmse_deg']:.6f}",
        str(m["n_pairs"]),
        f"{m['gt_path_m']:.3f}",
        f"{m['est_path_m']:.3f}",
    ]
    row += [f"{m['rpe_pos'][s]:.6f}" for s in segments]
    row += [f"{m['rpe_ori'][s]:.6f}" for s in segments]
    return row


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("est", nargs="?", help="estimate TUM file")
    ap.add_argument("gt", nargs="?", help="ground-truth TUM file")
    ap.add_argument("--max-dt", type=float, default=0.02,
                    help="max |t_est - t_gt| to associate (s)")
    ap.add_argument("--csv", action="store_true", help="print one CSV row")
    ap.add_argument("--header", action="store_true", help="print CSV header and exit")
    ap.add_argument("--tag", default="",
                    help="raw text prepended to the CSV row (e.g. 'baseline,1')")
    ap.add_argument("--tag-cols", default="config,run",
                    help="header names matching --tag (comma-separated)")
    args = ap.parse_args()

    seg = SEGMENTS
    if args.header:
        cols = ([c for c in args.tag_cols.split(",") if c] if args.tag else []) + CSV_FIELDS
        print(",".join(cols))
        return 0

    if not args.est or not args.gt:
        ap.error("est and gt are required (unless --header)")

    m = compute(load_tum(args.est), load_tum(args.gt), args.max_dt, seg)

    if args.csv:
        row = ([args.tag] if args.tag else []) + to_csv_row(m, seg)
        print(",".join(row))
        return 0

    print("============================================================")
    print(f"  ATE (SE3-aligned):  pos RMSE = {m['ate_pos_rmse_m']:.3f} m"
          f"   ori RMSE = {m['ate_ori_rmse_deg']:.3f} deg")
    print(f"  pairs = {m['n_pairs']}   GT path = {m['gt_path_m']:.2f} m"
          f"   est path = {m['est_path_m']:.2f} m"
          f"   (ATE = {100 * m['ate_pos_rmse_m'] / max(m['gt_path_m'], 1e-6):.2f}% of path)")
    print("  RPE (median over distance segments):")
    for s in seg:
        print(f"    seg {int(s):>2} m :  pos = {m['rpe_pos'][s]:.3f} m"
              f"   ori = {m['rpe_ori'][s]:.3f} deg")
    print("============================================================")
    return 0


if __name__ == "__main__":
    sys.exit(main())
