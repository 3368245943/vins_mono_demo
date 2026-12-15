"""Fuse metric stereo estimates from a VINS recording; uses no IMU/GPS files."""
import argparse
from bisect import bisect_left, bisect_right
import csv
import io
from pathlib import Path, PurePosixPath
import zipfile

import cv2 as cv
import numpy as np


def read_poses(z):
    names = set(z.namelist())
    tables = [n for n in names if PurePosixPath(n).name == "camera_poses.csv"]
    if len(tables) != 1:
        raise ValueError("Expected one camera_poses.csv; capture a ZIP with the updated app.")
    parent = PurePosixPath(tables[0]).parent
    result = []
    with z.open(tables[0]) as f:
        for row in csv.DictReader(io.TextIOWrapper(f, encoding="utf-8")):
            t = float(row["timestamp_s"])
            name = f"image/{t:.6f}.jpg"
            if row["image"] != name or str(parent / name) not in names:
                continue
            p = np.array([float(row[k]) for k in ("tx_m", "ty_m", "tz_m")])
            q = np.array([float(row[k]) for k in ("qw", "qx", "qy", "qz")])
            fx, fy, cx, cy = [float(row[k]) for k in ("fx", "fy", "cx", "cy")]
            if not np.isfinite(np.r_[t, p, q, fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0:
                raise ValueError("Invalid pose or intrinsics")
            if not np.isclose(np.linalg.norm(q), 1, atol=1e-3):
                raise ValueError("Non-unit orientation quaternion")
            w, x, y, zz = q
            R = np.array([[1-2*(y*y+zz*zz), 2*(x*y-w*zz), 2*(x*zz+w*y)],
                          [2*(x*y+w*zz), 1-2*(x*x+zz*zz), 2*(y*zz-w*x)],
                          [2*(x*zz-w*y), 2*(y*zz+w*x), 1-2*(x*x+y*y)]])
            K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
            result.append((t, int(row["epoch"]), p, R, K, str(parent / name),
                           (int(float(row["width"])), int(float(row["height"])))))
    return sorted(result, key=lambda row: row[0])


def neighbors(ref, poses, times=None):
    selected = []
    if times is None:
        times = [row[0] for row in poses]
    left = bisect_left(times, ref[0] - 3)
    right = bisect_right(times, ref[0] + 3)
    for target in poses[left:right]:
        if ref[1] != target[1] or ref[6] != target[6] or abs(target[0]-ref[0]) > 3:
            continue
        delta = ref[3].T @ (target[2]-ref[2])
        baseline = np.linalg.norm(delta)
        angle = np.arccos(np.clip((np.trace(target[3].T @ ref[3])-1)/2, -1, 1))
        if 0.045 <= baseline <= 0.4 and abs(delta[0]) >= 0.55*baseline and angle <= np.deg2rad(25):
            score = abs(baseline-0.12) + 0.25*angle + 0.025*abs(target[0]-ref[0])
            selected.append((score, target))
    return [t for _, t in sorted(selected, key=lambda a: a[0])[:4]]


def image(z, row):
    data = cv.imdecode(np.frombuffer(z.read(row[5]), np.uint8), cv.IMREAD_COLOR)
    if data is None or data.shape[1::-1] != row[6]:
        raise ValueError(f"Bad JPEG dimensions: {row[5]}")
    return data


def pair_depth(ref, other, left, right, near, far):
    W, H = ref[6]
    K, B = ref[4], other[4]
    R = other[3].T @ ref[3]
    t = other[3].T @ (ref[2]-other[2])
    rl, rr, pl, pr, Q, *_ = cv.stereoRectify(K, None, B, None, (W, H), R, t,
                                            flags=cv.CALIB_ZERO_DISPARITY, alpha=0)
    shift = -pr[0, 3]
    if abs(shift) < abs(pr[1, 3]) or not np.isfinite(shift) or abs(shift) < 1e-5:
        return None
    low, high = sorted((shift/near, shift/far))
    low, high = max(-W//3, int(np.floor(low))-2), min(W//3, int(np.ceil(high))+2)
    if high <= low:
        return None
    count = max(16, ((high-low+16)//16)*16)

    def rectify(img, kin, rot, proj):
        maps = cv.initUndistortRectifyMap(kin, None, rot, proj, (W, H), cv.CV_32FC1)
        return cv.remap(cv.cvtColor(img, cv.COLOR_BGR2GRAY), *maps, cv.INTER_LINEAR)

    a, b = rectify(left, K, rl, pl), rectify(right, B, rr, pr)

    def disp(x, y, minimum):
        return cv.StereoSGBM_create(minDisparity=minimum, numDisparities=count, blockSize=5,
            P1=200, P2=800, uniquenessRatio=12, speckleWindowSize=75, speckleRange=2,
            disp12MaxDiff=1, mode=cv.STEREO_SGBM_MODE_SGBM_3WAY).compute(x, y)/16.0

    dl, dr = disp(a, b, low), disp(b, a, -low-count+1)
    y, x = np.indices((H, W))
    xr = np.rint(x-dl).astype(int)
    reverse = dr[y, np.clip(xr, 0, W-1)]
    mask = (dl >= low) & (dl <= high) & (xr >= 0) & (xr < W)
    mask &= (reverse >= -low-count+1) & (np.abs(dl+reverse) <= 1.25)
    fp = a.astype(np.float32)
    variance = cv.blur(fp*fp, (9, 9)) - cv.blur(fp, (9, 9))**2
    mask &= variance >= 25.0

    pts = cv.reprojectImageTo3D(dl.astype(np.float32), Q)[mask].astype(float) @ rl
    pts = pts[np.isfinite(pts).all(axis=1) & (pts[:, 2] >= near) & (pts[:, 2] <= far)]
    uv = (pts @ K.T)
    uv = np.rint(uv[:, :2]/uv[:, 2:]).astype(int)
    visible = (uv[:, 0]>=0) & (uv[:, 0]<W) & (uv[:, 1]>=0) & (uv[:, 1]<H)
    depth = np.full((H, W), np.inf)
    np.minimum.at(depth, (uv[visible, 1], uv[visible, 0]), pts[visible, 2])
    return np.where(np.isfinite(depth), depth, np.nan)


def fuse(depths):
    ds = np.array(depths)
    weights = np.abs(ds[:, None] - ds[None, :]) <= np.maximum(0.035, 0.06*np.abs(ds[:, None]))
    votes = weights.sum(axis=1)
    best = votes.argmax(axis=0)[None]
    mask = np.take_along_axis(weights, best[None], axis=0)[0]
    support = mask.sum(axis=0)
    values = np.where(mask, ds, 0).sum(axis=0) / np.maximum(support, 1)
    return np.where(support >= 2, values, np.nan)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("recording", type=Path)
    ap.add_argument("output_ply", type=Path)
    ap.add_argument("--near-sec", type=float, help="Preferred reference time in seconds from first exported pose")
    ap.add_argument("--max-references", type=int, default=64, help="Maximum candidate reference views to evaluate")
    ap.add_argument("--min-depth", type=float, default=0.25)
    ap.add_argument("--max-depth", type=float, default=4.0)
    args = ap.parse_args()
    if not 0 < args.min_depth < args.max_depth:
        ap.error("Expected 0 < --min-depth < --max-depth")
    if not 1 <= args.max_references <= 256:
        ap.error("Expected --max-references between 1 and 256")
    cv.setNumThreads(3)
    with zipfile.ZipFile(args.recording) as z:
        poses = read_poses(z)
        if len(poses) < 3:
            raise ValueError("Fewer than 3 matched JPEGs with usable poses.")
        times = [row[0] for row in poses]
        options = [(r, neighbors(r, poses, times)) for r in poses]
        options = [(r, n) for r, n in options if len(n) >= 2]
        if args.near_sec is not None:
            options.sort(key=lambda a: abs(a[0][0]-poses[0][0]-args.near_sec))
            options = options[:args.max_references]
        elif len(options) > args.max_references:
            # Consider the full timeline; the earliest eligible views often
            # have little common depth even though the later views are good.
            indices = np.linspace(0, len(options)-1, args.max_references).round().astype(int)
            options = [options[i] for i in indices]
        if not options:
            raise ValueError("No reference image with two nearby lateral-motion views in the same epoch.")
        # Try alternative reference views if the first has little depth agreement.
        best = None
        tried = 0
        for r, ts in options:
            tried += 1
            left = image(z, r)
            ds = [pair_depth(r, t, left, image(z, t), args.min_depth, args.max_depth) for t in ts]
            ds = [d for d in ds if d is not None and np.isfinite(d).sum() >= 100]
            if len(ds) < 2:
                continue
            d = fuse(ds)
            count = np.isfinite(d).sum()
            if best is None or count > best[0]:
                best = count, r, left, ds, d
            if count > 0.15*left.shape[0]*left.shape[1]:
                break
        if best is None or best[0] < max(100, 0.005*best[4].size):
            raise ValueError("Insufficient cross-view depth agreement; no point cloud written.")
    count, ref, left, ds, depth = best
    y, x = np.where(np.isfinite(depth))
    xyz_cam = (np.c_[x, y, np.ones(len(x))] @ np.linalg.inv(ref[4]).T) * depth[y, x, None]
    xyz_world = xyz_cam @ ref[3].T + ref[2]
    rgb = left[y, x, ::-1]
    with args.output_ply.open("x", encoding="ascii") as f:
        f.write(f"ply\nformat ascii 1.0\ncomment Local VIO metres, epoch {ref[1]}\n"
                f"element vertex {count}\nproperty float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        np.savetxt(f, np.column_stack((xyz_world, rgb)), fmt="%.6f %.6f %.6f %d %d %d")
    print(f"Epoch {ref[1]}, reference {ref[0]-poses[0][0]:.2f}s after first pose, "
          f"{len(ds)} stereo pairs, pair counts {[int(np.isfinite(x).sum()) for x in ds]}, "
          f"cross-view points {count} ({count/depth.size:.1%}), searched {tried} reference views.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, cv.error) as exc:
        raise SystemExit(str(exc))
