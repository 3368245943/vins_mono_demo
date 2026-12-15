"""Offline test: use local visual geometry to refine VINS poses before depth fusion."""
import argparse
from bisect import bisect_left, bisect_right
import zipfile
from collections import OrderedDict
from pathlib import Path

import cv2 as cv
import numpy as np

from fuse_recording import fuse, image, pair_depth, read_poses


def world_pose(row, rotation, center):
    return row[:2] + (np.ravel(center), rotation) + row[4:]


def angle_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)*0.5, -1, 1))))


def epipolar_error(a, b, K1, K2, R, t):
    x, y, z = np.ravel(t)
    E = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]) @ R
    F = np.linalg.inv(K2).T @ E @ np.linalg.inv(K1)
    a, b = np.c_[a, np.ones(len(a))], np.c_[b, np.ones(len(b))]
    u, v = a @ F.T, b @ F
    return np.abs(np.sum(b*u, axis=1)) / np.sqrt(np.maximum((u[:, :2]**2+v[:, :2]**2).sum(1), 1e-20))


def lock_scale(reference, estimates):
    """Accept a single scale only if directions and scale ratios agree with VIO."""
    t0, R0 = reference[2:4]
    accepted = []
    for row, R, center in estimates:
        prior = R0.T @ (row[2] - t0)
        b_vis, b_vio = np.linalg.norm(center), np.linalg.norm(prior)
        if min(b_vis, b_vio) < .02:
            continue
        agreement = np.dot(prior, center) / (b_vis*b_vio)
        if agreement < .85 or angle_deg(R.T @ R0.T @ row[3]) > 9:
            continue
        accepted.append((row, R, center, b_vio/b_vis))
    if len(accepted) < 2:
        return [], None
    scale = float(np.median([a[3] for a in accepted]))
    accepted = [a for a in accepted if abs(a[3]/scale - 1) < .28]
    if len(accepted) < 2:
        return [], None
    scale = float(np.median([a[3] for a in accepted]))
    return [(row, world_pose(row, R0 @ R, t0 + scale*(R0 @ center)))
            for row, R, center, _ in accepted], scale


class Features:
    def __init__(self, z):
        self.z = z
        self.sift = cv.SIFT_create(1400, contrastThreshold=.03)
        self.bf = cv.BFMatcher()
        self.cache = OrderedDict()

    def data(self, row):
        n = row[5]
        if n not in self.cache:
            gray = cv.cvtColor(image(self.z, row), cv.COLOR_BGR2GRAY)
            self.cache[n] = self.sift.detectAndCompute(gray, None)
            if len(self.cache) > 48:
                self.cache.popitem(last=False)
        self.cache.move_to_end(n)
        return self.cache[n]

    def match(self, a, b):
        ap, ad = self.data(a)
        bp, bd = self.data(b)
        if ad is None or bd is None or len(bd) < 2:
            return {}, ap, bp
        pairs = sorted((m for m, n in self.bf.knnMatch(ad, bd, k=2) if m.distance < .74*n.distance),
                       key=lambda m: m.distance)
        by_ref, used = {}, set()
        for m in pairs:
            if m.trainIdx not in used:
                by_ref[m.queryIdx] = m.trainIdx
                used.add(m.trainIdx)
        return by_ref, ap, bp


def initialize(ref, neighbor, have):
    ids, a, b = have
    if len(ids) < 90 or not np.allclose(ref[4], neighbor[4]):
        return None
    indices = np.array(list(ids))
    x, y = (np.array([a[k].pt for k in indices]), np.array([b[ids[k]].pt for k in indices]))
    order = np.random.default_rng(727).permutation(len(x))
    train, val = order[:len(x)*4//5], order[len(x)*4//5:]
    E, mask = cv.findEssentialMat(x[train], y[train], ref[4], cv.RANSAC, .999, 1.0)
    if E is None or E.shape != (3, 3) or mask is None:
        return None
    n, R, t, _ = cv.recoverPose(E, x[train], y[train], ref[4], mask=mask)
    if n < 65:
        return None
    errors = epipolar_error(x, y, ref[4], neighbor[4], R, t)
    if np.median(errors[val]) > 1.4 or np.quantile(errors[val], .70) > 2.0:
        return None
    valid = errors < 1.3
    indices, x, y = indices[valid], x[valid], y[valid]
    if len(indices) < 65:
        return None
    # Local vision is initialized in an arbitrary scale; lock_scale fixes it once.
    t *= .10
    X = cv.triangulatePoints(ref[4] @ np.c_[np.eye(3), np.zeros(3)],
                              neighbor[4] @ np.c_[R, t], x.T, y.T)
    with np.errstate(divide="ignore", invalid="ignore"):
        pts = (X[:3] / X[3]).T
        other = pts @ R.T + t.T
        u, v = pts @ ref[4].T, other @ neighbor[4].T
        reproj = np.maximum(np.linalg.norm(u[:, :2]/u[:, 2:] - x, axis=1),
                            np.linalg.norm(v[:, :2]/v[:, 2:] - y, axis=1))
    valid = np.isfinite(pts).all(1) & (pts[:, 2] > .12) & (pts[:, 2] < 5) & (other[:, 2] > .12)
    valid &= reproj < 1.15
    if valid.sum() < 55 or np.median(pts[valid, 2]) > 2.7:
        return None
    return dict(zip(indices[valid], pts[valid])), R.T, (-R.T@t).ravel(), float(np.median(errors[val]))


def register(row, pmap, have):
    idx, _, kb = have
    shared = sorted(idx.keys() & pmap.keys())
    if len(shared) < 35:
        return None
    X = np.array([pmap[i] for i in shared])
    pixels = np.array([kb[idx[i]].pt for i in shared])
    order = np.random.default_rng(2026).permutation(len(X))
    train, val = order[:len(X)*4//5], order[len(X)*4//5:]
    ok, rot, t, inliers = cv.solvePnPRansac(X[train], pixels[train], row[4], None,
        iterationsCount=200, reprojectionError=2.5, confidence=.999, flags=cv.SOLVEPNP_EPNP)
    if not ok or inliers is None or len(inliers) < max(24, .60*len(train)):
        return None
    used = train[np.ravel(inliers)]
    ok, rot, t = cv.solvePnP(X[used], pixels[used], row[4], None, rot, t, True, cv.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    prediction = cv.projectPoints(X[val], rot, t, row[4], None)[0][:, 0]
    residual = np.linalg.norm(prediction - pixels[val], axis=1)
    R = cv.Rodrigues(rot)[0].T
    C = (-R@t).ravel()
    if np.median(residual) > 2 or np.quantile(residual, .8) > 4 or not .035 < np.linalg.norm(C) < .45:
        return None
    return R, C, float(np.median(residual))


def compare(z, ref, old_new, min_depth, max_depth):
    left = image(z, ref)
    before, after = [], []
    for old, new in old_new:
        right = image(z, old)
        for row, out in ((old, before), (new, after)):
            d = pair_depth(ref, row, left, right, min_depth, max_depth)
            if d is not None and np.isfinite(d).sum() >= 100:
                out.append(d)

    def overlap(ds):
        return fuse(ds) if len(ds) >= 2 else np.full(left.shape[:2], np.nan)

    return left, overlap(before), overlap(after)


def load_neighbors(poses, timestamps, ref):
    result = []
    l = bisect_left(timestamps, ref[0] - 1.55)
    r = bisect_right(timestamps, ref[0] + 1.55)
    for row in poses[l:r]:
        if row[1] != ref[1] or row[6] != ref[6] or not 0 < abs(row[0]-ref[0]) <= 1.55:
            continue
        c = ref[3].T @ (row[2]-ref[2])
        n = np.linalg.norm(c)
        if .023 <= n <= .19 and abs(c[0]) >= .5*n and angle_deg(row[3].T@ref[3]) <= 25:
            result.append(row)
    return sorted(result, key=lambda p: abs(p[0]-ref[0]))[:7]


def find_result(z, poses, near, limit, min_depth, max_depth):
    features = Features(z)
    timestamps = [p[0] for p in poses]
    options = [(p, load_neighbors(poses, timestamps, p)) for p in poses]
    options = [(p, ts) for p, ts in options if len(ts) >= 2]
    if near is not None:
        options.sort(key=lambda p: abs(p[0][0]-poses[0][0]-near))
        options = options[:limit]
    elif len(options) > limit:
        options = [options[i] for i in np.linspace(0, len(options)-1, limit).round().astype(int)]
    best = None
    for ref, targets in options:
        have = [(row, features.match(ref, row)) for row in targets]
        ranked = sorted(have, key=lambda x: -len(x[1][0]))
        for pivot, correspondence in ranked[:3]:
            init = initialize(ref, pivot, correspondence)
            if init is None:
                continue
            pmap, R, center, pivot_error = init
            estimates = [(pivot, R, center)]
            errors = {pivot[0]: pivot_error}
            for row, matches in have:
                if row[0] == pivot[0]:
                    continue
                fit = register(row, pmap, matches)
                if fit is not None:
                    R, C, error = fit
                    estimates.append((row, R, C))
                    errors[row[0]] = error
            pairs, scale = lock_scale(ref, estimates)
            if len(pairs) < 2:
                continue
            L, base, improved = compare(z, ref, pairs, min_depth, max_depth)
            old, new = int(np.isfinite(base).sum()), int(np.isfinite(improved).sum())
            if new < max(1200, int(old*1.12)):
                continue  # Do not replace the existing baseline with a weak candidate.
            if best is None or new > best[0]:
                best = new, old, ref, L, base, improved, len(pairs), scale, [errors[p[0][0]] for p in pairs]
    return best


def write_result(best, ply, preview):
    new, old, ref, L, base, improved, _, _, _ = best
    if preview and preview.exists():
        raise FileExistsError(preview)
    y, x = np.where(np.isfinite(improved))
    cam = (np.c_[x, y, np.ones(len(x))] @ np.linalg.inv(ref[4]).T) * improved[y, x, None]
    with ply.open("x", encoding="ascii") as f:
        f.write(f"ply\nformat ascii 1.0\ncomment VIO-scale local visual refinement, epoch {ref[1]}\n"
                f"element vertex {new}\nproperty float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        np.savetxt(f, np.c_[cam @ ref[3].T + ref[2], L[y, x, ::-1]], fmt="%.6f %.6f %.6f %d %d %d")
    if preview:
        def panel(d, title):
            img = L.copy()
            if d is not None:
                img[~np.isfinite(d)] = 25
            img = cv.resize(img, (384, 288), interpolation=cv.INTER_AREA)
            img = cv.copyMakeBorder(img, 34, 0, 0, 0, cv.BORDER_CONSTANT, value=(25, 25, 25))
            cv.putText(img, title, (8, 23), cv.FONT_HERSHEY_SIMPLEX, .55, (240, 240, 240), 1, cv.LINE_AA)
            return img

        montage = np.hstack((panel(None, "Reference"), panel(base, f"VINS poses | {old} points"),
                              panel(improved, f"Visual refinement | {new} points")))
        if not cv.imwrite(str(preview), montage):
            raise OSError("Could not write preview")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output_ply", type=Path, nargs="?", help="Omit for read-only evaluation")
    parser.add_argument("--preview", type=Path)
    parser.add_argument("--near-sec", type=float, help="Preferred seconds from first exported pose")
    parser.add_argument("--limit", type=int, default=12, help="Number of reference frames to evaluate")
    parser.add_argument("--min-depth", type=float, default=.25)
    parser.add_argument("--max-depth", type=float, default=4.)
    args = parser.parse_args()
    if not (1 <= args.limit <= 64 and 0 < args.min_depth < args.max_depth):
        parser.error("Invalid reference budget or depth interval")
    if args.preview and (not args.output_ply or args.preview.resolve() == args.output_ply.resolve()):
        parser.error("--preview requires a separate output PLY")
    cv.setNumThreads(3)
    cv.setRNGSeed(2026)
    with zipfile.ZipFile(args.recording) as z:
        poses = read_poses(z)
        result = find_result(z, poses, args.near_sec, args.limit, args.min_depth, args.max_depth)
    if result is None:
        raise ValueError("No reliable increase in agreement; keep the original VIO result.")
    new, old, ref, L, _, _, views, scale, errors = result
    print(f"Reference {ref[0]-poses[0][0]:.2f}s; same {views} neighbors for both runs; "
          f"agreement {old} -> {new} points; coverage {new/(L.shape[0]*L.shape[1]):.1%}; "
          f"VIO scale factor {scale:.3f}; held-out visual residual medians {np.round(errors,2).tolist()}.")
    if args.output_ply:
        write_result(result, args.output_ply, args.preview)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, cv.error) as exc:
        raise SystemExit(str(exc))
