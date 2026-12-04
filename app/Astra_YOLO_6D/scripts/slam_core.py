"""Small-scene RGB-D keyframe SLAM. T_a_b maps points in b to frame a, in metres."""

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation


def transform(rot, trans):
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = np.asarray(trans).reshape(3)
    return T


def inverse(T):
    R = T[:3, :3].T
    return transform(R, -R @ T[:3, 3])


def angle(T):
    return Rotation.from_matrix(T[:3, :3]).magnitude()


@dataclass
class Features:
    uv: np.ndarray
    xyz: np.ndarray
    desc: np.ndarray


@dataclass
class Keyframe:
    image_id: int
    features: Features
    pose: np.ndarray


@dataclass
class Match:
    T_ref_current: np.ndarray
    inliers: int
    rms_px: float


class Tracker:
    def __init__(self, K, distortion, resolution, min_depth=0.35, max_depth=5.0):
        self.K = np.asarray(K, np.float64)
        self.D = np.asarray(distortion, np.float64)
        self.size = tuple(resolution)
        self.zrange = (min_depth, max_depth)
        self.orb = cv2.ORB_create(nfeatures=1200, fastThreshold=12)
        self.depth_orb = cv2.ORB_create(nfeatures=600, fastThreshold=10)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.keys = []
        self.edges = []
        self.anchor = None
        self.lost = False
        self.loops = 0
        self.revision = 0

    def features(self, image, depth):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kp, desc = self.orb.detectAndCompute(gray, None)
        depth_mask = cv2.inRange(
            depth, round(1000 * self.zrange[0]), round(1000 * self.zrange[1])
        )
        if kp:
            px, py = np.rint([point.pt for point in kp]).astype(int).T
        if not kp or np.count_nonzero(depth_mask[py, px]) < 200:
            # Allocate more ORB features to measured surfaces when most of the image has depth holes.
            extra, descriptors = self.depth_orb.detectAndCompute(gray, depth_mask)
            used = {(round(k.pt[0]), round(k.pt[1]), k.octave) for k in kp}
            new_ids = [
                i
                for i, k in enumerate(extra)
                if (round(k.pt[0]), round(k.pt[1]), k.octave) not in used
            ]
            if new_ids:
                kp = list(kp) + [extra[i] for i in new_ids]
                desc = (
                    descriptors[new_ids]
                    if desc is None
                    else np.vstack((desc, descriptors[new_ids]))
                )
        if desc is None:
            return Features(
                np.empty((0, 2)), np.empty((0, 3)), np.empty((0, 32), np.uint8)
            )
        uv = np.float32([k.pt for k in kp])
        x, y = np.rint(uv).astype(int).T
        # Keep 2D observations across depth holes. Only a keyframe's reliable XYZ is used for PnP.
        z = depth[y, x].astype(np.float64) * 0.001
        valid = (z >= self.zrange[0]) & (z <= self.zrange[1])
        z[~valid] = np.nan
        rays = cv2.undistortPoints(uv[:, None, :], self.K, self.D).reshape(-1, 2)
        xyz = np.column_stack((rays * z[:, None], z))
        return Features(uv, xyz, desc)

    def match(self, ref, cur, strict=False):
        minimum = 32 if strict else 18
        if min(len(ref.desc), len(cur.desc)) < minimum:
            return None
        valid_ref = np.flatnonzero(np.isfinite(ref.xyz[:, 2]))
        if len(valid_ref) < minimum or np.isfinite(cur.xyz[:, 2]).sum() < 6:
            return None
        pairs = self.matcher.knnMatch(ref.desc[valid_ref], cur.desc, k=2)
        # Ratio test plus unique destination prevents one texture patch voting many times.
        good = sorted(
            (m for m, n in pairs if m.distance < 0.78 * n.distance),
            key=lambda m: m.distance,
        )
        unique = {}
        for m in good:
            unique.setdefault(m.trainIdx, m.queryIdx)
        if len(unique) < minimum:
            return None
        idx = list(unique)
        src = ref.xyz[valid_ref[list(unique.values())]]
        uv = cur.uv[idx]
        ok, rot, t, inliers = cv2.solvePnPRansac(
            src,
            uv,
            self.K,
            self.D,
            iterationsCount=120,
            reprojectionError=2.5,
            confidence=0.995,
            flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or inliers is None or len(inliers) < minimum:
            return None
        ids = inliers.ravel()
        rot, t = cv2.solvePnPRefineLM(src[ids], uv[ids], self.K, self.D, rot, t)
        R = cv2.Rodrigues(rot)[0]
        predicted = src @ R.T + t.ravel()
        target = cur.xyz[idx]
        projection = cv2.projectPoints(src, rot, t, self.K, self.D)[0].reshape(-1, 2)
        pixel_error = np.linalg.norm(projection - uv, axis=1)
        reproj = (pixel_error < 2.5) & (predicted[:, 2] > 0)
        has_depth = np.isfinite(target[:, 2])
        depth_ok = (
            np.linalg.norm(predicted - target, axis=1) < 0.025 + 0.015 * target[:, 2]
        )
        supported = int((reproj & depth_ok).sum())
        if (
            supported < (10 if strict else 5)
            or supported < 0.55 * (reproj & has_depth).sum()
        ):
            return None
        mask = reproj & (~has_depth | depth_ok)
        n = int(mask.sum())
        if n < minimum or n < len(src) * (0.52 if strict else 0.35):
            return None
        span = np.ptp(uv[mask], axis=0)
        if np.any(span < np.array(self.size) * 0.14):
            return None
        return Match(
            inverse(transform(R, t)), n, float(np.sqrt(np.mean(pixel_error[mask] ** 2)))
        )

    def optimize(self):
        # Each edge measures inv(T_world_i) @ T_world_j. Fix the first pose to remove gauge freedom.
        poses = [k.pose.copy() for k in self.keys]

        def updated(x):
            return [poses[0]] + [
                pose @ transform(Rotation.from_rotvec(d[3:]).as_matrix(), d[:3])
                for pose, d in zip(poses[1:], x.reshape(-1, 6))
            ]

        def residual(x):
            p = updated(x)
            rows = []
            for i, j, inv_measurement in self.edges:
                error = inv_measurement @ inverse(p[i]) @ p[j]
                rows.extend(error[:3, 3] / 0.025)
                rows.extend(Rotation.from_matrix(error[:3, :3]).as_rotvec() / 0.035)
            return np.asarray(rows)

        variables = 6 * (len(poses) - 1)
        sparsity = lil_matrix((6 * len(self.edges), variables), dtype=int)
        for e, (i, j, _) in enumerate(self.edges):
            for node in (i, j):
                if node:
                    sparsity[6 * e : 6 * e + 6, 6 * (node - 1) : 6 * node] = 1
        fit = least_squares(
            residual,
            np.zeros(variables),
            jac_sparsity=sparsity.tocsr(),
            loss="soft_l1",
            max_nfev=25,
        )
        initial_errors = residual(np.zeros(variables))
        initial_cost = np.sum(np.sqrt(1 + initial_errors**2) - 1)
        if np.isfinite(fit.x).all() and fit.cost <= initial_cost + 1e-8:
            for key, T in zip(self.keys, updated(fit.x)):
                key.pose = T
            self.revision += 1

    def update(self, image_id, image, depth):
        cur = self.features(image, depth)
        self.feature_count = len(cur.uv)
        self.measured_feature_count = int(np.isfinite(cur.xyz[:, 2]).sum())
        if not self.keys and np.isfinite(cur.xyz[:, 2]).sum() >= 32:
            self.keys.append(Keyframe(image_id, cur, np.eye(4)))
            self.anchor = 0
            return "INITIALIZED", 0, np.eye(4), None
        if not self.keys:
            return "UNINITIALIZED", None, None, None

        anchor = self.anchor
        match = self.match(self.keys[anchor].features, cur)
        recovered = self.lost
        if match is None:
            # Search stored views; require stronger geometric evidence for relocalization.
            choices = [
                (i, self.match(k.features, cur, strict=True))
                for i, k in enumerate(self.keys)
                if i != anchor
            ]
            choices = [(i, m) for i, m in choices if m is not None]
            if not choices:
                self.lost = True
                return "LOST", None, None, None
            anchor, match = max(choices, key=lambda item: item[1].inliers)
            recovered = True
        self.anchor = anchor
        self.lost = False
        delta = match.T_ref_current
        state = "RELOCALIZED" if recovered else "TRACKED"
        if np.isfinite(cur.xyz[:, 2]).sum() < 32 or (
            np.linalg.norm(delta[:3, 3]) < 0.09 and angle(delta) < np.deg2rad(10)
        ):
            return state, anchor, delta, match

        j = len(self.keys)
        pose = self.keys[anchor].pose @ delta
        self.edges.append((anchor, j, inverse(delta)))
        self.keys.append(Keyframe(image_id, cur, pose))
        # Revisit candidates must be separated in acquisition history and near the estimated pose.
        nearby = sorted(
            (np.linalg.norm(k.pose[:3, 3] - pose[:3, 3]), i)
            for i, k in enumerate(self.keys[: max(0, j - 3)])
            if i != anchor
        )
        for distance, i in nearby[:4]:
            if distance > 0.35:
                break
            # Demand an excursion before returning; ordinary covisibility is not a loop.
            excursion = max(
                np.linalg.norm(k.pose[:3, 3] - self.keys[i].pose[:3, 3])
                for k in self.keys[i + 1 : j]
            )
            if excursion < distance + 0.20:
                continue
            loop = self.match(self.keys[i].features, cur, strict=True)
            if loop is None:
                continue
            discrepancy = inverse(self.keys[i].pose @ loop.T_ref_current) @ pose
            if np.linalg.norm(discrepancy[:3, 3]) > 0.30 or angle(
                discrepancy
            ) > np.deg2rad(20):
                continue
            self.edges.append((i, j, inverse(loop.T_ref_current)))
            self.loops += 1
            self.optimize()
            break
        self.anchor = j
        return state, j, np.eye(4), match
