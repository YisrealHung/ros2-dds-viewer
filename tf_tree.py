"""
TF Tree Manager for tracking 3D coordinate transformations between frames.
Supports quaternion to 4x4 matrix transforms, frame resolution, frame listing,
localization status checking, and automatic fallback.
"""

import math
import threading
import numpy as np

def quaternion_to_matrix(q: tuple) -> np.ndarray:
    """Convert quaternion (x, y, z, w) to 4x4 transformation matrix."""
    qx, qy, qz, qw = q
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if norm > 0:
        qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
    else:
        qw = 1.0

    r00 = 1.0 - 2.0 * (qy*qy + qz*qz)
    r01 = 2.0 * (qx*qy - qz*qw)
    r02 = 2.0 * (qx*qz + qy*qw)

    r10 = 2.0 * (qx*qy + qz*qw)
    r11 = 1.0 - 2.0 * (qx*qx + qz*qz)
    r12 = 2.0 * (qy*qz - qx*qw)

    r20 = 2.0 * (qx*qz - qy*qw)
    r21 = 2.0 * (qy*qz + qx*qw)
    r22 = 1.0 - 2.0 * (qx*qx + qy*qy)

    M = np.identity(4, dtype=np.float64)
    M[0, 0:3] = [r00, r01, r02]
    M[1, 0:3] = [r10, r11, r12]
    M[2, 0:3] = [r20, r21, r22]
    return M

def make_transform_matrix(translation: tuple, rotation: tuple) -> np.ndarray:
    M = quaternion_to_matrix(rotation)
    M[0, 3] = translation[0]
    M[1, 3] = translation[1]
    M[2, 3] = translation[2]
    return M

class TFTree:
    def __init__(self):
        self.lock = threading.Lock()
        # Map: child_frame -> (parent_frame, transform_matrix_4x4, timestamp)
        self.transforms = {}
        self.known_frames = set(["map", "odom", "base_link", "base_footprint", "laser_frame", "base_scan"])

    def update_transform(self, parent_frame: str, child_frame: str, translation: tuple, rotation: tuple, timestamp: float = 0.0):
        parent_frame = parent_frame.lstrip('/')
        child_frame = child_frame.lstrip('/')
        
        with self.lock:
            self.known_frames.add(parent_frame)
            self.known_frames.add(child_frame)
            matrix = make_transform_matrix(translation, rotation)
            self.transforms[child_frame] = (parent_frame, matrix, timestamp)

    def get_known_frames(self) -> list:
        with self.lock:
            return sorted(list(self.known_frames))

    def has_localization(self) -> bool:
        """Check if map frame is connected to odom / base_link via AMCL localization."""
        with self.lock:
            curr = "base_link"
            visited = set([curr])
            while curr in self.transforms:
                parent, _, _ = self.transforms[curr]
                if parent in ("map", "odom_map"):
                    return True
                curr = parent
                if curr in visited:
                    break
                visited.add(curr)

            if "odom" in self.transforms:
                parent, _, _ = self.transforms["odom"]
                if parent in ("map", "odom_map"):
                    return True

            return False

    def get_transform(self, target_frame: str, source_frame: str) -> np.ndarray:
        """
        Compute 4x4 transform matrix to transform points from source_frame to target_frame.
        P_target = T_target_source * P_source
        """
        target_frame = target_frame.lstrip('/')
        source_frame = source_frame.lstrip('/')

        if target_frame == source_frame:
            return np.identity(4, dtype=np.float64)

        with self.lock:
            # 1. Build chain from source_frame to highest reachable parent
            source_chain = []
            curr = source_frame
            visited = set([curr])
            while curr in self.transforms:
                parent, mat, _ = self.transforms[curr]
                source_chain.append((curr, mat))
                curr = parent
                if curr in visited or curr == target_frame:
                    break
                visited.add(curr)
            root_from_source = curr

            T_root_source = np.identity(4, dtype=np.float64)
            for _, mat in source_chain:
                T_root_source = mat @ T_root_source

            if root_from_source == target_frame:
                return T_root_source

            # 2. Build chain from target_frame to root
            target_chain = []
            curr = target_frame
            visited = set([curr])
            while curr in self.transforms:
                parent, mat, _ = self.transforms[curr]
                target_chain.append((curr, mat))
                curr = parent
                if curr in visited or curr == root_from_source:
                    break
                visited.add(curr)

            if curr == root_from_source:
                T_root_target = np.identity(4, dtype=np.float64)
                for _, mat in target_chain:
                    T_root_target = mat @ T_root_target
                try:
                    inv_T_root_target = np.linalg.inv(T_root_target)
                    return inv_T_root_target @ T_root_source
                except np.linalg.LinAlgError:
                    return T_root_source

            return T_root_source

    def transform_points(self, points_3d: np.ndarray, target_frame: str, source_frame: str) -> np.ndarray:
        if len(points_3d) == 0:
            return points_3d
        
        T = self.get_transform(target_frame, source_frame)
        ones = np.ones((len(points_3d), 1), dtype=points_3d.dtype)
        pts_h = np.hstack((points_3d, ones))
        transformed_h = (T @ pts_h.T).T
        return transformed_h[:, :3]
