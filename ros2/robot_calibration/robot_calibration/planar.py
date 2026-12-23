"""Fit and independently validate a measured image-to-robot XY mapping."""

import hashlib
import json
from dataclasses import asdict

import cv2
import numpy as np
from industry_cv import PlanarProjection
from industry_cv.geometry.planar import undistort_points


class PlanarCalibration(PlanarProjection):
    @classmethod
    def fit(
        cls,
        pixels,
        xy_mm,
        image_size,
        frame_id,
        plane_z_mm,
        max_error_mm=1.0,
        camera_matrix=None,
        distortion=None,
    ):
        pixels = np.asarray(pixels, dtype=np.float64)
        xy = np.asarray(xy_mm, dtype=np.float64)
        if (
            pixels.ndim != 2
            or pixels.shape[1] != 2
            or len(pixels) < 4
            or pixels.shape != xy.shape
            or not np.isfinite(pixels).all()
            or not np.isfinite(xy).all()
        ):
            raise ValueError("At least four finite corresponding 2D points are required")
        if not np.isfinite(max_error_mm) or max_error_mm <= 0:
            raise ValueError("max_error_mm must be positive")
        for points in (pixels, xy):
            if len(np.unique(points, axis=0)) != len(points):
                raise ValueError("Duplicate calibration points")
            if np.linalg.matrix_rank(points - points.mean(axis=0)) < 2:
                raise ValueError("Calibration points must not be collinear")
        corrected = undistort_points(pixels, camera_matrix, distortion)
        # All correspondences must pass; do not hide a mismeasured point with RANSAC.
        h, _ = cv2.findHomography(corrected, xy, method=0)
        if h is None:
            raise ValueError("Cannot fit homography")
        predicted = cv2.perspectiveTransform(corrected.reshape(-1, 1, 2), h).reshape(-1, 2)
        errors = np.linalg.norm(predicted - xy, axis=1)
        if not np.isfinite(errors).all() or errors.max() > max_error_mm:
            raise ValueError("Calibration residual exceeds max_error_mm")
        hull = cv2.convexHull(pixels.astype(np.float32)).reshape(-1, 2).tolist()
        return cls(
            h.tolist(),
            list(image_size),
            hull,
            frame_id,
            float(plane_z_mm),
            float(np.sqrt(np.mean(errors**2))),
            float(errors.max()),
            camera_matrix,
            distortion,
            pixels.tolist(),
        )

    def validate(
        self,
        pixels,
        xy_mm,
        image_size,
        frame_id,
        plane_z_mm,
        max_error_mm=1.0,
        min_separation_px=1.0,
    ):
        """Measure errors at holdout points without refitting the transform.

        Distinct locations are a necessary check, not proof that the supplied
        robot measurements were independently acquired. Results apply only to
        the sampled points and their stated plane/frame.
        """
        p, truth = np.asarray(pixels, dtype=float), np.asarray(xy_mm, dtype=float)
        if (
            p.ndim != 2
            or p.shape[1] != 2
            or len(p) == 0
            or p.shape != truth.shape
            or not np.isfinite(p).all()
            or not np.isfinite(truth).all()
        ):
            raise ValueError("Validation requires finite corresponding 2D points")
        if len(np.unique(p, axis=0)) != len(p):
            raise ValueError("Duplicate validation points")
        if list(image_size) != self.image_size:
            raise ValueError("Validation/frame resolution mismatch")
        if frame_id != self.frame_id:
            raise ValueError("Validation coordinate frame differs from calibration")
        if not np.isfinite(plane_z_mm) or abs(plane_z_mm - self.plane_z_mm) > 1e-6:
            raise ValueError("Validation plane height differs from calibration")
        if not all(np.isfinite(v) and v > 0 for v in (max_error_mm, min_separation_px)):
            raise ValueError("Validation tolerance and point separation must be positive")
        predicted = [self.project(point, image_size) for point in p]
        xy = np.array([[value["x_mm"], value["y_mm"]] for value in predicted])
        errors = np.linalg.norm(xy - truth, axis=1)
        reasons = []
        if self.source == "estimated":
            reasons.append("estimated_calibration")
        reused_indices = []
        if self.fit_pixels is None:
            reasons.append("fit_points_unavailable")
        else:
            distance = np.linalg.norm(
                p[:, None, :] - np.asarray(self.fit_pixels)[None, :, :], axis=2
            )
            reused_indices = np.flatnonzero(distance.min(axis=1) < min_separation_px).tolist()
            if reused_indices:
                reasons.append("validation_reuses_fit_locations")
        if errors.max() > max_error_mm:
            reasons.append("error_exceeds_tolerance")
        fingerprint = hashlib.sha256(
            json.dumps(asdict(self), sort_keys=True, allow_nan=False).encode()
        ).hexdigest()
        return {
            "schema_version": "1.0",
            "calibration_sha256": fingerprint,
            "frame_id": self.frame_id,
            "plane_z_mm": self.plane_z_mm,
            "image_size": self.image_size,
            "sample_count": len(p),
            "tolerance_mm": float(max_error_mm),
            "min_separation_px": float(min_separation_px),
            "rmse_mm": float(np.sqrt(np.mean(errors**2))),
            "max_error_mm": float(errors.max()),
            "passed": not reasons,
            "failure_reasons": reasons,
            "reused_point_indices": reused_indices,
            "points": [
                {
                    "pixel": pixel.tolist(),
                    "expected_xy_mm": actual.tolist(),
                    "predicted_xy_mm": estimated.tolist(),
                    "error_mm": float(error),
                }
                for pixel, actual, estimated, error in zip(p, truth, xy, errors, strict=True)
            ],
            "scope": "XY errors at supplied measured points only; does not validate Z, TCP, "
            "image recognition, unsampled locations or robot motion",
        }
