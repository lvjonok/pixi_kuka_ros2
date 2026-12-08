"""The glove camera's pose on the flange and its lens, from the views of handeye_capture.py. No ROS.

    pixi run -e jazzy python scripts/handeye_solve.py DIR

Fits the camera in lbr_link_ee, the fisheye lens and the board's place to the board's corners in all
views, twice: with the joints as measured, and with a zero offset on A2 to A6 as well (A1's is the
board's place, A7's the camera's pose). Each fit is scored on views left out of it: the angle between
the ray to a corner and where the fit says the corner is. Writes DIR/result.yaml: `flange` is the
camera's optical frame for the joints as measured, which is what /lbr/current_pose has.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import pinocchio as pin
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
OFFSET_JOINTS = slice(1, 6)
OFFSET_PRIOR_RAD = np.radians(1.0)
LENS_START = np.array([277.0, 277.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0])  # fx fy cx cy k1..k4
LENS_SCALE = np.array([100.0] * 4 + [1.0] * 4)
BASE, LENS = 12, 20  # the parameters' counts: camera and board poses, then with the lens
FOLDS = 5
VIEW_OFF_PX = 10.0


@dataclass
class View:
    name: str
    q: np.ndarray
    board: np.ndarray  # the corners on the board, m
    pixels: np.ndarray


def find_corners(gray: np.ndarray, cols: int, rows: int) -> np.ndarray | None:
    """The inner corners of a checkerboard of cols x rows squares, (rows - 1, cols - 1, 2), or None
    unless all are in view. One of cols and rows must be even and the other odd: the corner the order
    starts at is then told from its opposite by the colour of its square."""
    found, corners = cv2.findChessboardCornersSB(
        gray, (cols - 1, rows - 1), flags=cv2.CALIB_CB_ACCURACY
    )
    if not found:
        return None
    grid = corners.reshape(rows - 1, cols - 1, 2).astype(float)
    along, down = grid[0, -1] - grid[0, 0], grid[-1, 0] - grid[0, 0]
    if along[0] * down[1] - along[1] * down[0] < 0:
        grid = grid[:, ::-1]

    def brightness(col: int) -> float:
        x, y = grid[:2, col : col + 2].reshape(4, 2).mean(0)
        return float(gray[round(y), round(x)])

    return grid[::-1, ::-1] if brightness(0) > brightness(1) else grid


def board_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    x, y = np.meshgrid(np.arange(cols - 1), np.arange(rows - 1))
    return np.stack([x, y, np.zeros_like(x)], -1).reshape(-1, 3) * square_m


def load_views(folder: Path) -> list[View]:
    board = json.loads((folder / "manifest.json").read_text())["board"]
    points = board_points(board["cols"], board["rows"], board["square_m"])
    views = []
    for path in sorted(folder.glob("[0-9][0-9][0-9].json")):
        gray = cv2.imread(str(path.with_suffix(".png")), cv2.IMREAD_GRAYSCALE)
        corners = find_corners(gray, board["cols"], board["rows"])
        if corners is None:
            print(f"{path.stem}: the whole board is not seen, left out")
            continue
        q = np.array(json.loads(path.read_text())["q"])
        views.append(View(path.stem, q, points, corners.reshape(-1, 2)))
    return views


class Arm:
    def __init__(self, urdf: Path) -> None:
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.flange = self.model.getFrameId("lbr_link_ee")
        self.index = [self.model.joints[self.model.getJointId(name)].idx_q for name in JOINTS]

    def pose(self, q: np.ndarray) -> np.ndarray:
        full = pin.neutral(self.model)
        full[self.index] = q
        pin.framesForwardKinematics(self.model, self.data, full)
        return self.data.oMf[self.flange].homogeneous.copy()


def transform(rotvec: np.ndarray, translation: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    out[:3, 3] = translation
    return out


def apply(pose: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ pose[:3, :3].T + pose[:3, 3]


def project(lens: np.ndarray, points: np.ndarray) -> np.ndarray:
    """OpenCV's fisheye model."""
    radius = np.hypot(points[:, 0], points[:, 1]) + 1e-12
    angle = np.arctan2(radius, points[:, 2])
    squared = angle**2
    bent = angle * (
        1 + squared * (lens[4] + squared * (lens[5] + squared * (lens[6] + squared * lens[7])))
    )
    return lens[:2] * (bent / radius)[:, None] * points[:, :2] + lens[2:4]


def rays(lens: np.ndarray, pixels: np.ndarray) -> np.ndarray:
    matrix = np.array([[lens[0], 0, lens[2]], [0, lens[1], lens[3]], [0, 0, 1.0]])
    flat = cv2.fisheye.undistortPoints(pixels[:, None], matrix, lens[4:]).reshape(-1, 2)
    out = np.c_[flat, np.ones(len(flat))]
    return out / np.linalg.norm(out, axis=1, keepdims=True)


class Fit:
    """Parameters: changes of the camera's pose (6) and the board's (6) from their start, the lens (8),
    then the joint offsets when there are any."""

    def __init__(self, arm: Arm, views: list[View]) -> None:
        self.arm = arm
        self.camera, self.board = self.start(views)

    def start(self, views: list[View]) -> tuple[np.ndarray, np.ndarray]:
        flanges = [self.arm.pose(view.q) for view in views]
        boards = []
        for view in views:
            flat = rays(LENS_START, view.pixels)
            _, rotvec, translation = cv2.solvePnP(
                view.board, flat[:, :2] / flat[:, 2:], np.eye(3), None
            )
            boards.append(transform(rotvec.ravel(), translation.ravel()))
        rotation, translation = cv2.calibrateHandEye(
            [f[:3, :3] for f in flanges],
            [f[:3, 3] for f in flanges],
            [b[:3, :3] for b in boards],
            [b[:3, 3] for b in boards],
            method=cv2.CALIB_HAND_EYE_PARK,
        )
        camera = np.eye(4)
        camera[:3, :3], camera[:3, 3] = rotation, translation.ravel()
        placed = [f @ camera @ b for f, b in zip(flanges, boards)]
        board = np.eye(4)
        board[:3, :3] = Rotation.from_matrix([p[:3, :3] for p in placed]).mean().as_matrix()
        board[:3, 3] = np.median([p[:3, 3] for p in placed], axis=0)
        return camera, board

    def unpack(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        offsets = np.zeros(7)
        offsets[OFFSET_JOINTS] = x[LENS:] if len(x) > LENS else 0.0
        return (
            self.camera @ transform(x[:3], x[3:6]),
            self.board @ transform(x[6:9], x[9:12]),
            LENS_START + x[BASE:LENS] * LENS_SCALE,
            offsets,
        )

    def in_camera(self, x: np.ndarray, view: View) -> np.ndarray:
        camera, board, _, offsets = self.unpack(x)
        return apply(np.linalg.inv(self.arm.pose(view.q + offsets) @ camera) @ board, view.board)

    def pixel_errors(self, x: np.ndarray, view: View) -> np.ndarray:
        return project(self.unpack(x)[2], self.in_camera(x, view)) - view.pixels

    def solve(self, views: list[View], x0: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The parameters and their standard deviations."""

        def residuals(x: np.ndarray) -> np.ndarray:
            pixels = [self.pixel_errors(x, view).ravel() for view in views]
            return np.concatenate([*pixels, x[LENS:] / OFFSET_PRIOR_RAD])

        result = least_squares(residuals, x0, loss="huber", x_scale="jac", max_nfev=200)
        plain = residuals(result.x)
        variance = np.sum(plain**2) / max(1, len(plain) - len(x0))
        return result.x, np.sqrt(np.diag(np.linalg.pinv(result.jac.T @ result.jac)) * variance)

    def ray_errors(self, x: np.ndarray, view: View) -> np.ndarray:
        """Per corner: the angle to its ray in degrees, and what that is at the board in mm."""
        points = self.in_camera(x, view)
        distance = np.linalg.norm(points, axis=1)
        off = np.cross(points / distance[:, None], rays(self.unpack(x)[2], view.pixels))
        angle = np.arcsin(np.clip(np.linalg.norm(off, axis=1), 0, 1))
        return np.c_[np.degrees(angle), angle * distance * 1000]

    def held_out(self, views: list[View], x: np.ndarray) -> np.ndarray:
        order = np.random.default_rng(0).permutation(len(views))
        errors = []
        for fold in np.array_split(order, FOLDS):
            fitted, _ = self.solve([views[i] for i in order if i not in fold], x)
            errors += [self.ray_errors(fitted, views[i]) for i in fold]
        return np.concatenate(errors)


def pose_dict(pose: np.ndarray) -> dict:
    return {
        "xyz_m": pose[:3, 3].round(6).tolist(),
        "quat_xyzw": Rotation.from_matrix(pose[:3, :3]).as_quat().round(7).tolist(),
        "matrix": pose.round(7).tolist(),
    }


def solve(arm: Arm, views: list[View]) -> dict:
    fit = Fit(arm, views)
    x, _ = fit.solve(views, np.zeros(LENS))
    error = np.array(
        [np.median(np.linalg.norm(fit.pixel_errors(x, view), axis=1)) for view in views]
    )
    for view, pixels in zip(views, error):
        if pixels > VIEW_OFF_PX:
            print(f"{view.name}: {pixels:.1f} px off, left out")
    views = [view for view, pixels in zip(views, error) if pixels <= VIEW_OFF_PX]

    out: dict = {"views": len(views)}
    for name, start in (("as_measured", x), ("with_joint_offsets", np.r_[x, np.zeros(5)])):
        fitted, sigma = fit.solve(views, start)
        held_out = fit.held_out(views, fitted)
        camera, board, lens, offsets = fit.unpack(fitted)
        pixels = np.concatenate([fit.pixel_errors(fitted, view) for view in views])
        out[name] = {
            "flange": {"frame": "lbr_link_ee", **pose_dict(camera)},
            "board_in_base": {"frame": "lbr_link_0", **pose_dict(board)},
            "lens": {
                "model": "fisheye",
                "fx_fy_cx_cy": lens[:4].round(4).tolist(),
                "k": lens[4:].round(6).tolist(),
            },
            "joint_offsets_deg": np.degrees(offsets).round(4).tolist(),
            "joint_offsets_sigma_deg": np.degrees(sigma[LENS:]).round(4).tolist(),
            "camera_sigma": {
                "rotation_deg": np.degrees(sigma[:3]).round(4).tolist(),
                "translation_mm": (sigma[3:6] * 1000).round(3).tolist(),
            },
            "rms_px": round(float(np.sqrt(np.mean(np.sum(pixels**2, 1)))), 4),
            "held_out": {
                "ray_mean_deg": round(float(held_out[:, 0].mean()), 4),
                "ray_p95_deg": round(float(np.percentile(held_out[:, 0], 95)), 4),
                "at_board_mean_mm": round(float(held_out[:, 1].mean()), 3),
            },
        }
    return {"flange": out["as_measured"]["flange"], "lens": out["as_measured"]["lens"], **out}


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder.expanduser()
    views = load_views(folder)
    if len(views) < 10:
        print(f"{len(views)} usable views: at least 10 are needed, 25 are good")
        return 1
    result = solve(Arm(folder / "robot.urdf"), views)
    (folder / "result.yaml").write_text(yaml.safe_dump(result, sort_keys=False))
    for name in ("as_measured", "with_joint_offsets"):
        one, held_out = result[name], result[name]["held_out"]
        print(
            f"{name:18s} held out: {held_out['ray_mean_deg']:.3f} deg, {held_out['at_board_mean_mm']:.2f} mm at "
            f"the board; {one['rms_px']:.2f} px"
        )
    offsets = result["with_joint_offsets"]
    for joint, offset, sigma in zip(
        JOINTS[OFFSET_JOINTS],
        offsets["joint_offsets_deg"][OFFSET_JOINTS],
        offsets["joint_offsets_sigma_deg"],
    ):
        print(f"  {joint}: {offset:+.3f} deg (sigma {sigma:.3f})")
    sigma = result["as_measured"]["camera_sigma"]
    print(
        f"camera in lbr_link_ee: {result['flange']['xyz_m']} m, sigma {sigma['translation_mm']} mm"
    )
    print(f"{result['views']} views, {folder / 'result.yaml'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
