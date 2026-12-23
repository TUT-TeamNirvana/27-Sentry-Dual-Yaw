#!/usr/bin/env python3
"""LAN web frontend for 2D occupancy grid goal selection and navigation telemetry."""

import argparse
import dataclasses
import fcntl
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import signal
import socket
import struct
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from site_config import finite, load_map, read_yaml  # noqa: E402

try:
    from localization_interfaces.msg import FrontendOdometry
except ImportError:
    FrontendOdometry = None


def resolve_package_root() -> Path:
    """Resolve package root for both source-tree execution and ament install."""
    local_root = _SCRIPT_DIR.parent
    if (local_root / 'config' / 'web_ui.yaml').is_file() and (
        local_root / 'web' / 'index.html'
    ).is_file():
        return local_root
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('tdt_navigation'))


def rpy_deg_to_matrix(rpy_deg: List[float]) -> np.ndarray:
    """Convert [roll, pitch, yaw] in degrees (Rz*Ry*Rx) to a 3x3 rotation matrix."""
    if len(rpy_deg) != 3 or not all(finite(v) for v in rpy_deg):
        raise ValueError('rpy_deg must be 3 finite numbers')
    rx, ry, rz = (math.radians(float(v)) for v in rpy_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    rot_x = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float64)
    rot_y = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    rot_z = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rot_z @ rot_y @ rot_x


def quat_xyzw_to_matrix(x: float, y: float, z: float, w: float) -> Optional[np.ndarray]:
    """Convert quaternion (x, y, z, w) to a 3x3 rotation matrix; reject invalid norm."""
    if not all(finite(v) for v in (x, y, z, w)):
        return None
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-6:
        return None
    qx, qy, qz, qw = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def make_isometry(rotation: np.ndarray, translation: List[float]) -> np.ndarray:
    """Build a 4x4 SE(3) matrix from 3x3 rotation and 3-vector translation."""
    if len(translation) != 3 or not all(finite(v) for v in translation):
        raise ValueError('translation must be 3 finite numbers')
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rotation
    mat[:3, 3] = np.array([float(v) for v in translation], dtype=np.float64)
    return mat


def project_pose_to_map(
    alignment: np.ndarray,
    sensor_pos: np.ndarray,
    sensor_rot: np.ndarray,
    imu_to_axis_imu: np.ndarray,
    r_gimbal_imu: np.ndarray,
) -> Tuple[float, float, float]:
    """Transform sensor pose through planning alignment and IMU->axis lever arm."""
    t_backend = np.eye(4, dtype=np.float64)
    t_backend[:3, :3] = sensor_rot
    t_backend[:3, 3] = sensor_pos
    t_map_imu = alignment @ t_backend
    r_map_imu = t_map_imu[:3, :3]
    p_axis = t_map_imu[:3, 3] + r_map_imu @ imu_to_axis_imu
    r_gimbal = r_map_imu @ r_gimbal_imu.T
    yaw = math.atan2(float(r_gimbal[1, 0]), float(r_gimbal[0, 0]))
    return float(p_axis[0]), float(p_axis[1]), yaw


def compute_inflated_grid(raw_grid: np.ndarray, resolution_m: float, radius_m: float) -> np.ndarray:
    """Inflate binary grid (0=occupied, 255=free) identically to C++ grid_map.cpp."""
    if raw_grid.ndim != 2 or raw_grid.dtype != np.uint8:
        raise ValueError('raw_grid must be 2D uint8')
    if not finite(resolution_m) or resolution_m <= 0.0:
        raise ValueError('resolution_m must be finite and positive')
    if not finite(radius_m) or radius_m < 0.0:
        raise ValueError('radius_m must be finite and non-negative')
    height, width = raw_grid.shape
    if radius_m / resolution_m > max(width, height):
        return np.zeros((height, width), dtype=np.uint8)
    kernel = np.ones((3, 3), dtype=np.uint8)
    expanded = cv2.erode(
        raw_grid, kernel, anchor=(-1, -1), iterations=1,
        borderType=cv2.BORDER_CONSTANT, borderValue=255
    )
    distances = cv2.distanceTransform(expanded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    dist_m = np.sqrt(np.rint(distances.astype(np.float64) ** 2)) * float(resolution_m)
    out = np.where(dist_m <= float(radius_m), 0, 255).astype(np.uint8)
    ys = np.arange(height, dtype=np.float64)[:, None]
    xs = np.arange(width, dtype=np.float64)[None, :]
    border_cells = np.minimum(
        np.minimum(xs + 0.5, ys + 0.5),
        np.minimum(width - xs - 0.5, height - ys - 0.5),
    )
    out[border_cells * float(resolution_m) <= float(radius_m)] = 0
    return out


class GridMapModel:
    """Validated 2D binary map, coordinate transforms, cell classification, and PNG cache."""

    def __init__(
        self,
        *,
        width: int,
        height: int,
        resolution_m: float,
        origin_map: List[float],
        cells: List[int],
        image_sha256: str,
        map_file: str,
        inflation_radius_m: Optional[float] = None,
        swept_radius_m: Optional[float] = None,
    ) -> None:
        self.width = int(width)
        self.height = int(height)
        self.resolution_m = float(resolution_m)
        self.origin_map = [float(origin_map[0]), float(origin_map[1])]
        self.image_sha256 = str(image_sha256)
        self.map_file = str(map_file)
        self.swept_radius_m = float(swept_radius_m) if swept_radius_m is not None else None
        self.inflation_radius_m = (
            float(inflation_radius_m) if inflation_radius_m is not None else None
        )
        # Row 0 is south (-Y), matching C++ grid_map.cpp fromImage().
        self.raw_grid = np.array(cells, dtype=np.uint8).reshape((self.height, self.width))
        self.inflated_grid: Optional[np.ndarray] = None
        if self.inflation_radius_m is not None:
            self.inflated_grid = compute_inflated_grid(
                self.raw_grid, self.resolution_m, self.inflation_radius_m
            )
        self._png_raw = self._encode_png(include_inflated=False)
        self._png_inflated = (
            self._encode_png(include_inflated=True)
            if self.inflated_grid is not None
            else self._png_raw
        )

    @classmethod
    def from_metadata_file(
        cls,
        metadata_file: Path,
        *,
        inflation_radius_m: Optional[float] = None,
        swept_radius_m: Optional[float] = None,
    ) -> 'GridMapModel':
        data = load_map(metadata_file)
        return cls(
            width=data['width'],
            height=data['height'],
            resolution_m=data['resolution_m'],
            origin_map=data['origin_map'],
            cells=data['cells'],
            image_sha256=data['image_sha256'],
            map_file=str(Path(metadata_file).resolve()),
            inflation_radius_m=inflation_radius_m,
            swept_radius_m=swept_radius_m,
        )

    def map_to_pixel(self, x: float, y: float) -> Tuple[float, float]:
        """Convert map (x, y) in meters to display PNG pixel coordinates (px, py)."""
        ox, oy = self.origin_map
        px = (float(x) - ox) / self.resolution_m
        py = float(self.height) - (float(y) - oy) / self.resolution_m
        return px, py

    def pixel_to_map(self, px: float, py: float) -> Tuple[float, float]:
        """Convert display PNG pixel coordinates (px, py) to map (x, y) in meters."""
        ox, oy = self.origin_map
        x = ox + float(px) * self.resolution_m
        y = oy + (float(self.height) - float(py)) * self.resolution_m
        return x, y

    def classify_map_point(self, x: float, y: float) -> Dict[str, Any]:
        """Classify a map coordinate against bounds, raw obstacles, and inflated clearance."""
        if not (finite(x) and finite(y)):
            return {'status': 'invalid', 'reason': 'goal coordinates must be finite'}
        ox, oy = self.origin_map
        ux = (float(x) - ox) / self.resolution_m
        uy = (float(y) - oy) / self.resolution_m
        if ux < 0.0 or uy < 0.0 or ux >= self.width or uy >= self.height:
            return {'status': 'out_of_bounds', 'reason': 'goal is outside map bounds'}
        cx = int(math.floor(ux))
        cy = int(math.floor(uy))
        if int(self.raw_grid[cy, cx]) == 0:
            return {
                'status': 'occupied',
                'cx': cx,
                'cy': cy,
                'reason': 'goal cell is occupied/unknown in raw map',
            }
        if self.inflated_grid is not None and int(self.inflated_grid[cy, cx]) == 0:
            return {
                'status': 'inflated',
                'cx': cx,
                'cy': cy,
                'reason': 'goal cell lies inside inflated clearance margin',
            }
        return {'status': 'free', 'cx': cx, 'cy': cy, 'reason': 'free'}

    def _encode_png(self, *, include_inflated: bool) -> bytes:
        # Flip vertically back to north-up image coordinates for browser display.
        raw_img = self.raw_grid[::-1, :]
        bgr = np.empty((self.height, self.width, 3), dtype=np.uint8)
        bgr[:, :] = (244, 238, 232)  # free: #e8eef4 (BGR)
        if include_inflated and self.inflated_grid is not None:
            inf_img = self.inflated_grid[::-1, :]
            clearance_mask = (raw_img == 255) & (inf_img == 0)
            bgr[clearance_mask] = (88, 108, 134)  # inflated clearance: #866c58 (BGR)
        bgr[raw_img == 0] = (48, 35, 28)  # occupied/unknown: #1c2330 (BGR)
        ok, buf = cv2.imencode('.png', bgr)
        if not ok:
            raise RuntimeError('failed to encode map PNG')
        return buf.tobytes()

    def png_bytes(self, *, include_inflated: bool = True) -> bytes:
        return self._png_inflated if include_inflated else self._png_raw


@dataclasses.dataclass
class ResolvedUIConfig:
    host: str
    port: int
    max_request_bytes: int
    cancel_timeout_s: float
    poll_interval_ms: int
    pose_stale_s: float
    status_stale_s: float
    map_frame: str
    odom_frame: str
    profile: str
    topics: Dict[str, str]
    localization_odometry_topic: str
    enable_tf_frontend_fallback: bool
    alignment: np.ndarray
    imu_to_axis_imu: np.ndarray
    r_gimbal_imu: np.ndarray
    grid: GridMapModel
    web_dir: Path


def _require_positive(value: Any, name: str) -> float:
    if not finite(value) or float(value) <= 0.0:
        raise ValueError(f'{name} must be finite and positive')
    return float(value)


def _require_str(mapping: Dict[str, Any], key: str, context: str) -> str:
    val = mapping.get(key)
    if not isinstance(val, str) or not val.strip():
        raise ValueError(f'{context}.{key} must be a non-empty string')
    return val.strip()


def resolve_ui_config(
    *,
    web_config: Path,
    config_file: Path,
    site_file: Optional[Path] = None,
    map_file: Optional[Path] = None,
    host_override: Optional[str] = None,
    port_override: Optional[int] = None,
    web_dir: Optional[Path] = None,
) -> ResolvedUIConfig:
    """Resolve and validate web UI, navigation runtime, and 2D map configurations."""
    web_cfg = read_yaml(Path(web_config).resolve())
    server_cfg = web_cfg.get('server') or {}
    ui_cfg = web_cfg.get('ui') or {}
    pose_cfg = web_cfg.get('pose') or {}

    host = host_override.strip() if isinstance(host_override, str) and host_override.strip() else _require_str(server_cfg, 'host', 'server')
    port_raw = port_override if port_override is not None else server_cfg.get('port')
    if not isinstance(port_raw, int) or isinstance(port_raw, bool) or not (0 <= port_raw <= 65535):
        raise ValueError('server.port must be an integer in [0, 65535]')
    if port_override is None and port_raw == 0:
        raise ValueError('server.port in config must be in [1, 65535]')

    max_request_bytes = int(_require_positive(server_cfg.get('max_request_bytes'), 'server.max_request_bytes'))
    cancel_timeout_s = _require_positive(server_cfg.get('cancel_timeout_s'), 'server.cancel_timeout_s')
    poll_interval_ms = int(_require_positive(ui_cfg.get('poll_interval_ms'), 'ui.poll_interval_ms'))
    pose_stale_s = _require_positive(ui_cfg.get('pose_stale_s'), 'ui.pose_stale_s')
    status_stale_s = _require_positive(ui_cfg.get('status_stale_s'), 'ui.status_stale_s')

    loc_odom_topic = _require_str(pose_cfg, 'localization_odometry_topic', 'pose')
    enable_fallback = pose_cfg.get('enable_tf_frontend_fallback')
    if not isinstance(enable_fallback, bool):
        raise ValueError('pose.enable_tf_frontend_fallback must be a boolean')

    runtime_path = Path(config_file).resolve()
    runtime_cfg = read_yaml(runtime_path)
    topics_raw = runtime_cfg.get('topics') or {}
    required_topics = (
        'prediction', 'frame', 'session', 'state', 'transforms',
        'goal', 'command_preview', 'path', 'status', 'cancel',
    )
    topics = {key: _require_str(topics_raw, key, 'runtime.topics') for key in required_topics}

    if map_file is not None:
        resolved_map = Path(map_file).resolve()
        map_meta = read_yaml(resolved_map)
        map_frame = _require_str(map_meta, 'frame', 'map')
        if map_frame != 'map':
            raise ValueError('map.frame must be "map"')
        grid = GridMapModel.from_metadata_file(resolved_map)
        alignment = np.eye(4, dtype=np.float64)
        imu_to_axis_imu = np.zeros(3, dtype=np.float64)
        r_gimbal_imu = np.eye(3, dtype=np.float64)
        odom_frame = 'odom'
        profile = 'standalone_map'
    else:
        if site_file is not None:
            resolved_site = Path(site_file).resolve()
        else:
            site_rel = _require_str(runtime_cfg, 'site_file', 'runtime')
            resolved_site = (runtime_path.parent / site_rel).resolve()
        site = read_yaml(resolved_site)
        profile = _require_str(site, 'profile', 'site')
        if profile not in ('offline', 'deployment'):
            raise ValueError('site.profile must be "offline" or "deployment"')

        frames = site.get('frames') or {}
        map_frame = _require_str(frames, 'map', 'site.frames')
        odom_frame = _require_str(frames, 'odom', 'site.frames')
        if map_frame != 'map':
            raise ValueError('site.frames.map must be "map"')

        map_section = site.get('map') or {}
        meta_rel = map_section.get('metadata_file')
        if not isinstance(meta_rel, str) or not meta_rel.strip():
            raise ValueError(
                f'site config {resolved_site} has no map.metadata_file; '
                'pass --site-file (e.g. offline_site.yaml) or --map-file <path/to/map.yaml>'
            )
        resolved_map = (resolved_site.parent / meta_rel.strip()).resolve()

        align_cfg = site.get('alignment') or {}
        trans = align_cfg.get('translation_m')
        rpy = align_cfg.get('rpy_deg')
        if not isinstance(trans, list) or not isinstance(rpy, list):
            raise ValueError(
                f'site config {resolved_site} has unresolved alignment; '
                'complete alignment or pass --map-file for standalone 2D map preview'
            )
        alignment = make_isometry(rpy_deg_to_matrix(rpy), trans)

        cal = site.get('calibration') or {}
        imu_axis_raw = cal.get('imu_to_axis_imu_m')
        rpy_gimbal_raw = cal.get('rpy_gimbal_from_imu_deg')
        if not isinstance(imu_axis_raw, list) or len(imu_axis_raw) != 3 or not all(finite(v) for v in imu_axis_raw):
            raise ValueError(f'site config {resolved_site} has unresolved calibration.imu_to_axis_imu_m')
        if not isinstance(rpy_gimbal_raw, list):
            raise ValueError(f'site config {resolved_site} has unresolved calibration.rpy_gimbal_from_imu_deg')
        imu_to_axis_imu = np.array([float(v) for v in imu_axis_raw], dtype=np.float64)
        r_gimbal_imu = rpy_deg_to_matrix(rpy_gimbal_raw)

        swept = cal.get('swept_radius_m')
        margin = cal.get('uncertainty_margin_m')
        swept_val = float(swept) if finite(swept) and float(swept) >= 0.0 else None
        inflation_val = (
            float(swept) + float(margin)
            if swept_val is not None and finite(margin) and float(margin) >= 0.0
            else None
        )
        grid = GridMapModel.from_metadata_file(
            resolved_map,
            inflation_radius_m=inflation_val,
            swept_radius_m=swept_val,
        )

    pkg_root = resolve_package_root()
    resolved_web_dir = Path(web_dir).resolve() if web_dir is not None else (pkg_root / 'web')
    if not (resolved_web_dir / 'index.html').is_file():
        raise FileNotFoundError(f'web frontend asset missing: {resolved_web_dir / "index.html"}')

    return ResolvedUIConfig(
        host=host,
        port=port_raw,
        max_request_bytes=max_request_bytes,
        cancel_timeout_s=cancel_timeout_s,
        poll_interval_ms=poll_interval_ms,
        pose_stale_s=pose_stale_s,
        status_stale_s=status_stale_s,
        map_frame=map_frame,
        odom_frame=odom_frame,
        profile=profile,
        topics=topics,
        localization_odometry_topic=loc_odom_topic,
        enable_tf_frontend_fallback=enable_fallback,
        alignment=alignment,
        imu_to_axis_imu=imu_to_axis_imu,
        r_gimbal_imu=r_gimbal_imu,
        grid=grid,
        web_dir=resolved_web_dir,
    )


def parse_localization_state(text: str) -> Dict[str, Any]:
    """Parse semicolon-delimited key=value string published by backend_node."""
    fields: Dict[str, Any] = {'raw': text}
    for item in text.split(';'):
        if '=' not in item:
            continue
        key, val = item.split('=', 1)
        key = key.strip()
        val = val.strip()
        if not key:
            continue
        if val in ('true', 'false'):
            fields[key] = val == 'true'
        elif key in ('epoch', 'generation', 'pose_revision', 'stamp_ns', 'estimator_failure_count'):
            try:
                fields[key] = int(val)
            except ValueError:
                fields[key] = val
        else:
            fields[key] = val
    return fields


def discover_lan_ipv4_addresses() -> List[str]:
    """Enumerate active non-loopback IPv4 addresses on local interfaces using stdlib ioctl."""
    addrs: List[str] = []
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        net_dir = Path('/sys/class/net')
        if net_dir.is_dir():
            for iface_path in sorted(net_dir.iterdir()):
                name = iface_path.name
                if name == 'lo' or len(name) > 15:
                    continue
                try:
                    req = struct.pack('256s', name.encode('utf-8'))
                    res = fcntl.ioctl(sock.fileno(), 0x8915, req)  # SIOCGIFADDR
                    ip = socket.inet_ntoa(res[20:24])
                    if ip not in addrs:
                        addrs.append(ip)
                except OSError:
                    continue
    finally:
        sock.close()
    return addrs


class WebGoalNode(Node):
    """ROS 2 bridge exposing map goal publication, cancel service, and telemetry snapshots."""

    def __init__(self, config: ResolvedUIConfig) -> None:
        super().__init__('tdt_navigation_web_ui')
        self.cfg = config
        self._lock = threading.Lock()
        self._nav_status: Optional[Dict[str, Any]] = None
        self._backend_state: Optional[Dict[str, Any]] = None
        self._command_preview: Optional[Dict[str, Any]] = None
        self._path_points: Optional[Dict[str, Any]] = None
        self._direct_pose: Optional[Dict[str, Any]] = None
        self._tf_map_odom: Optional[Tuple[np.ndarray, int, float]] = None
        self._frontend_pose: Optional[Dict[str, Any]] = None
        self._last_goal: Optional[Dict[str, Any]] = None
        self._last_invalid_preview_log_mono = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._goal_pub = self.create_publisher(PoseStamped, self.cfg.topics['goal'], 1)
        self._cancel_client = self.create_client(Trigger, self.cfg.topics['cancel'])

        self.create_subscription(String, self.cfg.topics['status'], self._on_status, latched)
        self.create_subscription(NavPath, self.cfg.topics['path'], self._on_path, latched)
        self.create_subscription(
            String, self.cfg.topics['command_preview'], self._on_command_preview, 1
        )
        self.create_subscription(String, self.cfg.topics['state'], self._on_backend_state, latched)
        self.create_subscription(
            Odometry, self.cfg.localization_odometry_topic, self._on_localization_odometry, 1
        )

        if self.cfg.enable_tf_frontend_fallback and FrontendOdometry is not None:
            self.create_subscription(TFMessage, self.cfg.topics['transforms'], self._on_tf, 10)
            self.create_subscription(
                FrontendOdometry, self.cfg.topics['prediction'], self._on_frontend_odom, 1
            )

    @staticmethod
    def _stamp_to_ns(stamp: Any) -> int:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _on_status(self, msg: String) -> None:
        text = msg.data
        state_name, _, reason = text.partition(':')
        with self._lock:
            self._nav_status = {
                'raw': text,
                'state': state_name.strip(),
                'reason': reason.strip(),
                'rx_mono': time.monotonic(),
            }

    def _on_path(self, msg: NavPath) -> None:
        if msg.header.frame_id and msg.header.frame_id != self.cfg.map_frame:
            return
        pts: List[List[float]] = []
        step = max(1, len(msg.poses) // 2000) if len(msg.poses) > 2000 else 1
        for ps in msg.poses[::step]:
            x = float(ps.pose.position.x)
            y = float(ps.pose.position.y)
            if finite(x) and finite(y):
                pts.append([x, y])
        with self._lock:
            self._path_points = {
                'frame_id': msg.header.frame_id or self.cfg.map_frame,
                'stamp_ns': self._stamp_to_ns(msg.header.stamp),
                'points': pts,
                'rx_mono': time.monotonic(),
            }

    def _on_command_preview(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
        except json.JSONDecodeError as exc:
            now_mono = time.monotonic()
            if now_mono - self._last_invalid_preview_log_mono > 5.0:
                self._last_invalid_preview_log_mono = now_mono
                self.get_logger().warning(f'Invalid command_preview JSON: {exc}')
            return
        with self._lock:
            self._command_preview = {
                'data': payload,
                'rx_mono': time.monotonic(),
            }

    def _on_backend_state(self, msg: String) -> None:
        parsed = parse_localization_state(msg.data)
        with self._lock:
            self._backend_state = {
                'data': parsed,
                'rx_mono': time.monotonic(),
            }

    def _on_localization_odometry(self, msg: Odometry) -> None:
        if msg.header.frame_id != self.cfg.map_frame:
            return
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        if not all(finite(v) for v in (pos.x, pos.y, pos.z)):
            return
        rot = quat_xyzw_to_matrix(ori.x, ori.y, ori.z, ori.w)
        if rot is None:
            return
        x_map, y_map, yaw = project_pose_to_map(
            self.cfg.alignment,
            np.array([pos.x, pos.y, pos.z], dtype=np.float64),
            rot,
            self.cfg.imu_to_axis_imu,
            self.cfg.r_gimbal_imu,
        )
        if not all(finite(v) for v in (x_map, y_map, yaw)):
            return
        with self._lock:
            self._direct_pose = {
                'source': self.cfg.localization_odometry_topic,
                'x': x_map,
                'y': y_map,
                'yaw_rad': yaw,
                'stamp_ns': self._stamp_to_ns(msg.header.stamp),
                'rx_mono': time.monotonic(),
            }

    def _on_tf(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.header.frame_id == self.cfg.map_frame and tf.child_frame_id == self.cfg.odom_frame:
                tr = tf.transform.translation
                q = tf.transform.rotation
                if not all(finite(v) for v in (tr.x, tr.y, tr.z)):
                    continue
                rot = quat_xyzw_to_matrix(q.x, q.y, q.z, q.w)
                if rot is None:
                    continue
                mat = make_isometry(rot, [tr.x, tr.y, tr.z])
                stamp_ns = self._stamp_to_ns(tf.header.stamp)
                with self._lock:
                    self._tf_map_odom = (mat, stamp_ns, time.monotonic())

    def _on_frontend_odom(self, msg: Any) -> None:
        odom = msg.odometry
        if odom.header.frame_id and odom.header.frame_id != self.cfg.odom_frame:
            return
        pos = odom.pose.pose.position
        ori = odom.pose.pose.orientation
        if not all(finite(v) for v in (pos.x, pos.y, pos.z)):
            return
        rot = quat_xyzw_to_matrix(ori.x, ori.y, ori.z, ori.w)
        if rot is None:
            return
        t_odom_imu = make_isometry(rot, [pos.x, pos.y, pos.z])
        stamp_ns = self._stamp_to_ns(odom.header.stamp)
        with self._lock:
            self._frontend_pose = {
                't_odom_imu': t_odom_imu,
                'stamp_ns': stamp_ns,
                'rx_mono': time.monotonic(),
            }

    def send_goal(self, x: float, y: float, allow_blocked: bool = False) -> Tuple[int, Dict[str, Any]]:
        """Validate target against bounds/occupancy and publish PoseStamped on topics.goal."""
        if not (finite(x) and finite(y)):
            return HTTPStatus.BAD_REQUEST, {
                'ok': False,
                'error': 'goal x and y must be finite numbers',
                'classification': 'invalid',
            }
        check = self.cfg.grid.classify_map_point(x, y)
        status = check['status']
        if status in ('invalid', 'out_of_bounds'):
            return HTTPStatus.BAD_REQUEST, {
                'ok': False,
                'error': check['reason'],
                'classification': status,
            }
        if status in ('occupied', 'inflated') and not allow_blocked:
            return HTTPStatus.BAD_REQUEST, {
                'ok': False,
                'error': check['reason'],
                'classification': status,
                'cell': [check['cx'], check['cy']],
            }

        msg = PoseStamped()
        msg.header.frame_id = self.cfg.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self._goal_pub.publish(msg)

        goal_record = {
            'x': float(x),
            'y': float(y),
            'cell': [check['cx'], check['cy']],
            'classification': status,
            'allow_blocked': bool(allow_blocked),
            'sent_wall_s': time.time(),
        }
        with self._lock:
            self._last_goal = goal_record
        return HTTPStatus.OK, {
            'ok': True,
            'goal': goal_record,
            'goal_subscriber_count': int(self._goal_pub.get_subscription_count()),
        }

    def cancel_goal(self, timeout_s: Optional[float] = None) -> Tuple[int, Dict[str, Any]]:
        """Invoke configured Trigger cancel service without blocking ROS executor thread."""
        wait_s = self.cfg.cancel_timeout_s if timeout_s is None else float(timeout_s)
        if not self._cancel_client.service_is_ready():
            return HTTPStatus.SERVICE_UNAVAILABLE, {
                'ok': False,
                'error': f'cancel service {self.cfg.topics["cancel"]} is not ready',
            }
        future = self._cancel_client.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=wait_s):
            return HTTPStatus.GATEWAY_TIMEOUT, {
                'ok': False,
                'error': f'cancel service timed out after {wait_s:.2f} s',
            }
        exc = future.exception()
        if exc is not None:
            return HTTPStatus.INTERNAL_SERVER_ERROR, {
                'ok': False,
                'error': f'cancel service call failed: {exc}',
            }
        res = future.result()
        if res.success:
            with self._lock:
                self._last_goal = None
        return HTTPStatus.OK, {
            'ok': bool(res.success),
            'success': bool(res.success),
            'message': str(res.message),
        }

    def get_state_snapshot(self) -> Dict[str, Any]:
        """Build JSON-serializable snapshot of navigation, localization, pose, and path."""
        now_mono = time.monotonic()
        with self._lock:
            nav_status = dict(self._nav_status) if self._nav_status else None
            backend_state = dict(self._backend_state) if self._backend_state else None
            cmd_preview = dict(self._command_preview) if self._command_preview else None
            path_data = dict(self._path_points) if self._path_points else None
            direct_pose = dict(self._direct_pose) if self._direct_pose else None
            tf_map_odom = self._tf_map_odom
            frontend_pose = dict(self._frontend_pose) if self._frontend_pose else None
            last_goal = dict(self._last_goal) if self._last_goal else None

        pose_out: Optional[Dict[str, Any]] = None
        if direct_pose is not None:
            age_s = now_mono - direct_pose['rx_mono']
            if age_s <= self.cfg.pose_stale_s or tf_map_odom is None or frontend_pose is None:
                pose_out = {
                    'source': direct_pose['source'],
                    'x': direct_pose['x'],
                    'y': direct_pose['y'],
                    'yaw_rad': direct_pose['yaw_rad'],
                    'stamp_ns': direct_pose['stamp_ns'],
                    'age_ms': round(age_s * 1000.0, 1),
                    'stale': age_s > self.cfg.pose_stale_s,
                }
        if pose_out is None and tf_map_odom is not None and frontend_pose is not None:
            t_map_odom, _, tf_rx = tf_map_odom
            t_odom_imu = frontend_pose['t_odom_imu']
            t_backend_imu = t_map_odom @ t_odom_imu
            x_map, y_map, yaw = project_pose_to_map(
                self.cfg.alignment,
                t_backend_imu[:3, 3],
                t_backend_imu[:3, :3],
                self.cfg.imu_to_axis_imu,
                self.cfg.r_gimbal_imu,
            )
            age_s = now_mono - min(tf_rx, frontend_pose['rx_mono'])
            pose_out = {
                'source': f'{self.cfg.topics["transforms"]}+{self.cfg.topics["prediction"]}',
                'x': x_map,
                'y': y_map,
                'yaw_rad': yaw,
                'stamp_ns': frontend_pose['stamp_ns'],
                'age_ms': round(age_s * 1000.0, 1),
                'stale': age_s > self.cfg.pose_stale_s,
            }

        if nav_status is not None:
            age_s = now_mono - nav_status['rx_mono']
            nav_status_out = {
                'state': nav_status['state'],
                'reason': nav_status['reason'],
                'raw': nav_status['raw'],
                'age_ms': round(age_s * 1000.0, 1),
            }
        else:
            nav_status_out = None

        if cmd_preview is not None:
            age_s = now_mono - cmd_preview['rx_mono']
            cmd_out = {
                **cmd_preview['data'],
                'age_ms': round(age_s * 1000.0, 1),
                'stale': age_s > self.cfg.status_stale_s,
            }
        else:
            cmd_out = None

        if backend_state is not None:
            age_s = now_mono - backend_state['rx_mono']
            backend_out = {
                **backend_state['data'],
                'age_ms': round(age_s * 1000.0, 1),
            }
        else:
            backend_out = None

        if path_data is not None:
            age_s = now_mono - path_data['rx_mono']
            path_out = {
                'frame_id': path_data['frame_id'],
                'stamp_ns': path_data['stamp_ns'],
                'points': path_data['points'],
                'age_ms': round(age_s * 1000.0, 1),
            }
        else:
            path_out = None

        return {
            'server_wall_s': time.time(),
            'goal_subscriber_count': int(self._goal_pub.get_subscription_count()),
            'cancel_service_ready': bool(self._cancel_client.service_is_ready()),
            'navigation_status': nav_status_out,
            'backend_state': backend_out,
            'command_preview': cmd_out,
            'pose': pose_out,
            'path': path_out,
            'last_goal': last_goal,
        }


class WebGoalServer(ThreadingHTTPServer):
    """Threaded HTTP server holding a reference to the ROS bridge and map assets."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address: Tuple[str, int], node: WebGoalNode) -> None:
        self.node = node
        self.cfg = node.cfg
        self.index_bytes = (self.cfg.web_dir / 'index.html').read_bytes()
        super().__init__(server_address, _RequestHandler)


class _RequestHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        # Suppress repetitive GET /api/state poll logs while keeping errors & mutations.
        if self.command == 'GET' and self.path.startswith('/api/state'):
            return
        self.server.node.get_logger().info(f'HTTP {self.address_string()} {format % args}')

    def _send_bytes(
        self, status: int, content_type: str, data: bytes, cache_control: str = 'no-store'
    ) -> None:
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', cache_control)
        self.end_headers()
        self.wfile.write(data)

    def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
        body = json.dumps(payload, allow_nan=False).encode('utf-8')
        self._send_bytes(status, 'application/json; charset=utf-8', body)

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        if parsed.path in ('/', '/index.html'):
            self._send_bytes(HTTPStatus.OK, 'text/html; charset=utf-8', self.server.index_bytes)
            return
        if parsed.path == '/api/map':
            g = self.server.cfg.grid
            self._send_json(
                HTTPStatus.OK,
                {
                    'width': g.width,
                    'height': g.height,
                    'resolution_m': g.resolution_m,
                    'origin_map': g.origin_map,
                    'frame': self.server.cfg.map_frame,
                    'map_file': g.map_file,
                    'image_sha256': g.image_sha256,
                    'has_inflated_overlay': g.inflated_grid is not None,
                    'inflation_radius_m': g.inflation_radius_m,
                    'swept_radius_m': g.swept_radius_m,
                    'profile': self.server.cfg.profile,
                    'topics': self.server.cfg.topics,
                    'poll_interval_ms': self.server.cfg.poll_interval_ms,
                },
            )
            return
        if parsed.path == '/api/map.png':
            qs = parse_qs(parsed.query)
            layer = (qs.get('layer') or ['inflated'])[0]
            if layer not in ('inflated', 'raw'):
                self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'error': 'invalid layer'})
                return
            png = self.server.cfg.grid.png_bytes(include_inflated=(layer == 'inflated'))
            self._send_bytes(HTTPStatus.OK, 'image/png', png, cache_control='no-cache')
            return
        if parsed.path == '/api/state':
            self._send_json(HTTPStatus.OK, self.server.node.get_state_snapshot())
            return
        self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'not found'})

    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        content_length_raw = self.headers.get('Content-Length', '0')
        try:
            content_length = int(content_length_raw)
        except ValueError:
            self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'error': 'invalid Content-Length'})
            return
        if content_length < 0 or content_length > self.server.cfg.max_request_bytes:
            self._send_json(
                HTTPStatus.REQUEST_ENTITY_TOO_LARGE,
                {'ok': False, 'error': 'request body too large'},
            )
            return
        raw_body = self.rfile.read(content_length) if content_length > 0 else b'{}'

        if parsed.path == '/api/goal':
            try:
                data = json.loads(raw_body.decode('utf-8'))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'error': f'invalid JSON: {exc}'})
                return
            if not isinstance(data, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'error': 'JSON body must be an object'})
                return
            x = data.get('x')
            y = data.get('y')
            allow_blocked = data.get('allow_blocked', False)
            if not isinstance(allow_blocked, bool):
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {'ok': False, 'error': 'allow_blocked must be boolean'},
                )
                return
            status, payload = self.server.node.send_goal(x, y, allow_blocked=allow_blocked)
            self._send_json(status, payload)
            return

        if parsed.path == '/api/cancel':
            status, payload = self.server.node.cancel_goal()
            self._send_json(status, payload)
            return

        self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'not found'})


def parse_args(argv: List[str]) -> argparse.Namespace:
    pkg_root = resolve_package_root()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--web-config',
        default=str(pkg_root / 'config' / 'web_ui.yaml'),
        help='Path to web_ui.yaml configuration',
    )
    parser.add_argument(
        '--config-file',
        default=str(pkg_root / 'config' / 'runtime.yaml'),
        help='Path to navigation runtime.yaml configuration',
    )
    parser.add_argument('--site-file', default=None, help='Override site YAML path')
    parser.add_argument('--map-file', default=None, help='Standalone 2D map.yaml path')
    parser.add_argument('--host', default=None, help='Override HTTP bind address')
    parser.add_argument('--port', type=int, default=None, help='Override HTTP bind port')
    parser.add_argument('--web-dir', default=None, help='Override web assets directory')
    return parser.parse_args(argv)


def main(raw_argv: Optional[List[str]] = None) -> int:
    rclpy.init(args=raw_argv)
    clean_argv = rclpy.utilities.remove_ros_args(sys.argv if raw_argv is None else raw_argv)
    args = parse_args(clean_argv[1:])

    cfg = resolve_ui_config(
        web_config=Path(args.web_config),
        config_file=Path(args.config_file),
        site_file=Path(args.site_file) if args.site_file else None,
        map_file=Path(args.map_file) if args.map_file else None,
        host_override=args.host,
        port_override=args.port,
        web_dir=Path(args.web_dir) if args.web_dir else None,
    )

    node = WebGoalNode(cfg)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = WebGoalServer((cfg.host, cfg.port), node)
    bound_port = server.server_address[1]
    lan_ips = discover_lan_ipv4_addresses()
    urls = [f'http://{ip}:{bound_port}/' for ip in lan_ips] + [f'http://127.0.0.1:{bound_port}/']
    node.get_logger().info(
        f'LAN Web Goal UI ready ({cfg.grid.width}x{cfg.grid.height} @ {cfg.grid.resolution_m} m/cell, '
        f'profile={cfg.profile}) -> {", ".join(urls)}'
    )

    stop_requested = threading.Event()

    def _request_stop(_signum: int, _frame: Any) -> None:
        stop_requested.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        server.server_close()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
