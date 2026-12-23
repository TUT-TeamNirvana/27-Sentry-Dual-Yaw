"""Unit and live HTTP + ROS 2 DDS integration tests for the LAN 2D grid goal UI."""

import json
import math
import os
from pathlib import Path
import sys
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = ROOT / 'tools'
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import web_goal_ui  # noqa: E402


def _wait_until(predicate, timeout_s=3.0, step_s=0.01):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        val = predicate()
        if val:
            return val
        time.sleep(step_s)
    return predicate()


def _http_json(url, method='GET', body=None):
    data = None if body is None else json.dumps(body).encode('utf-8')
    headers = {'Content-Type': 'application/json'} if data is not None else {}
    req = Request(url, data=data, headers=headers, method=method)
    try:
        with urlopen(req, timeout=3.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except HTTPError as err:
        return err.code, json.loads(err.read().decode('utf-8'))


def _reference_inflate(raw_grid: np.ndarray, resolution_m: float, radius_m: float) -> np.ndarray:
    """Brute-force reference matching C++ grid_map_test.cpp exact distance formula."""
    height, width = raw_grid.shape
    out = np.full((height, width), 255, dtype=np.uint8)
    for y in range(height):
        for x in range(width):
            border = min(x + 0.5, y + 0.5, width - x - 0.5, height - y - 0.5) * resolution_m
            if border <= radius_m:
                out[y, x] = 0
                continue
            blocked = False
            for oy in range(height):
                for ox in range(width):
                    if raw_grid[oy, ox] != 0:
                        continue
                    dx = max(abs(x - ox) - 1, 0)
                    dy = max(abs(y - oy) - 1, 0)
                    if math.hypot(dx, dy) * resolution_m <= radius_m:
                        blocked = True
                        break
                if blocked:
                    break
            if blocked:
                out[y, x] = 0
    return out


def test_config_fail_fast_and_resolution():
    # Default deployment site.yaml has map.metadata_file: null -> must fail fast.
    with pytest.raises(ValueError, match='map.metadata_file'):
        web_goal_ui.resolve_ui_config(
            web_config=ROOT / 'config' / 'web_ui.yaml',
            config_file=ROOT / 'config' / 'runtime.yaml',
        )

    # Offline fixture resolves RMUL2027 map + inflation radius cleanly.
    cfg_off = web_goal_ui.resolve_ui_config(
        web_config=ROOT / 'config' / 'web_ui.yaml',
        config_file=ROOT / 'config' / 'runtime.yaml',
        site_file=ROOT / 'config' / 'offline_site.yaml',
    )
    assert cfg_off.grid.width == 512
    assert cfg_off.grid.height == 352
    assert cfg_off.grid.resolution_m == pytest.approx(0.025)
    assert cfg_off.grid.origin_map == pytest.approx([-0.4, -0.4])
    assert cfg_off.grid.inflation_radius_m == pytest.approx(0.40)
    assert cfg_off.grid.inflated_grid is not None
    assert cfg_off.topics['goal'] == '/navigation/goal'
    assert cfg_off.topics['cancel'] == '/navigation/cancel'

    # Standalone map_file mode works without site calibration.
    cfg_map = web_goal_ui.resolve_ui_config(
        web_config=ROOT / 'config' / 'web_ui.yaml',
        config_file=ROOT / 'config' / 'runtime.yaml',
        map_file=ROOT / 'maps' / 'rmul_2027' / 'map.yaml',
    )
    assert cfg_map.profile == 'standalone_map'
    assert cfg_map.grid.inflation_radius_m is None
    assert cfg_map.grid.inflated_grid is None


def test_geometry_orientation_and_inflation_equivalence():
    # Verify exact brute-force inflation parity including sqrt-boundary radii.
    raw = np.full((15, 17), 255, dtype=np.uint8)
    raw[7, 8] = 0
    raw[3, 12] = 0
    res = 0.1
    for radius in (0.0, 0.1, math.sqrt(2.0) * res, 0.25, math.sqrt(5.0) * res):
        fast = web_goal_ui.compute_inflated_grid(raw, res, radius)
        ref = _reference_inflate(raw, res, radius)
        assert np.array_equal(fast, ref), f'Mismatch at radius={radius}'

    # Verify pixel/map roundtrip and Y-axis orientation on a 4x3 grid.
    # Image row 0 (north, top of PNG) has pixel 0 (occupied), rows 1..2 are free (255).
    cells_south_up = [
        255, 255, 255, 255,  # cy=0 (southmost, image row 2)
        255, 255, 255, 255,  # cy=1
        0, 0, 0, 0,          # cy=2 (northmost, image row 0)
    ]
    grid = web_goal_ui.GridMapModel(
        width=4,
        height=3,
        resolution_m=0.5,
        origin_map=[1.0, 2.0],
        cells=cells_south_up,
        image_sha256='0' * 64,
        map_file='synthetic.yaml',
    )
    for mx, my in ((1.0, 2.0), (1.25, 2.25), (2.75, 3.25)):
        px, py = grid.map_to_pixel(mx, my)
        rx, ry = grid.pixel_to_map(px, py)
        assert (rx, ry) == pytest.approx((mx, my))

    # Northmost cell (y in [3.0, 3.5)) must be occupied, southmost free.
    assert grid.classify_map_point(1.25, 3.25)['status'] == 'occupied'
    assert grid.classify_map_point(1.25, 2.25)['status'] == 'free'
    assert grid.classify_map_point(0.5, 2.25)['status'] == 'out_of_bounds'
    assert grid.classify_map_point(float('nan'), 2.25)['status'] == 'invalid'
    assert grid.classify_map_point(float('inf'), 2.25)['status'] == 'invalid'

    # Rendered PNG top row (py=0) must be occupied color, bottom row free color.
    decoded = cv2.imdecode(np.frombuffer(grid.png_bytes(include_inflated=False), np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (3, 4, 3)
    assert int(decoded[0, 0, 0]) < 100
    assert int(decoded[2, 0, 0]) > 200


def test_state_parsing_and_pose_projection():
    parsed = web_goal_ui.parse_localization_state(
        'status=NORMAL;pose_trusted=true;tf_frozen=false;tf_published=true;'
        'epoch=2;generation=5;pose_revision=19;stamp_ns=123456;reason=prior aligned'
    )
    assert parsed['status'] == 'NORMAL'
    assert parsed['pose_trusted'] is True
    assert parsed['tf_frozen'] is False
    assert parsed['epoch'] == 2
    assert parsed['pose_revision'] == 19
    assert parsed['reason'] == 'prior aligned'

    # 90-deg yaw alignment + (1, 2, 0) translation + (0.5, 0, 0) IMU-to-axis lever arm.
    align = web_goal_ui.make_isometry(web_goal_ui.rpy_deg_to_matrix([0.0, 0.0, 90.0]), [1.0, 2.0, 0.0])
    x, y, yaw = web_goal_ui.project_pose_to_map(
        align,
        np.array([2.0, 0.0, 0.0]),
        np.eye(3),
        np.array([0.5, 0.0, 0.0]),
        np.eye(3),
    )
    assert x == pytest.approx(1.0)
    assert y == pytest.approx(4.5)
    assert yaw == pytest.approx(math.pi / 2.0)


def test_live_http_and_ros2_dds_integration(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '92')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path as NavPath
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    cfg = web_goal_ui.resolve_ui_config(
        web_config=ROOT / 'config' / 'web_ui.yaml',
        config_file=ROOT / 'config' / 'runtime.yaml',
        site_file=ROOT / 'config' / 'offline_site.yaml',
        host_override='127.0.0.1',
        port_override=0,
        web_dir=ROOT / 'web',
    )

    rclpy.init()
    ui_node = web_goal_ui.WebGoalNode(cfg)
    harness = rclpy.create_node('web_goal_ui_test_harness')

    received_goals = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    harness.create_subscription(PoseStamped, '/navigation/goal', received_goals.append, 10)
    status_pub = harness.create_publisher(String, '/navigation/status', latched)
    state_pub = harness.create_publisher(String, '/backend_node/localization_state', latched)
    path_pub = harness.create_publisher(NavPath, '/navigation/path', latched)
    cmd_pub = harness.create_publisher(String, '/navigation/command_preview', 10)
    odom_pub = harness.create_publisher(Odometry, '/localization/odometry', 10)

    executor = SingleThreadedExecutor()
    executor.add_node(ui_node)
    executor.add_node(harness)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = web_goal_ui.WebGoalServer(('127.0.0.1', 0), ui_node)
    port = server.server_address[1]
    http_thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': 0.05}, daemon=True)
    http_thread.start()
    base = f'http://127.0.0.1:{port}'

    try:
        # 1. Static HTML & map endpoints
        with urlopen(f'{base}/', timeout=3.0) as resp:
            assert resp.status == 200
            html = resp.read().decode('utf-8')
            assert 'T-DT 导航二维栅格选点控制台' in html

        code, meta = _http_json(f'{base}/api/map')
        assert code == 200
        assert meta['width'] == 512 and meta['height'] == 352
        assert meta['has_inflated_overlay'] is True

        for q in ('', '?layer=raw', '?layer=inflated'):
            with urlopen(f'{base}/api/map.png{q}', timeout=3.0) as resp:
                assert resp.status == 200
                img = cv2.imdecode(np.frombuffer(resp.read(), np.uint8), cv2.IMREAD_COLOR)
                assert img.shape == (352, 512, 3)

        code, _ = _http_json(f'{base}/api/nonexistent')
        assert code == 404

        # Wait until DDS goal subscription matches
        assert _wait_until(lambda: ui_node.get_state_snapshot()['goal_subscriber_count'] >= 1)

        # 2. Goal validation: reject NaN, OOB, occupied; accept valid free point (1.25, 5.25)
        for bad in (
            {'x': float('nan'), 'y': 1.0},  # invalid JSON literal check via string below
            {'x': 99.0, 'y': 1.0},
            {'x': 0.0, 'y': 0.0},
        ):
            if math.isnan(bad['x']):
                req = Request(
                    f'{base}/api/goal',
                    data=b'{"x": NaN, "y": 1.0}',
                    headers={'Content-Type': 'application/json'},
                    method='POST',
                )
                with pytest.raises(HTTPError) as exc_info:
                    urlopen(req, timeout=3.0)
                assert exc_info.value.code == 400
            else:
                code, payload = _http_json(f'{base}/api/goal', method='POST', body=bad)
                assert code == 400 and payload['ok'] is False
        assert len(received_goals) == 0

        code, payload = _http_json(f'{base}/api/goal', method='POST', body={'x': 1.25, 'y': 5.25})
        assert code == 200 and payload['ok'] is True
        assert _wait_until(lambda: len(received_goals) == 1)
        g = received_goals[0]
        assert g.header.frame_id == 'map'
        assert g.pose.position.x == pytest.approx(1.25)
        assert g.pose.position.y == pytest.approx(5.25)
        assert g.pose.orientation.w == pytest.approx(1.0)

        # allow_blocked overrides occupancy check intentionally for BLOCKED test
        code, payload = _http_json(
            f'{base}/api/goal', method='POST', body={'x': 0.0, 'y': 0.0, 'allow_blocked': True}
        )
        assert code == 200 and payload['ok'] is True
        assert _wait_until(lambda: len(received_goals) == 2)

        # 3. Cancel service: 503 when absent, 200 when Trigger server exists
        code, _ = _http_json(f'{base}/api/cancel', method='POST', body={})
        assert code == 503

        cancel_calls = []

        def _handle_cancel(_req, resp):
            cancel_calls.append(True)
            resp.success = True
            resp.message = 'goal cancelled'
            return resp

        harness.create_service(Trigger, '/navigation/cancel', _handle_cancel)
        assert _wait_until(lambda: ui_node.get_state_snapshot()['cancel_service_ready'])
        code, payload = _http_json(f'{base}/api/cancel', method='POST', body={})
        assert code == 200 and payload['ok'] is True and len(cancel_calls) == 1

        # 4. Telemetry reflection on /api/state
        status_pub.publish(String(data='MOVING: tracking path'))
        state_pub.publish(
            String(data='status=NORMAL;pose_trusted=true;tf_frozen=false;epoch=1;pose_revision=7;reason=ok')
        )
        cmd_pub.publish(
            String(
                data=json.dumps({
                    'sequence': 12,
                    'vx_map': 0.5,
                    'vy_map': -0.25,
                    'gimbal_yaw_map_rad': 0.4,
                    'valid': True,
                    'preview_only': True,
                    'epoch': 1,
                    'frame_revision': 2,
                    'map_revision': 3,
                    'goal_revision': 4,
                    'state': 'MOVING',
                })
            )
        )
        nav_path = NavPath()
        nav_path.header.frame_id = 'map'
        for px, py in ((1.25, 6.75), (1.25, 6.0), (1.25, 5.25)):
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = px
            ps.pose.position.y = py
            nav_path.poses.append(ps)
        path_pub.publish(nav_path)

        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.pose.pose.position.x = 1.25
        odom.pose.pose.position.y = 6.75
        odom.pose.pose.orientation.z = math.sin(0.2)
        odom.pose.pose.orientation.w = math.cos(0.2)
        odom_pub.publish(odom)

        def _state_ready():
            _, s = _http_json(f'{base}/api/state')
            return (
                s.get('navigation_status')
                and s.get('backend_state')
                and s.get('command_preview')
                and s.get('path')
                and s.get('pose')
            )

        assert _wait_until(_state_ready)
        code, snap = _http_json(f'{base}/api/state')
        assert code == 200
        assert snap['navigation_status']['state'] == 'MOVING'
        assert snap['backend_state']['status'] == 'NORMAL'
        assert snap['backend_state']['pose_trusted'] is True
        assert snap['command_preview']['vx_map'] == pytest.approx(0.5)
        assert snap['command_preview']['preview_only'] is True
        assert snap['path']['points'] == [[1.25, 6.75], [1.25, 6.0], [1.25, 5.25]]
        assert snap['pose']['x'] == pytest.approx(1.25)
        assert snap['pose']['y'] == pytest.approx(6.75)
        assert snap['pose']['yaw_rad'] == pytest.approx(0.4)
    finally:
        server.shutdown()
        server.server_close()
        http_thread.join(timeout=2.0)
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        harness.destroy_node()
        ui_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
