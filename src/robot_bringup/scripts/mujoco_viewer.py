#!/usr/bin/env python3
"""MuJoCo apartment viewer driven by ROS 2 topics.

Replaces RViz in simulation / navigation / real-robot launches. Loads the
apartment MJCF generated from indoor_scene.py, attaches a differential-drive
robot, and renders /odom, /scan and /task_markers without stepping physics.
"""

import math
import signal
import threading
import time
from pathlib import Path

import numpy as np

try:
    import mujoco
    from mujoco import viewer as mj_viewer
except ModuleNotFoundError as exc:
    raise SystemExit(
        "MuJoCo Python bindings not found. Install with:\n"
        "  python3 -m pip install --user mujoco glfw\n"
        "or (without pip):\n"
        "  uv pip install --python /usr/bin/python3 "
        "--target ~/.local/lib/python3.14/site-packages --no-deps mujoco mujoco-core glfw"
    ) from exc

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

MAX_SCAN = 240
MAX_WAYPOINTS = 24
MAX_PATH_SEGS = 24
HIDDEN_Z = -10.0
WHEEL_QUAT = (math.cos(math.pi / 4), math.sin(math.pi / 4), 0.0, 0.0)


def quat_z_to(direction):
    d = np.asarray(direction, dtype=float)
    n = float(np.linalg.norm(d))
    if n < 1e-9:
        return np.array([1.0, 0.0, 0.0, 0.0])
    d = d / n
    if 1.0 + d[2] < 1e-9:
        return np.array([0.0, 1.0, 0.0, 0.0])
    ax = np.array([-d[1], d[0], 0.0])
    ax_n = float(np.linalg.norm(ax))
    if ax_n < 1e-9:
        return np.array([1.0, 0.0, 0.0, 0.0])
    ax /= ax_n
    qw = math.sqrt(0.5 * (1.0 + d[2]))
    qs = math.sqrt(0.5 * (1.0 - d[2]))
    return np.array([qw, ax[0] * qs, ax[1] * qs, ax[2] * qs])


def quat_to_mat(q):
    mat = np.zeros(9)
    mujoco.mju_quat2Mat(mat, np.asarray(q, dtype=float))
    return mat


def resolve_xml(param: str) -> Path:
    if param:
        p = Path(param)
        if not p.is_file():
            raise SystemExit(f"mjcf not found: {p}")
        return p
    candidates = []
    try:
        from ament_index_python.packages import (
            get_package_share_directory,
            PackageNotFoundError,
        )

        candidates.append(
            Path(get_package_share_directory("robot_description"))
            / "worlds"
            / "indoor_world.xml"
        )
    except PackageNotFoundError:
        pass
    candidates.append(
        Path(__file__).resolve().parents[3]
        / "src"
        / "robot_description"
        / "worlds"
        / "indoor_world.xml"
    )
    for p in candidates:
        if p.is_file():
            return p
    raise SystemExit(
        "indoor_world.xml not found; generate it with "
        "python3 src/robot_bringup/scripts/indoor_scene.py --write-mjcf"
    )


def geom_id(model, name: str) -> int:
    gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
    if gid < 0:
        raise RuntimeError(f"geom {name!r} not found in mjcf")
    return gid


def joint_qadr(model, name: str) -> int:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        raise RuntimeError(f"joint {name!r} not found in mjcf")
    return int(model.jnt_qposadr[jid])


class Room:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.odom = None
        self.scan = None
        self.markers = None
        self.status = "idle"
        self.joints = None
        self.joints_until = 0.0

    def set_odom(self, sample) -> None:
        with self.lock:
            self.odom = sample

    def set_scan(self, ranges, angles) -> None:
        with self.lock:
            self.scan = (ranges, angles)

    def set_markers(self, msg) -> None:
        with self.lock:
            self.markers = msg

    def set_status(self, text: str) -> None:
        with self.lock:
            self.status = text

    def set_joints(self, left: float, right: float) -> None:
        with self.lock:
            self.joints = (left, right)
            self.joints_until = time.monotonic() + 0.25

    def snapshot(self):
        with self.lock:
            return (
                self.odom,
                self.scan,
                self.markers,
                self.status,
                self.joints if time.monotonic() < self.joints_until else None,
            )


class MujocoViewer(Node):
    def __init__(self) -> None:
        super().__init__("mujoco_viewer")
        self.declare_parameter("xml", "")
        self.declare_parameter("odom_topic", "odom")
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("markers_topic", "task_markers")
        self.declare_parameter("status_topic", "task_status")
        self.declare_parameter("joints_topic", "joint_states")
        self.declare_parameter("show_scan", True)
        self.declare_parameter("show_waypoints", True)
        self.declare_parameter("show_path", False)
        self.declare_parameter("follow", False)
        self.declare_parameter("scan_point_size", 0.025)
        self.declare_parameter("wheel_radius", 0.10)
        self.declare_parameter("wheel_width", 0.05)
        self.declare_parameter("wheel_separation", 0.45)
        self.declare_parameter("body_length", 0.60)
        self.declare_parameter("body_width", 0.40)
        self.declare_parameter("body_height", 0.20)
        self.declare_parameter("lidar_x", 0.16)
        self.declare_parameter("body_mass", 20.0)

        xml = resolve_xml(self.get_parameter("xml").value)
        self.wheel_r = float(self.get_parameter("wheel_radius").value)
        self.wheel_w = float(self.get_parameter("wheel_width").value)
        self.wheel_sep = float(self.get_parameter("wheel_separation").value)
        self.body_l = float(self.get_parameter("body_length").value)
        self.body_w = float(self.get_parameter("body_width").value)
        self.body_h = float(self.get_parameter("body_height").value)
        self.lidar_x = float(self.get_parameter("lidar_x").value)
        self.body_mass = float(self.get_parameter("body_mass").value)
        self.scan_size = float(self.get_parameter("scan_point_size").value)
        self.show_scan = bool(self.get_parameter("show_scan").value)
        self.show_waypoints = bool(self.get_parameter("show_waypoints").value)
        self.show_path = bool(self.get_parameter("show_path").value)
        self.follow = bool(self.get_parameter("follow").value)
        if self.wheel_r <= 0.0 or self.wheel_sep <= 0.0:
            raise SystemExit("wheel_radius and wheel_separation must be positive")

        self.room = Room()
        self.left_angle = 0.0
        self.right_angle = 0.0
        self._last_odom_wall = None
        self.model, self.data = self._build(xml)
        self.root_adr = joint_qadr(self.model, "root")
        self.left_adr = joint_qadr(self.model, "left_wheel_joint")
        self.right_adr = joint_qadr(self.model, "right_wheel_joint")
        self.lidar_bid = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "lidar"
        )
        self.scan_ids = np.array(
            [geom_id(self.model, f"scan_{i}") for i in range(MAX_SCAN)], dtype=int
        )
        self.wp_ids = np.array(
            [geom_id(self.model, f"wp_{i}") for i in range(MAX_WAYPOINTS)], dtype=int
        )
        self.path_ids = np.array(
            [geom_id(self.model, f"path_{i}") for i in range(MAX_PATH_SEGS)], dtype=int
        )
        self.goal_id = geom_id(self.model, "goal_hl")

        marker_qos = QoSProfile(depth=10)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom, 10
        )
        self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value, self.on_scan, 10
        )
        self.create_subscription(
            MarkerArray,
            self.get_parameter("markers_topic").value,
            self.on_markers,
            marker_qos,
        )
        self.create_subscription(
            String, self.get_parameter("status_topic").value, self.on_status, 10
        )
        self.create_subscription(
            JointState, self.get_parameter("joints_topic").value, self.on_joints, 10
        )
        self.get_logger().info(f"MuJoCo viewer loaded {xml}")

    def _build(self, xml: Path):
        spec = mujoco.MjSpec.from_file(str(xml))
        robot = spec.worldbody.add_body(name="robot", pos=[0.0, 0.0, 0.0])
        robot.add_freejoint(name="root")
        hl, hw, hh = self.body_l / 2.0, self.body_w / 2.0, self.body_h / 2.0
        robot.add_geom(
            name="base",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[hl, hw, hh],
            pos=[0.0, 0.0, hh],
            rgba=[0.10, 0.35, 0.70, 1.0],
            mass=self.body_mass,
            contype=0,
            conaffinity=0,
        )
        robot.add_geom(
            name="nose",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.03, 0.06, 0.045],
            pos=[hl - 0.02, 0.0, hh],
            rgba=[0.92, 0.96, 1.0, 1.0],
            mass=0.1,
            contype=0,
            conaffinity=0,
        )
        for side, y in (("left", self.wheel_sep / 2.0), ("right", -self.wheel_sep / 2.0)):
            wheel = robot.add_body(name=f"{side}_wheel", pos=[0.0, y, self.wheel_r])
            wheel.add_joint(
                name=f"{side}_wheel_joint",
                type=mujoco.mjtJoint.mjJNT_HINGE,
                axis=[0.0, 1.0, 0.0],
            )
            wheel.add_geom(
                name=f"{side}_wheel_geom",
                type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                size=[self.wheel_r, self.wheel_w / 2.0],
                quat=list(WHEEL_QUAT),
                rgba=[0.08, 0.08, 0.09, 1.0],
                mass=1.0,
                contype=0,
                conaffinity=0,
            )
        lidar = robot.add_body(name="lidar", pos=[self.lidar_x, 0.0, self.body_h + 0.02])
        lidar.add_geom(
            name="lidar_shell",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[0.06, 0.035],
            pos=[0.0, 0.0, 0.035],
            rgba=[0.55, 0.60, 0.65, 1.0],
            mass=0.25,
            contype=0,
            conaffinity=0,
        )
        for i in range(MAX_SCAN):
            lidar.add_geom(
                name=f"scan_{i}",
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[self.scan_size, 0.0, 0.0],
                pos=[0.0, 0.0, HIDDEN_Z],
                rgba=[1.0, 0.30, 0.10, 0.0],
                mass=0.0,
                contype=0,
                conaffinity=0,
                group=1,
                castshadow=0,
            )
        for i in range(MAX_WAYPOINTS):
            spec.worldbody.add_geom(
                name=f"wp_{i}",
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[0.08, 0.0, 0.0],
                pos=[0.0, 0.0, HIDDEN_Z],
                rgba=[0.15, 0.80, 1.0, 0.0],
                mass=0.0,
                contype=0,
                conaffinity=0,
                group=2,
                castshadow=0,
            )
        for i in range(MAX_PATH_SEGS):
            spec.worldbody.add_geom(
                name=f"path_{i}",
                type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                size=[0.02, 0.05, 0.0],
                pos=[0.0, 0.0, HIDDEN_Z],
                rgba=[0.15, 0.80, 1.0, 0.0],
                mass=0.0,
                contype=0,
                conaffinity=0,
                group=2,
                castshadow=0,
            )
        spec.worldbody.add_geom(
            name="goal_hl",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.14, 0.0, 0.0],
            pos=[0.0, 0.0, HIDDEN_Z],
            rgba=[1.0, 0.25, 0.25, 0.0],
            mass=0.0,
            contype=0,
            conaffinity=0,
            group=2,
            castshadow=0,
        )
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return model, data

    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.twist.twist
        now = time.monotonic()
        if self._last_odom_wall is not None:
            dt = min(max(now - self._last_odom_wall, 0.0), 0.1)
            self.left_angle += (t.linear.x - t.angular.z * self.wheel_sep / 2.0) / self.wheel_r * dt
            self.right_angle += (t.linear.x + t.angular.z * self.wheel_sep / 2.0) / self.wheel_r * dt
        self._last_odom_wall = now
        self.room.set_odom(
            (p.x, p.y, p.z, q.w, q.x, q.y, q.z, t.linear.x, t.angular.z)
        )

    def on_scan(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges, dtype=float)
        n = ranges.size
        if n == 0:
            self.room.set_scan(np.zeros(0), np.zeros(0))
            return
        if msg.angle_increment != 0.0:
            angles = msg.angle_min + np.arange(n) * msg.angle_increment
        else:
            angles = np.linspace(msg.angle_min, msg.angle_max, n, endpoint=n > 1)
        if n > MAX_SCAN:
            idx = np.linspace(0, n - 1, MAX_SCAN).astype(int)
            ranges = ranges[idx]
            angles = angles[idx]
        self.room.set_scan(ranges, angles)

    def on_markers(self, msg: MarkerArray) -> None:
        self.room.set_markers(msg)

    def on_status(self, msg: String) -> None:
        self.room.set_status(msg.data)

    def on_joints(self, msg: JointState) -> None:
        try:
            i = msg.name.index("left_wheel_joint")
            j = msg.name.index("right_wheel_joint")
        except ValueError:
            return
        if i >= len(msg.position) or j >= len(msg.position):
            return
        self.room.set_joints(float(msg.position[i]), float(msg.position[j]))

    def _apply_odom(self, data, odom) -> None:
        if odom is None:
            return
        x, y, z, qw, qx, qy, qz, _v, _w = odom
        norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        if norm < 1e-9:
            qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0
        else:
            qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
        data.qpos[self.root_adr + 0] = x
        data.qpos[self.root_adr + 1] = y
        data.qpos[self.root_adr + 2] = z
        data.qpos[self.root_adr + 3] = qw
        data.qpos[self.root_adr + 4] = qx
        data.qpos[self.root_adr + 5] = qy
        data.qpos[self.root_adr + 6] = qz

    def _apply_wheels(self, data, joints) -> None:
        if joints is not None:
            self.left_angle = joints[0]
            self.right_angle = joints[1]
        data.qpos[self.left_adr] = self.left_angle
        data.qpos[self.right_adr] = self.right_angle

    def _apply_scan(self, model, scan) -> None:
        if not self.show_scan or scan is None or scan[0].size == 0:
            model.geom_rgba[self.scan_ids, 3] = 0.0
            return
        ranges, angles = scan
        n = ranges.size
        rs = np.zeros(MAX_SCAN)
        an = np.zeros(MAX_SCAN)
        rs[:n] = ranges
        an[:n] = angles
        valid = (
            np.isfinite(rs)
            & (rs > 0.0)
            & (rs < 1e3)
        )
        xs = np.where(valid, rs * np.cos(an), 0.0)
        ys = np.where(valid, rs * np.sin(an), 0.0)
        pos = np.stack([xs, ys, np.zeros(MAX_SCAN)], axis=1)
        pos[~valid] = (0.0, 0.0, HIDDEN_Z)
        model.geom_pos[self.scan_ids] = pos
        model.geom_rgba[self.scan_ids, 3] = np.where(valid, 0.85, 0.0)

    def _apply_markers(self, model, data, markers) -> None:
        model.geom_pos[self.wp_ids] = (0.0, 0.0, HIDDEN_Z)
        model.geom_rgba[self.wp_ids, 3] = 0.0
        model.geom_pos[self.path_ids] = (0.0, 0.0, HIDDEN_Z)
        model.geom_rgba[self.path_ids, 3] = 0.0
        model.geom_pos[self.goal_id] = (0.0, 0.0, HIDDEN_Z)
        model.geom_rgba[self.goal_id, 3] = 0.0
        data.geom_xpos[self.wp_ids] = (0.0, 0.0, HIDDEN_Z)
        data.geom_xpos[self.path_ids] = (0.0, 0.0, HIDDEN_Z)
        data.geom_xpos[self.goal_id] = (0.0, 0.0, HIDDEN_Z)
        if not self.show_waypoints or markers is None:
            return
        wp_i = 0
        path_i = 0
        for m in markers.markers:
            if m.action != Marker.ADD:
                continue
            if m.type == Marker.SPHERE_LIST and m.ns == "waypoints":
                a = m.color.a if m.color.a > 0.0 else 1.0
                rgba = [m.color.r, m.color.g, m.color.b, a]
                for p in m.points:
                    if wp_i >= MAX_WAYPOINTS:
                        break
                    pos = (p.x, p.y, p.z)
                    model.geom_pos[self.wp_ids[wp_i]] = pos
                    model.geom_rgba[self.wp_ids[wp_i]] = rgba
                    data.geom_xpos[self.wp_ids[wp_i]] = pos
                    wp_i += 1
            elif m.type == Marker.LINE_STRIP and m.ns == "path" and self.show_path:
                a = m.color.a if m.color.a > 0.0 else 0.55
                rgba = [m.color.r, m.color.g, m.color.b, a]
                pts = list(m.points)
                for p0, p1 in zip(pts, pts[1:]):
                    if path_i >= MAX_PATH_SEGS:
                        break
                    d = np.array([p1.x - p0.x, p1.y - p0.y, p1.z - p0.z])
                    length = float(np.linalg.norm(d))
                    if length < 1e-6:
                        continue
                    mid = (
                        0.5 * (p0.x + p1.x),
                        0.5 * (p0.y + p1.y),
                        0.5 * (p0.z + p1.z),
                    )
                    q = quat_z_to(d)
                    gid = self.path_ids[path_i]
                    model.geom_pos[gid] = mid
                    model.geom_quat[gid] = q
                    model.geom_size[gid, 1] = length / 2.0
                    model.geom_rgba[gid] = rgba
                    data.geom_xpos[gid] = mid
                    data.geom_xmat[gid] = quat_to_mat(q)
                    path_i += 1
            elif m.type == Marker.SPHERE and m.ns == "current":
                pos = (m.pose.position.x, m.pose.position.y, m.pose.position.z)
                model.geom_pos[self.goal_id] = pos
                model.geom_rgba[self.goal_id, 3] = 1.0
                data.geom_xpos[self.goal_id] = pos

    def _apply(self, model, data) -> tuple:
        odom, scan, markers, status, joints = self.room.snapshot()
        self._apply_odom(data, odom)
        self._apply_wheels(data, joints)
        self._apply_scan(model, scan)
        return odom, status, markers

    def _overlay(self, viewer, odom, status: str) -> None:
        if odom is None:
            viewer.set_texts(
                [
                    (
                        mujoco.mjtFontScale.mjFONTSCALE_150,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        f"task: {status}",
                        "waiting for /odom",
                    )
                ]
            )
            return
        x, y, _z, qw, qx, qy, qz, v, w = odom
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        viewer.set_texts(
            [
                (
                    mujoco.mjtFontScale.mjFONTSCALE_150,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    f"task: {status}",
                    f"x={x:.2f} y={y:.2f} yaw={yaw:.2f}",
                ),
                (
                    mujoco.mjtFontScale.mjFONTSCALE_100,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    f"v={v:.2f} m/s  w={w:.2f} rad/s",
                    "",
                ),
            ]
        )

    def run(self) -> None:
        with mj_viewer.launch_passive(self.model, self.data) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:] = [0.0, 0.0, 0.4]
                viewer.cam.distance = 11.0
                viewer.cam.azimuth = 45.0
                viewer.cam.elevation = -40.0
            while viewer.is_running():
                now = time.monotonic()
                with viewer.lock():
                    odom, status, markers = self._apply(self.model, self.data)
                    mujoco.mj_forward(self.model, self.data)
                    self._apply_markers(self.model, self.data, markers)
                    if self.follow and odom is not None:
                        viewer.cam.lookat[0] = odom[0]
                        viewer.cam.lookat[1] = odom[1]
                        viewer.cam.lookat[2] = 0.3
                viewer.sync()
                self._overlay(viewer, odom, status)
                elapsed = time.monotonic() - now
                if elapsed < 1.0 / 60.0:
                    time.sleep(1.0 / 60.0 - elapsed)


def main() -> None:
    rclpy.init()
    node = MujocoViewer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spin = threading.Thread(target=_spin, daemon=True)
    spin.start()

    def _close(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _close)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
