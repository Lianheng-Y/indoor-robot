#!/usr/bin/env python3
"""Indoor apartment scene for RViz, plus SDF/MJCF/PGM generators.

Runtime:
    ros2 run robot_bringup indoor_scene

Generators (run from the repo root):
    python3 src/robot_bringup/scripts/indoor_scene.py --write-sdf
    python3 src/robot_bringup/scripts/indoor_scene.py --write-mjcf
    python3 src/robot_bringup/scripts/indoor_scene.py --write-map
"""

import math
import sys
from pathlib import Path

WALL_H = 2.2
WALL_T = 0.2
INNER = 8.0  # 16 m interior, with 2.4 m doorways and wide furniture aisles
WALL_RGB = (0.82, 0.78, 0.72)
WOOD = (0.55, 0.38, 0.22)
DARK_WOOD = (0.42, 0.28, 0.16)
FABRIC = (0.32, 0.46, 0.62)
WHITE = (0.92, 0.92, 0.90)
STEEL = (0.72, 0.74, 0.78)
GREEN = (0.25, 0.62, 0.30)
NAVY = (0.22, 0.30, 0.45)
BLACK = (0.12, 0.12, 0.14)
COUNTER = (0.85, 0.84, 0.80)
TILE = (0.68, 0.70, 0.72)


def wall(name, x, y, sx, sy):
    return {
        "name": name,
        "pos": (x, y, WALL_H / 2.0),
        "size": (sx, sy, WALL_H),
        "rgb": WALL_RGB,
        "ns": "walls",
        "shape": "box",
    }


def box(name, x, y, z, sx, sy, sz, rgb, ns="furniture", map_=True):
    return {
        "name": name,
        "pos": (x, y, z),
        "size": (sx, sy, sz),
        "rgb": rgb,
        "ns": ns,
        "shape": "box",
        "map": map_,
    }


def cyl(name, x, y, z, r, h, rgb, ns="furniture", map_=True):
    return {
        "name": name,
        "pos": (x, y, z),
        "size": (r, h),
        "rgb": rgb,
        "ns": ns,
        "shape": "cyl",
        "map": map_,
    }


def outer_walls():
    span = 2.0 * INNER + 2.0 * WALL_T
    return [
        wall("wall_south", 0.0, -INNER - WALL_T / 2.0, span, WALL_T),
        wall("wall_north", 0.0, INNER + WALL_T / 2.0, span, WALL_T),
        wall("wall_west", -INNER - WALL_T / 2.0, 0.0, WALL_T, span),
        wall("wall_east", INNER + WALL_T / 2.0, 0.0, WALL_T, span),
    ]


def interior_walls():
    t = 0.15
    boxes = []
    # Doorways span x=[-4.4, -2.0] and x=[3.8, 6.2], both 2.4 m wide.
    y = 2.6
    boxes += [
        wall("wall_y_left", -6.25, y, 3.70, t),
        wall("wall_y_mid", 0.90, y, 5.80, t),
        wall("wall_y_right", 7.15, y, 1.90, t),
    ]
    # Kitchen doorway spans y=[-4.8, -2.4], also 2.4 m wide.
    x = 2.0
    boxes += [
        wall("wall_x_south", x, -6.45, t, 3.30),
        wall("wall_x_north", x, 0.10, t, 5.00),
    ]
    boxes.append(wall("wall_divider", 0.5, 5.30, t, 5.40))
    return boxes


def furniture():
    items = []

    def add(b, map_=True):
        b.setdefault("map", map_)
        items.append(b)

    # Living room
    add(box("rug_living", -5.0, -3.0, 0.015, 3.2, 2.4, 0.03, NAVY, map_=False))
    add(box("sofa_seat", -5.0, -5.8, 0.22, 2.4, 1.0, 0.44, FABRIC))
    add(box("sofa_back", -5.0, -6.22, 0.55, 2.4, 0.28, 0.85, FABRIC))
    add(box("sofa_arm_l", -6.28, -5.8, 0.40, 0.22, 1.0, 0.55, FABRIC))
    add(box("sofa_arm_r", -3.72, -5.8, 0.40, 0.22, 1.0, 0.55, FABRIC))
    add(box("sofa_cushion_l", -5.48, -5.75, 0.50, 0.85, 0.85, 0.12, (0.42, 0.58, 0.72)))
    add(box("sofa_cushion_r", -4.52, -5.75, 0.50, 0.85, 0.85, 0.12, (0.42, 0.58, 0.72)))
    add(box("coffee_top", -5.0, -3.0, 0.40, 1.15, 0.62, 0.06, DARK_WOOD))
    add(box("coffee_legs", -5.0, -3.0, 0.18, 0.95, 0.48, 0.32, DARK_WOOD))
    add(box("tv_stand", -5.0, 0.70, 0.25, 1.8, 0.42, 0.50, DARK_WOOD))
    add(box("tv_screen", -5.0, 0.74, 0.95, 1.45, 0.06, 0.82, BLACK))
    add(cyl("plant_pot_living", -6.12, 0.70, 0.20, 0.22, 0.40, (0.55, 0.35, 0.25)))
    add(box("plant_leaves_living", -6.12, 0.70, 0.72, 0.55, 0.55, 0.65, GREEN, map_=False))
    add(cyl("column", -1.5, -1.5, WALL_H / 2.0, 0.28, WALL_H, (0.62, 0.60, 0.58), ns="walls"))

    # Kitchen
    add(box("kitchen_counter", 7.52, -1.4, 0.45, 0.90, 2.60, 0.90, COUNTER))
    add(box("kitchen_top", 7.52, -1.4, 0.93, 0.96, 2.70, 0.06, (0.35, 0.35, 0.38)))
    add(box("kitchen_upper", 7.725, -1.4, 1.70, 0.55, 2.60, 0.70, COUNTER))
    add(box("fridge", 7.55, 0.35, 0.95, 0.85, 0.80, 1.90, STEEL))
    add(box("stove", 7.52, -0.55, 0.99, 0.70, 0.58, 0.05, BLACK, map_=False))
    add(box("island", 4.50, -0.90, 0.45, 1.10, 0.75, 0.90, DARK_WOOD))
    add(box("island_top", 4.50, -0.90, 0.93, 1.20, 0.85, 0.06, (0.35, 0.35, 0.38)))
    add(box("dining_top", 5.00, -5.45, 0.38, 1.50, 0.90, 0.07, WOOD))
    add(box("dining_legs", 5.00, -5.45, 0.17, 1.15, 0.65, 0.34, DARK_WOOD))
    for i, (cx, cy) in enumerate([(4.04, -5.45), (5.96, -5.45), (5.00, -6.11), (5.00, -4.79)]):
        add(box(f"chair_{i}", cx, cy, 0.23, 0.42, 0.42, 0.46, (0.50, 0.36, 0.24)))

    # Bedroom
    add(box("bed_frame", -4.0, 5.25, 0.20, 2.10, 1.80, 0.40, DARK_WOOD))
    add(box("mattress", -4.0, 5.25, 0.49, 2.00, 1.70, 0.18, WHITE))
    add(box("blanket", -4.0, 4.90, 0.58, 2.00, 1.05, 0.08, (0.45, 0.58, 0.72)))
    add(box("pillow", -4.0, 5.87, 0.61, 1.45, 0.42, 0.12, WHITE))
    add(box("headboard", -4.0, 6.27, 0.75, 2.10, 0.14, 0.90, DARK_WOOD))
    add(box("nightstand_l", -5.30, 6.00, 0.25, 0.50, 0.50, 0.50, WOOD))
    add(box("nightstand_r", -2.70, 6.00, 0.25, 0.50, 0.50, 0.50, WOOD))
    add(box("wardrobe", -7.64, 5.40, 1.05, 0.72, 1.80, 2.10, WOOD))
    add(box("rug_bed", -4.0, 4.10, 0.015, 2.4, 1.0, 0.03, (0.55, 0.48, 0.40), map_=False))

    # Study
    add(box("desk_top", 4.70, 5.25, 0.38, 1.70, 0.75, 0.06, WOOD))
    add(box("desk_legs", 4.70, 5.25, 0.17, 1.35, 0.50, 0.34, DARK_WOOD))
    add(box("desk_chair", 4.70, 4.625, 0.28, 0.50, 0.50, 0.56, (0.35, 0.38, 0.42)))
    add(box("bookshelf", 1.575, 7.82, 0.95, 2.00, 0.36, 1.90, DARK_WOOD))
    add(box("books_a", 1.225, 7.82, 1.35, 0.55, 0.28, 0.45, (0.72, 0.35, 0.30), map_=False))
    add(box("books_b", 1.875, 7.82, 1.35, 0.45, 0.28, 0.40, (0.30, 0.48, 0.66), map_=False))
    add(box("books_c", 2.375, 7.82, 0.55, 0.40, 0.28, 0.35, (0.85, 0.68, 0.30), map_=False))
    add(cyl("plant_pot_study", 6.80, 7.80, 0.18, 0.20, 0.36, (0.55, 0.35, 0.25)))
    add(box("plant_leaves_study", 6.80, 7.80, 0.65, 0.50, 0.50, 0.55, GREEN, map_=False))

    # Window panes (visual only)
    add(box("window_s1", -4.0, -7.92, 1.30, 1.60, 0.06, 1.00, (0.55, 0.75, 0.90), ns="windows", map_=False))
    add(box("window_s2", 1.0, -7.92, 1.30, 1.60, 0.06, 1.00, (0.55, 0.75, 0.90), ns="windows", map_=False))
    add(box("window_w", -7.92, 0.2, 1.30, 0.06, 1.60, 1.00, (0.55, 0.75, 0.90), ns="windows", map_=False))
    add(box("window_e", 7.92, 4.8, 1.30, 0.06, 1.60, 1.00, (0.55, 0.75, 0.90), ns="windows", map_=False))
    return items


def floor_box():
    span = 2.0 * INNER
    return box(
        "floor", 0.0, 0.0, -0.04, span, span, 0.08, (0.50, 0.37, 0.24), ns="floor", map_=False
    )


def scene_boxes():
    return [floor_box()] + outer_walls() + interior_walls() + furniture()


def write_sdf(path: Path) -> None:
    links = []
    for i, b in enumerate(scene_boxes()):
        if not b.get("map", True) and b["name"] != "floor":
            continue
        if b["shape"] == "box":
            geo = (
                "<box>"
                f"<size>{b['size'][0]} {b['size'][1]} {b['size'][2]}</size>"
                "</box>"
            )
            pose = f"{b['pos'][0]} {b['pos'][1]} {b['pos'][2]} 0 0 0"
        else:
            geo = (
                "<cylinder>"
                f"<radius>{b['size'][0]}</radius>"
                f"<length>{b['size'][1]}</length>"
                "</cylinder>"
            )
            pose = f"{b['pos'][0]} {b['pos'][1]} {b['pos'][2]} 0 0 0"
        r, g, bl = b["rgb"]
        name = b["name"]
        links.append(f"""
      <link name="{name}">
        <pose>{pose}</pose>
        <collision name="{name}_collision">
          <geometry>{geo}</geometry>
        </collision>
        <visual name="{name}_visual">
          <geometry>{geo}</geometry>
          <material>
            <ambient>{r} {g} {bl} 1</ambient>
            <diffuse>{r} {g} {bl} 1</diffuse>
          </material>
        </visual>
      </link>""")
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="indoor_world">
    <gravity>0 0 -9.81</gravity>
    <physics name="1ms" type="gz::physics::dart::DART">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre</render_engine>
    </plugin>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <direction>-0.4 0.3 -1</direction>
    </light>
    <light name="living_light" type="point">
      <pose>-2  -2  2.0  0 0 0</pose>
      <diffuse>0.7 0.7 0.65 1</diffuse>
      <attenuation><range>8</range><constant>0.3</constant><linear>0.15</linear></attenuation>
    </light>
    <light name="bedroom_light" type="point">
      <pose>-2.5 3.4 2.0 0 0 0</pose>
      <diffuse>0.65 0.65 0.7 1</diffuse>
      <attenuation><range>6</range><constant>0.3</constant><linear>0.15</linear></attenuation>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <material><ambient>0.32 0.32 0.32 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="apartment">
      <static>true</static>{"".join(links)}
    </model>
  </world>
</sdf>
"""
    path.write_text(sdf, encoding="utf-8")
    print(f"wrote {path}")


def write_map(path: Path, res: float = 0.05) -> None:
    half = INNER + WALL_T
    n = int(round(2.0 * half / res))
    grid = [0] * (n * n)
    # Free space inside the apartment.
    for j in range(n):
        y = -half + (j + 0.5) * res
        for i in range(n):
            x = -half + (i + 0.5) * res
            if abs(x) < INNER and abs(y) < INNER:
                grid[j * n + i] = 254
    for b in scene_boxes():
        if not b.get("map", True):
            continue
        if b["shape"] == "box":
            sx, sy, _ = b["size"]
            x0 = b["pos"][0] - sx / 2.0
            x1 = b["pos"][0] + sx / 2.0
            y0 = b["pos"][1] - sy / 2.0
            y1 = b["pos"][1] + sy / 2.0
        else:
            r = b["size"][0]
            x0 = b["pos"][0] - r
            x1 = b["pos"][0] + r
            y0 = b["pos"][1] - r
            y1 = b["pos"][1] + r
        i0 = max(0, int((x0 + half) / res))
        i1 = min(n - 1, int((x1 + half) / res))
        j0 = max(0, int((y0 + half) / res))
        j1 = min(n - 1, int((y1 + half) / res))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if b["shape"] == "cyl":
                    x = -half + (i + 0.5) * res
                    y = -half + (j + 0.5) * res
                    if math.hypot(x - b["pos"][0], y - b["pos"][1]) > b["size"][0]:
                        continue
                grid[j * n + i] = 0
    lines = [f"P2", f"# indoor apartment {2*half} m x {2*half} m", f"{n} {n}", "255"]
    for j in reversed(range(n)):
        lines.append(" ".join(str(v) for v in grid[j * n:(j + 1) * n]))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {path} ({n}x{n})")


def write_mjcf(path: Path) -> None:
    geoms = []
    for b in scene_boxes():
        x, y, z = b["pos"]
        rr, gg, bb = b["rgb"]
        alpha = 0.45 if b["ns"] == "windows" else 1.0
        if b["shape"] == "box":
            sx, sy, sz = b["size"]
            size = f"{sx / 2:.4f} {sy / 2:.4f} {sz / 2:.4f}"
            kind = "box"
        else:
            r, h = b["size"]
            size = f"{r:.4f} {h / 2:.4f}"
            kind = "cylinder"
        geoms.append(
            f'    <geom name="{b["name"]}" type="{kind}" pos="{x:.4f} {y:.4f} {z:.4f}" '
            f'size="{size}" rgba="{rr:.3f} {gg:.3f} {bb:.3f} {alpha:.2f}" '
            f'contype="0" conaffinity="0"/>'
        )
    xml = f"""<?xml version="1.0" ?>
<mujoco model="indoor_apartment">
  <compiler angle="radian" autolimits="true"/>
  <option gravity="0 0 0" timestep="0.01">
    <flag contact="disable" gravity="disable"/>
  </option>
  <visual>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1"/>
    <quality shadowsize="2048"/>
  </visual>
  <asset>
    <texture name="skybox" type="skybox" builtin="gradient"
             rgb1="0.55 0.70 0.90" rgb2="0.95 0.95 0.95" width="256" height="256"/>
  </asset>
  <worldbody>
    <light name="sun" type="directional" pos="0 0 10" dir="-0.4 0.3 -1"
           castshadow="true" diffuse="0.85 0.85 0.85"/>
    <light name="living_light" type="point" pos="-2 -2 2.0" diffuse="0.7 0.7 0.65"/>
    <light name="bedroom_light" type="point" pos="-2.5 3.4 2.0" diffuse="0.65 0.65 0.7"/>
    <geom name="mujoco_ground" type="plane" size="30 30 0.1" pos="0 0 -0.082"
          rgba="0.42 0.40 0.38 1" contype="0" conaffinity="0"/>
{chr(10).join(geoms)}
  </worldbody>
</mujoco>
"""
    path.write_text(xml, encoding="utf-8")
    print(f"wrote {path}")


def publish() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("indoor_scene")
    frame = node.declare_parameter("frame_id", "map").value
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )
    pub = node.create_publisher(MarkerArray, "environment_markers", qos)

    def make_array() -> MarkerArray:
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, b in enumerate(scene_boxes()):
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = node.get_clock().now().to_msg()
            m.ns = b["ns"]
            m.id = i + 1
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b = b["rgb"]
            m.color.a = 0.55 if b["ns"] == "windows" else 1.0
            if b["shape"] == "box":
                m.type = Marker.CUBE
                m.pose.position.x, m.pose.position.y, m.pose.position.z = b["pos"]
                m.scale.x, m.scale.y, m.scale.z = b["size"]
            else:
                m.type = Marker.CYLINDER
                m.pose.position.x, m.pose.position.y, m.pose.position.z = b["pos"]
                m.scale.x = m.scale.y = 2.0 * b["size"][0]
                m.scale.z = b["size"][1]
            markers.markers.append(m)
        return markers

    pub.publish(make_array())
    timer = node.create_timer(2.0, lambda: pub.publish(make_array()))
    node.get_logger().info("Indoor scene ready on /environment_markers")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    root = Path(__file__).resolve().parents[3]
    if "--write-sdf" in sys.argv:
        write_sdf(root / "src/robot_description/worlds/indoor_world.sdf")
        return
    if "--write-mjcf" in sys.argv:
        write_mjcf(root / "src/robot_description/worlds/indoor_world.xml")
        return
    if "--write-map" in sys.argv:
        write_map(root / "src/robot_bringup/maps/demo_map.pgm")
        (root / "src/robot_bringup/maps/demo_map.yaml").write_text(
            "image: demo_map.pgm\n"
            "mode: trinary\n"
            "resolution: 0.05\n"
            f"origin: [{-INNER - WALL_T:.2f}, {-INNER - WALL_T:.2f}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n",
            encoding="utf-8",
        )
        return
    publish()


if __name__ == "__main__":
    main()
