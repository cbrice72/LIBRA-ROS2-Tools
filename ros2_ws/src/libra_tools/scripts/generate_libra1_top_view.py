#!/usr/bin/env python3

"""
Draws the LIBRA-I model (URDF) from a top-down view with a transparent background.
Exportable either as a PNG of a single pose or a GIF of an entire run.

Usage:
    python3 generate_libra1_top_view.py --pose ROLL PITCH J1 J2 J3 MANIP
    python3 generate_libra1_top_view.py --csv FILE --row N
    python3 generate_libra1_top_view.py --bag DIR [--angles actual|target] [--speed X]

Inputs:
    --pose  Joint angles in LIBRA App order (deg).
    --csv   LIBRA-I trajectory CSV (see LIBRA App's shared/libra-1/trajectories/README.md);
              using `--row N` picks the Nth pose line (comments skipped).
    --bag   Rosbag folder (.db3) with sensor_msgs/JointState (rad).

Assumptions:
    - ROS 2 sourced.
    - URDF joint angles == LIBRA App joint angles.
    - `--crop-at-base` cuts the image at x = 0, i.e., the bottom of `path_visualizer.py`'s 2D plot.

Disclaimer:
    This script was generated with the help of Claude Opus 5.5.
    It was then edited by a human to ensure correctness and clarity.
"""


import argparse
import csv
import os
import sqlite3
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import xacro
from matplotlib.collections import PolyCollection
from PIL import Image


# Paths
LIBRA_PKG_DIR = Path(__file__).resolve().parents[2] / "libra"  # source package next to libra_tools
URDF_XACRO = LIBRA_PKG_DIR / "models" / "robots" / "libra1.urdf.xacro"

# Model
POSE_JOINTS = ("Roll", "Pitch", "J1", "J2", "J3", "Static-Manip")  # URDF joints, --pose order
POSE_COLUMNS = ("roll_deg", "pitch_deg", "j1_deg", "j2_deg", "j3_deg", "manip_deg")

# Bag
ANGLE_TOPICS = {"actual": "/joint_states", "target": "/joint_targets"}
NS_TO_S = 1e-9

# Output figures
MARGIN = 0.05  # arbitrary (m)
CYLINDER_SEGMENTS = 16  # arbitrary
FIG_WIDTH = 8.0  # arbitrary (in)
PNG_DPI = 300  # arbitrary
GIF_DPI = 75  # keeps GIF frames in memory small, arbitrary
GIF_FPS = 10  # arbitrary
DEFAULT_SPEED = 10.0  # recorded seconds per GIF second, arbitrary


def load_urdf():
    """
    Expands the LIBRA-I xacro, resolving `$(find libra)` to the source package instead of
    the install folder.
    """
    with tempfile.TemporaryDirectory() as prefix:
        # Create a fake install folder so xacro can find the package
        # (since it doesn't use AMENT_PREFIX_PATH)
        index_dir = Path(prefix, "share", "ament_index", "resource_index", "packages")
        index_dir.mkdir(parents=True)
        (index_dir / "libra").touch()
        Path(prefix, "share", "libra").symlink_to(LIBRA_PKG_DIR)

        ament_prefix_path = os.environ.get("AMENT_PREFIX_PATH", "")
        os.environ["AMENT_PREFIX_PATH"] = prefix + os.pathsep + ament_prefix_path
        return ET.fromstring(xacro.process_file(str(URDF_XACRO)).toxml())


def read_stl(path):
    """
    Reads a binary STL file's triangles as an [n, 3, 3] array, in file units.
    """
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little")
    if len(data) != 84 + 50 * count:  # STL spec: header + 50 bytes per triangle
        raise SystemExit(f"{path} is not a binary STL.")

    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])

    return np.frombuffer(data, dtype=record, count=count, offset=84)["vertices"].astype(float)


def cylinder_triangles(radius, length):
    """
    Builds a closed cylinder (along z, centered on its origin) as [n, 3, 3] triangles (m).
    """
    # The cylinder is built as a ring of triangles with two caps
    angles = np.linspace(0.0, 2 * np.pi, CYLINDER_SEGMENTS + 1)
    ring = np.column_stack(
        [radius * np.cos(angles), radius * np.sin(angles), np.zeros_like(angles)]
    )
    bottom = ring - [0.0, 0.0, length / 2]
    top = ring + [0.0, 0.0, length / 2]
    bottom_center = np.tile([0.0, 0.0, -length / 2], (CYLINDER_SEGMENTS, 1))

    sides = [
        np.stack([bottom[:-1], bottom[1:], top[:-1]], axis=1),
        np.stack([top[:-1], bottom[1:], top[1:]], axis=1),
    ]
    caps = [
        np.stack([bottom_center, bottom[:-1], bottom[1:]], axis=1),
        np.stack([-bottom_center, top[:-1], top[1:]], axis=1),
    ]

    return np.concatenate(sides + caps)


def axis_rotation(axis, angle):
    """
    Builds the 4x4 rotation about an axis by angle (rad) using the Rodrigues formula.
    """
    k = np.array(axis) / np.linalg.norm(axis)  # normalize
    k_cross = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])

    transform = np.eye(4)
    transform[:3, :3] = (
        # Rodrigues formula: R = I + sin(theta) * K + (1 - cos(theta)) * K^2
        np.eye(3) + np.sin(angle) * k_cross + (1 - np.cos(angle)) * k_cross @ k_cross
    )

    return transform


def origin_transform(origin):
    """
    Converts a URDF <origin> (xyz, fixed-axis rpy) to a 4x4 homogeneous transform.
    """
    if origin is None:
        return np.eye(4)  # identity

    roll, pitch, yaw = (float(v) for v in origin.get("rpy", "0 0 0").split())
    transform = (
        axis_rotation([0, 0, 1], yaw)
        @ axis_rotation([0, 1, 0], pitch)
        @ axis_rotation([1, 0, 0], roll)
    )
    transform[:3, 3] = [float(v) for v in origin.get("xyz", "0 0 0").split()]

    return transform


def load_visuals(robot):
    """
    Reads every mesh and cylinder visual of a URDF; other shapes are skipped.
    """
    # Look up every material's RGBA color
    named_colors = {
        material.get("name"): [float(v) for v in material.find("color").get("rgba").split()]
        for material in robot.findall("material")
    }

    # Collect every visual's attributes
    visuals = []
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            cylinder = visual.find("geometry/cylinder")
            if mesh is not None:
                # Meshes are scaled in the URDF, so apply the scale to the triangles
                scale = [float(v) for v in mesh.get("scale", "1 1 1").split()]
                mesh_path = mesh.get("filename").replace("package://libra", str(LIBRA_PKG_DIR))
                triangles = read_stl(Path(mesh_path)) * scale
            elif cylinder is not None:
                # Cylinders are built from their radius and length; no STL needed
                radius, length = float(cylinder.get("radius")), float(cylinder.get("length"))
                triangles = cylinder_triangles(radius, length)
            else:
                continue

            # Move the visual into its link's frame
            to_link = origin_transform(visual.find("origin"))
            material = visual.find("material")
            color = named_colors.get(material.get("name") if material is not None else None)
            visuals.append(
                (
                    link.get("name"),
                    triangles @ to_link[:3, :3].T + to_link[:3, 3],
                    color or [0.5, 0.5, 0.5, 1.0],
                )
            )

    return visuals


def compute_link_poses(robot, joint_angles):
    """
    Walks the joint tree from base_link.
    """
    # Build a parent-child map
    child_joints = {}
    for joint in robot.findall("joint"):
        child_joints.setdefault(joint.find("parent").get("link"), []).append(joint)

    # Get pose of every link relative to base_link
    link_poses = {"base_link": np.eye(4)}
    to_visit = ["base_link"]
    while to_visit:
        parent = to_visit.pop()
        for joint in child_joints.get(parent, []):
            child = joint.find("child").get("link")
            pose = link_poses[parent] @ origin_transform(joint.find("origin"))
            if joint.get("type") in ("revolute", "continuous"):
                # Apply the joint's rotation using provided joint angles
                axis = [float(v) for v in joint.find("axis").get("xyz").split()]
                pose = pose @ axis_rotation(axis, joint_angles.get(joint.get("name"), 0.0))

            link_poses[child] = pose
            to_visit.append(child)
    
    return link_poses


def place_visuals(robot, visuals, joint_angles):
    """
    Poses the robot and moves every visual into base_link.
    """
    link_poses = compute_link_poses(robot, joint_angles)
    triangles = np.concatenate(
        [mesh @ link_poses[link][:3, :3].T + link_poses[link][:3, 3] for link, mesh, _ in visuals]
    )
    colors = np.concatenate([np.tile(color, (len(mesh), 1)) for _, mesh, color in visuals])

    order = np.argsort(triangles[:, :, 2].mean(axis=1))  # sort by average Z to draw topmost last
    
    return triangles[order], colors[order]


def read_pose_row(csv_path, row):
    """
    Reads the joint angles (deg) of the Nth pose line (1-based, comments skipped) of a
    trajectory CSV.
    """
    with open(csv_path, newline="") as f:
        # Ignore blank lines and comments
        lines = [line for line in f if line.strip() and not line.lstrip().startswith("#")]

    poses = list(csv.DictReader(lines))
    if not 1 <= row <= len(poses):
        raise SystemExit(f"Row {row} is outside {csv_path} (poses 1 to {len(poses)}).")
    
    return [float(poses[row - 1].get(column) or 0.0) for column in POSE_COLUMNS]


def read_bag_angles(bag_dir, angles):
    """
    Reads the specified joint angles from a rosbag.
    """
    from rclpy.serialization import deserialize_message  # requires ROS2 sourced
    from sensor_msgs.msg import JointState

    # Load database and find topics of interest
    db = sqlite3.connect(next(Path(bag_dir).glob("*.db3")))
    topics = dict(db.execute("SELECT id, name FROM topics"))
    topic_ids = [topic_id for topic_id, name in topics.items() if name in ANGLE_TOPICS.values()]

    # Filter messages via SQL, extract joint angles
    # (NOTE: this is faster than iterating over all messages in Python)
    times, rows = [], []
    manip_angle = None  # static, so any of its values is enough (rad)
    for topic_id, stamp, data in db.execute(
        "SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN "
        f"({','.join('?' * len(topic_ids))})",
        topic_ids,
    ):
        msg = deserialize_message(data, JointState)
        if manip_angle is None and "Static-Manip" in msg.name:
            manip_angle = msg.position[msg.name.index("Static-Manip")]
        if topics[topic_id] == ANGLE_TOPICS[angles] and "J1" in msg.name:
            times.append(stamp * NS_TO_S)
            rows.append([msg.position[msg.name.index(name)] for name in POSE_JOINTS[:5]])

    db.close()
    if not rows:
        raise SystemExit(f"No arm joint angles on {ANGLE_TOPICS[angles]} in {bag_dir}.")
    if manip_angle is None:
        print("No Static-Manip angle in /joint_states; drawing the manipulator at 0 deg.")
        manip_angle = 0.0

    order = np.argsort(times)

    return np.array(times)[order], np.column_stack([rows, np.full(len(rows), manip_angle)])[order]


def make_figure(bounds, dpi):
    """
    Builds an empty, transparent figure, rotated such that LIBRA-I's 2-DoF joint renders at the bottom.
    """
    xmin, xmax, ymin, ymax = bounds

    fig = plt.figure(figsize=(FIG_WIDTH, FIG_WIDTH * (xmax - xmin) / (ymax - ymin)), dpi=dpi)
    fig.patch.set_alpha(0.0)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(ymax, ymin)  # +y left
    ax.set_ylim(xmin, xmax)  # +x up
    ax.axis("off")

    collection = PolyCollection([], edgecolors="none", antialiased=False)
    ax.add_collection(collection)

    return fig, collection


def draw(collection, triangles, colors):
    """
    Draws posed triangles in a figure.
    """
    collection.set_verts(triangles[:, :, [1, 0]])
    collection.set_facecolor(colors)


def to_gif_frame(fig):
    """
    Renders a figure into a palette image for the GIF, with transparent pixels at index 255.
    """
    fig.canvas.draw()  # render the figure into the canvas
    rgba = np.asarray(fig.canvas.buffer_rgba())

    # Convert to a palette image with 255 colors
    frame = Image.fromarray(rgba[:, :, :3]).quantize(colors=255)
    indices = np.array(frame)
    indices[rgba[:, :, 3] < 128] = 255  # transparent pixels

    # Ensure the palette is the same for every frame, so the GIF doesn't flicker
    transparent_frame = Image.fromarray(indices, mode="P")
    transparent_frame.putpalette(frame.getpalette())
    
    return transparent_frame


def main():
    # ======== ARGS ==========

    parser = argparse.ArgumentParser(
        description="Draws the LIBRA-I model (URDF) from a top-down view with a transparent background." "Exportable either as a PNG of a single pose or a GIF of an entire run.",
        epilog="examples:\n"
        "  %(prog)s --pose 0 0 -15 80 -30 0\n"
        "  %(prog)s --csv <LIBRA-App>/shared/libra-1/trajectories/sdc_24_poses.csv --row 3\n"
        "  %(prog)s --bag <run>/logs/rosbag2_<date>_full --angles target --speed 20\n\n"
        "Prints the image edges in base_link: set the same axis limits on the graph "
        "(graph X = base_link y, reversed; graph Y = base_link x) to overlay it.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    source = parser.add_mutually_exclusive_group(required=True)

    source.add_argument(
        "-p",
        "--pose",
        nargs=6,
        type=float,
        metavar=("ROLL", "PITCH", "J1", "J2", "J3", "MANIP"),
        help="joint angles (deg); MANIP must be one of -90, -45, 0, 45, 90",
    )
    source.add_argument("-c", "--csv", type=Path, help="LIBRA-I trajectory CSV (needs --row)")
    source.add_argument(
        "-b", "--bag", type=Path, help="rosbag folder; makes a GIF of the whole run"
    )
    parser.add_argument(
        "-r", "--row", type=int, help="pose line in the CSV (1-based, comments skipped)"
    )
    parser.add_argument(
        "-a",
        "--angles",
        choices=ANGLE_TOPICS,
        default="actual",
        help="bag angles to draw: actual (/joint_states, default) or target (/joint_targets)",
    )
    parser.add_argument(
        "-s",
        "--speed",
        type=float,
        default=DEFAULT_SPEED,
        help=f"animation speed (default {DEFAULT_SPEED:g})",
    )
    parser.add_argument(
        "--crop-at-base",
        action="store_true",
        help="crop the image at x = 0; useful for overlaying on 2D plots (default: whole robot)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="output file (default libra1_top_view.png, or libra1_top_view_<angles>.gif for --bag)",
    )

    args = parser.parse_args()

    # ========== PREP ==========

    plt.switch_backend("Agg")  # headless rendering

    # Check args
    if args.csv is not None and args.row is None:
        parser.error("--csv needs --row")

    is_gif = args.bag is not None
    output = args.output or Path(
        f"libra1_top_view_{args.angles}.gif" if is_gif else "libra1_top_view.png"
    )

    # Joint angles: one pose, or one per GIF frame from the bag (rad)
    if is_gif:
        times, bag_angles = read_bag_angles(args.bag, args.angles)
        frame_times = np.arange(times[0], times[-1], args.speed / GIF_FPS)  # (s)
        latest = np.searchsorted(times, frame_times, side="right") - 1  # last message per frame
        poses = bag_angles[latest]  # (rad)
    else:
        pose_deg = args.pose if args.pose is not None else read_pose_row(args.csv, args.row)
        poses = np.radians([pose_deg])

    # Every pose joint must exist
    robot = load_urdf()
    urdf_joints = {joint.get("name") for joint in robot.findall("joint")}
    missing_joints = [name for name in POSE_JOINTS if name not in urdf_joints]
    if missing_joints:
        raise SystemExit(
            f"URDF has no joint named {', '.join(missing_joints)}. Update POSE_JOINTS."
        )

    visuals = load_visuals(robot)

    # ========== CALCULATIONS ==========

    # Bounds must cover every pose
    lowers, uppers = [], []  # [x, y] min and max of each pose (m)
    for pose in poses:
        triangles, _ = place_visuals(robot, visuals, dict(zip(POSE_JOINTS, pose)))
        corners = triangles[:, :, :2].reshape(-1, 2)
        if args.crop_at_base:
            corners = corners[corners[:, 0] >= 0.0]

        lowers.append(corners.min(axis=0))
        uppers.append(corners.max(axis=0))

    (xmin, ymin), (xmax, ymax) = np.min(lowers, axis=0), np.max(uppers, axis=0)
    xmin = 0.0 if args.crop_at_base else xmin - MARGIN
    bounds = (xmin, xmax + MARGIN, ymin - MARGIN, ymax + MARGIN)  # (m)

    # ========== RENDERING ==========

    if not is_gif:
        # Draw a single pose as a PNG
        fig, collection = make_figure(bounds, PNG_DPI)
        draw(collection, *place_visuals(robot, visuals, dict(zip(POSE_JOINTS, poses[0]))))
        fig.savefig(output, dpi=PNG_DPI, transparent=True)

        print(
            f"Pose (deg): roll {pose_deg[0]:g}, pitch {pose_deg[1]:g}, J1 {pose_deg[2]:g}, "
            f"J2 {pose_deg[3]:g}, J3 {pose_deg[4]:g}, manipulator {pose_deg[5]:g}"
        )
    else:
        # Draw every pose in order as a GIF
        fig, collection = make_figure(bounds, GIF_DPI)
        frames = []
        for i, pose in enumerate(poses):
            draw(collection, *place_visuals(robot, visuals, dict(zip(POSE_JOINTS, pose))))
            frames.append(to_gif_frame(fig))
            if (i + 1) % 100 == 0:
                print(f"  Rendered frames ({i + 1}/{len(poses)})")

        frames[0].save(
            output,
            save_all=True,
            append_images=frames[1:],
            duration=round(1000 / GIF_FPS),
            loop=0,
            transparency=255,
            disposal=2,  # clear frame before drawing next
            optimize=False,
        )

        print(
            f"Run: {args.angles} angles from {ANGLE_TOPICS[args.angles]}, "
            f"{times[-1] - times[0]:.0f} s at {args.speed:g}x speed, "
            f"as frames ({len(frames)}) at {GIF_FPS} fps"
        )

    xmin, xmax, ymin, ymax = bounds
    
    print(
        f"Image edges in base_link (m): left y = {ymax:.3f}, right y = {ymin:.3f}, "
        f"bottom x = {xmin:.3f}, top x = {xmax:.3f}"
    )
    print(
        "  To overlay, use the same axis limits (graph X = base_link y, reversed; graph Y = base_link x)."
    )
    print(f"Saved {output.resolve()}")


if __name__ == "__main__":
    main()
