#!/usr/bin/env python3
"""Automated converter from ROS 2 occupancy grid (PGM + YAML) to a full,
reusable Gazebo Harmonic SDF World (with exact coordinate preservation).

Preserves the ENTIRE 22_10_c7 map without cropping:
- Reads resolution, origin, negate, occupied_thresh, free_thresh directly from YAML.
- Applies exact ROS map_server Y-axis flip: map_y = (H - 1 - row).
- Losslessly merges ALL occupied pixels into maximal-area axis-aligned boxes
  (full-height 2.20 m walls with visual + collision).
- Consistently handles unknown space: creates a physical low containment curb
  (height 0.14 m, strictly inside unknown cells adjacent to free space) so the
  robot cannot traverse unknown space, while keeping the curb below the robot's
  simulated LiDAR plane (z = 0.275 m) so AMCL scan matching is not corrupted by
  phantom walls on unmapped open doorways.
- Verifies exact pixel-level round-trip fidelity (0 missed occupied cells,
  0 free cells encroached).
"""

import argparse
import json
import math
import os
import struct
import time
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation, label

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
WORLDS_DIR = os.path.join(THIS_DIR, "worlds")
RESULTS_DIR = os.path.join(THIS_DIR, "results")
FIGURES_DIR = os.path.join(THIS_DIR, "figures")
for _d in (WORLDS_DIR, RESULTS_DIR, FIGURES_DIR):
    os.makedirs(_d, exist_ok=True)


def parse_map_yaml(yaml_path: str) -> Dict:
    meta: Dict = {}
    with open(yaml_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or ":" not in line:
                continue
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    orig = [float(x.strip()) for x in meta["origin"].strip("[]").split(",")]
    return {
        "image_rel": meta["image"],
        "image_abs": os.path.join(os.path.dirname(yaml_path), meta["image"]),
        "mode": meta.get("mode", "trinary"),
        "resolution": float(meta["resolution"]),
        "origin": orig,  # [ox, oy, oyaw]
        "negate": int(meta.get("negate", 0)),
        "occupied_thresh": float(meta.get("occupied_thresh", 0.65)),
        "free_thresh": float(meta.get("free_thresh", 0.196)),
    }


def classify_occupancy(arr: np.ndarray, meta: Dict) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Classify pixels following ROS 2 nav2_map_server trinary convention."""
    p = arr.astype(np.float64) / 255.0
    occ_prob = p if meta["negate"] else (1.0 - p)
    occupied = occ_prob > meta["occupied_thresh"]
    free = occ_prob < meta["free_thresh"]
    unknown = (~occupied) & (~free)
    return occupied, free, unknown


def decompose_mask_to_rects(mask: np.ndarray) -> List[Tuple[int, int, int, int]]:
    """Exact lossless decomposition of a binary mask into disjoint axis-aligned
    pixel rectangles (r0, c0, r1, c1) inclusive, using connected-component
    localized greedy maximal-area rectangle extraction."""
    labeled, ncomp = label(mask)
    rects: List[Tuple[int, int, int, int]] = []
    for cid in range(1, ncomp + 1):
        ys, xs = np.where(labeled == cid)
        r0, r1 = int(ys.min()), int(ys.max())
        c0, c1 = int(xs.min()), int(xs.max())
        sub = (labeled[r0:r1 + 1, c0:c1 + 1] == cid).copy()
        sh, sw = sub.shape
        while np.any(sub):
            heights = np.zeros(sw, dtype=np.int32)
            best = (0, 0, 0, 0, 0)  # area, tr, tc, br, bc
            for r in range(sh):
                heights = np.where(sub[r], heights + 1, 0)
                stack: List[Tuple[int, int]] = []
                for c in range(sw + 1):
                    h = int(heights[c]) if c < sw else 0
                    start = c
                    while stack and stack[-1][1] > h:
                        sc, shh = stack.pop()
                        area = shh * (c - sc)
                        if area > best[0]:
                            best = (area, r - shh + 1, sc, r, c - 1)
                        start = sc
                    stack.append((start, h))
            _, tr, tc, br, bc = best
            sub[tr:br + 1, tc:bc + 1] = False
            rects.append((r0 + tr, c0 + tc, r0 + br, c0 + bc))
    return rects


def rects_to_world_boxes(
    rects: List[Tuple[int, int, int, int]],
    img_h: int,
    res: float,
    ox: float,
    oy: float,
    height_m: float,
) -> List[Dict]:
    """Convert pixel rectangles (r0, c0, r1, c1 inclusive) to ROS map world boxes.
    Exact map_server flip: map_y = (img_h - 1 - row).
    Cell (map_x, map_y) covers [ox + map_x*res, ox + (map_x+1)*res] x [oy + map_y*res, oy + (map_y+1)*res].
    """
    boxes = []
    zc = height_m / 2.0
    for r0, c0, r1, c1 in rects:
        w_cells = c1 - c0 + 1
        h_cells = r1 - r0 + 1
        sx = w_cells * res
        sy = h_cells * res
        # map_y spans from (img_h - 1 - r1) to (img_h - 1 - r0)
        map_y_min = img_h - 1 - r1
        xc = ox + (c0 + 0.5 * w_cells) * res
        yc = oy + (map_y_min + 0.5 * h_cells) * res
        boxes.append({
            "cx": round(xc, 5),
            "cy": round(yc, 5),
            "cz": round(zc, 5),
            "sx": round(sx, 5),
            "sy": round(sy, 5),
            "sz": round(height_m, 5),
            "r0": r0, "c0": c0, "r1": r1, "c1": c1,
        })
    return boxes


def verify_roundtrip(rects: List[Tuple[int, int, int, int]], target_mask: np.ndarray, free_mask: np.ndarray) -> Dict:
    recon = np.zeros_like(target_mask, dtype=bool)
    overlap_pixels = 0
    for r0, c0, r1, c1 in rects:
        overlap_pixels += int(np.sum(recon[r0:r1 + 1, c0:c1 + 1]))
        recon[r0:r1 + 1, c0:c1 + 1] = True
    missed = int(np.sum(target_mask & (~recon)))
    extra = int(np.sum((~target_mask) & recon))
    free_encroach = int(np.sum(free_mask & recon))
    return {
        "target_pixels": int(target_mask.sum()),
        "reconstructed_pixels": int(recon.sum()),
        "missed_pixels": missed,
        "extra_pixels": extra,
        "overlap_pixels": overlap_pixels,
        "free_space_encroached_pixels": free_encroach,
        "exact_match": (missed == 0 and extra == 0 and free_encroach == 0),
    }


def write_boxes_to_binary_stl(stl_path: str, boxes: List[Dict]):
    """Export exact axis-aligned boxes as a binary STL triangle mesh (12 triangles/box)
    for fast BVH acceleration in Gazebo Harmonic physics & LiDAR raycasting."""
    os.makedirs(os.path.dirname(stl_path), exist_ok=True)
    n_tris = len(boxes) * 12
    header = b"22_10_c7 exact lossless occupancy mesh".ljust(80, b"\x00")
    with open(stl_path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", n_tris))
        for b in boxes:
            x0, x1 = b["cx"] - 0.5 * b["sx"], b["cx"] + 0.5 * b["sx"]
            y0, y1 = b["cy"] - 0.5 * b["sy"], b["cy"] + 0.5 * b["sy"]
            z0, z1 = b["cz"] - 0.5 * b["sz"], b["cz"] + 0.5 * b["sz"]
            # 6 faces, 2 CCW triangles each (outward normals)
            tris = [
                # +Z top
                ((0, 0, 1), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1)),
                ((0, 0, 1), (x0, y0, z1), (x1, y1, z1), (x0, y1, z1)),
                # -Z bottom
                ((0, 0, -1), (x0, y0, z0), (x1, y1, z0), (x1, y0, z0)),
                ((0, 0, -1), (x0, y0, z0), (x0, y1, z0), (x1, y1, z0)),
                # -Y front
                ((0, -1, 0), (x0, y0, z0), (x1, y0, z0), (x1, y0, z1)),
                ((0, -1, 0), (x0, y0, z0), (x1, y0, z1), (x0, y0, z1)),
                # +Y back
                ((0, 1, 0), (x0, y1, z0), (x1, y1, z1), (x1, y1, z0)),
                ((0, 1, 0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)),
                # -X left
                ((-1, 0, 0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)),
                ((-1, 0, 0), (x0, y0, z0), (x0, y1, z1), (x0, y1, z0)),
                # +X right
                ((1, 0, 0), (x1, y0, z0), (x1, y1, z1), (x1, y0, z1)),
                ((1, 0, 0), (x1, y0, z0), (x1, y1, z0), (x1, y1, z1)),
            ]
            for n, v0, v1, v2 in tris:
                f.write(struct.pack(
                    "<12fH",
                    n[0], n[1], n[2],
                    v0[0], v0[1], v0[2],
                    v1[0], v1[1], v1[2],
                    v2[0], v2[1], v2[2],
                    0,
                ))


def write_sdf_world(
    sdf_path: str,
    world_name: str,
    extent_x: float,
    extent_y: float,
    ox: float,
    oy: float,
    occ_boxes: List[Dict],
    unk_boxes: List[Dict],
    use_mesh: bool = True,
):
    """Write Gazebo Harmonic SDF 1.8 world.
    When use_mesh=True (default), exports the exact lossless merged boxes as two
    binary STL meshes (occupied walls + unknown curbs) for BVH acceleration in
    Gazebo physics & LiDAR raycasting while maintaining 0-pixel geometric fidelity."""
    cx_g = ox + extent_x / 2.0
    cy_g = oy + extent_y / 2.0
    pad_x = max(extent_x + 20.0, 120.0)
    pad_y = max(extent_y + 20.0, 100.0)

    meshes_dir = os.path.join(os.path.dirname(sdf_path), "meshes")
    occ_stl = os.path.join(meshes_dir, f"{world_name}_occupied_walls.stl")
    unk_stl = os.path.join(meshes_dir, f"{world_name}_unknown_curbs.stl")
    if use_mesh:
        write_boxes_to_binary_stl(occ_stl, occ_boxes)
        write_boxes_to_binary_stl(unk_stl, unk_boxes)

    lines = [
        '<?xml version="1.0" ?>',
        '<!-- Auto-generated from 22_10_c7.yaml / 22_10_c7.pgm by map_to_gazebo_world.py -->',
        '<!-- Coordinate frame matches ROS map_server exactly (origin=[0,0,0], res=0.050m). -->',
        '<!-- Assumed wall height: 2.20m (occupied), 0.14m containment curb (unknown boundary, below 0.275m LiDAR plane). -->',
        '<sdf version="1.8">',
        f'  <world name="{world_name}">',
        '    <gravity>0 0 -9.8</gravity>',
        '    <physics default="0" name="default_physics" type="ode">',
        '      <max_step_size>0.01</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '      <real_time_update_rate>100</real_time_update_rate>',
        '    </physics>',
        '',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '',
        '    <light name="sun" type="directional">',
        '      <cast_shadows>false</cast_shadows>',
        f'      <pose>{cx_g:.2f} {cy_g:.2f} 25 0 0 0</pose>',
        '      <diffuse>0.85 0.85 0.85 1</diffuse>',
        '      <specular>0.15 0.15 0.15 1</specular>',
        '      <direction>-0.35 0.15 -0.92</direction>',
        '    </light>',
        '',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        f'      <pose>{cx_g:.3f} {cy_g:.3f} 0 0 0 0</pose>',
        '      <link name="link">',
        '        <collision name="collision">',
        f'          <geometry><plane><normal>0 0 1</normal><size>{pad_x:.1f} {pad_y:.1f}</size></plane></geometry>',
        '        </collision>',
        '        <visual name="visual">',
        f'          <geometry><plane><normal>0 0 1</normal><size>{pad_x:.1f} {pad_y:.1f}</size></plane></geometry>',
        '          <material><ambient>0.90 0.90 0.88 1</ambient><diffuse>0.90 0.90 0.88 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
        '    <!-- Full-height occupied walls (2.20 m assumed height, detected by LiDAR at z=0.275 m) -->',
        '    <model name="map_22_10_c7_occupied_walls">',
        '      <static>true</static>',
        '      <link name="walls_link">',
    ]

    if use_mesh:
        occ_uri = os.path.relpath(occ_stl, os.path.dirname(sdf_path)).replace(os.sep, "/")
        lines.extend([
            f'        <collision name="occ_mesh_col"><geometry><mesh><uri>{occ_uri}</uri></mesh></geometry></collision>',
            f'        <visual name="occ_mesh_vis"><geometry><mesh><uri>{occ_uri}</uri></mesh></geometry>'
            '<material><ambient>0.48 0.54 0.62 1</ambient><diffuse>0.48 0.54 0.62 1</diffuse></material></visual>',
        ])
    else:
        for idx, b in enumerate(occ_boxes):
            pose_s = f"{b['cx']:.5f} {b['cy']:.5f} {b['cz']:.5f} 0 0 0"
            size_s = f"{b['sx']:.5f} {b['sy']:.5f} {b['sz']:.5f}"
            lines.append(f'        <collision name="occ_c_{idx}"><pose>{pose_s}</pose><geometry><box><size>{size_s}</size></box></geometry></collision>')
            lines.append(
                f'        <visual name="occ_v_{idx}"><pose>{pose_s}</pose><geometry><box><size>{size_s}</size></box></geometry>'
                '<material><ambient>0.48 0.54 0.62 1</ambient><diffuse>0.48 0.54 0.62 1</diffuse></material></visual>'
            )
    lines.extend([
        '      </link>',
        '    </model>',
        '',
        '    <!-- Unknown-space containment curbs (0.14 m tall: blocks chassis/wheels, below 0.275 m LiDAR plane) -->',
        '    <model name="map_22_10_c7_unknown_boundary">',
        '      <static>true</static>',
        '      <link name="curbs_link">',
    ])
    if use_mesh:
        unk_uri = os.path.relpath(unk_stl, os.path.dirname(sdf_path)).replace(os.sep, "/")
        lines.extend([
            f'        <collision name="unk_mesh_col"><geometry><mesh><uri>{unk_uri}</uri></mesh></geometry></collision>',
            f'        <visual name="unk_mesh_vis"><geometry><mesh><uri>{unk_uri}</uri></mesh></geometry>'
            '<material><ambient>0.78 0.68 0.45 1</ambient><diffuse>0.78 0.68 0.45 1</diffuse></material></visual>',
        ])
    else:
        for idx, b in enumerate(unk_boxes):
            pose_s = f"{b['cx']:.5f} {b['cy']:.5f} {b['cz']:.5f} 0 0 0"
            size_s = f"{b['sx']:.5f} {b['sy']:.5f} {b['sz']:.5f}"
            lines.append(f'        <collision name="unk_c_{idx}"><pose>{pose_s}</pose><geometry><box><size>{size_s}</size></box></geometry></collision>')
            lines.append(
                f'        <visual name="unk_v_{idx}"><pose>{pose_s}</pose><geometry><box><size>{size_s}</size></box></geometry>'
                '<material><ambient>0.78 0.68 0.45 1</ambient><diffuse>0.78 0.68 0.45 1</diffuse></material></visual>'
            )
    lines.extend([
        '      </link>',
        '    </model>',
        '  </world>',
        '</sdf>',
        '',
    ])

    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def plot_world_verification(
    arr: np.ndarray,
    meta: Dict,
    occ_boxes: List[Dict],
    unk_boxes: List[Dict],
    places: Dict,
):
    H, W = arr.shape
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    extent = [ox, ox + W * res, oy, oy + H * res]

    # --- Figure 1: Full-map occupancy grid vs Gazebo SDF top-down & zoomed overlay ---
    fig, axes = plt.subplots(2, 1, figsize=(13.5, 9.2), gridspec_kw={"height_ratios": [1.0, 1.05]})

    # Panel A: Full original occupancy grid (entire 97.90m x 74.75m extent)
    ax0 = axes[0]
    ax0.imshow(arr, cmap="gray", origin="upper", extent=extent, interpolation="nearest")
    for pid, p in places.items():
        ax0.scatter([p["x"]], [p["y"]], s=48, c="#d62728", edgecolors="white", lw=0.8, zorder=5)
        dy_txt = 2.4 if pid not in ("info_desk", "baggage", "checkin") else -3.6
        ax0.annotate(pid, (p["x"], p["y"]), xytext=(0, dy_txt * 3.0), textcoords="offset points",
                     ha="center", fontsize=7.6, fontweight="bold", color="#990000",
                     bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="#d62728", alpha=0.88, lw=0.6))
    ax0.set_xlim(extent[0], extent[1])
    ax0.set_ylim(extent[2], extent[3])
    ax0.set_aspect("equal")
    ax0.set_xlabel("X trong hệ map (m)")
    ax0.set_ylabel("Y trong hệ map (m)")
    ax0.set_title("(a) Bản đồ Occupancy Grid gốc 22_10_c7 đầy đủ (97.90 m × 74.75 m, res = 0.05 m) và 10 địa điểm")

    # Panel B: Gazebo World SDF geometry top-down overlay on the active corridor band (full X=[0,97.9], Y=[20,60])
    ax1 = axes[1]
    ax1.set_facecolor("#ecece8")
    ax1.imshow(arr, cmap="gray", origin="upper", extent=extent, alpha=0.35, interpolation="nearest")
    for b in unk_boxes:
        ax1.add_patch(Rectangle((b["cx"] - b["sx"] / 2, b["cy"] - b["sy"] / 2), b["sx"], b["sy"],
                                facecolor="#d9a84e", edgecolor="none", alpha=0.80, zorder=2))
    for b in occ_boxes:
        ax1.add_patch(Rectangle((b["cx"] - b["sx"] / 2, b["cy"] - b["sy"] / 2), b["sx"], b["sy"],
                                facecolor="#1f4e79", edgecolor="none", alpha=0.95, zorder=3))
    # Dummy handles for legend
    ax1.add_patch(Rectangle((-10, -10), 0.1, 0.1, facecolor="#1f4e79", label=f"Tường occupied SDF (cao 2.20 m, {len(occ_boxes):,} khối)"))
    ax1.add_patch(Rectangle((-10, -10), 0.1, 0.1, facecolor="#d9a84e", label=f"Gờ chặn biên unknown (cao 0.14 m, {len(unk_boxes):,} khối)"))
    for pid, p in places.items():
        ax1.scatter([p["x"]], [p["y"]], s=52, c="#d62728", edgecolors="white", lw=0.8, zorder=6)
        # heading arrow
        ax1.arrow(p["x"], p["y"], 1.4 * math.cos(p["yaw"]), 1.4 * math.sin(p["yaw"]),
                  head_width=0.45, head_length=0.5, fc="#d62728", ec="#d62728", zorder=5)
        dy_txt = 11 if pid not in ("info_desk", "baggage", "checkin") else -14
        ax1.annotate(pid, (p["x"], p["y"]), xytext=(0, dy_txt), textcoords="offset points",
                     ha="center", fontsize=7.8, fontweight="bold", color="#7f0000",
                     bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="#d62728", alpha=0.9, lw=0.6))
    ax1.set_xlim(0.0, extent[1])
    ax1.set_ylim(21.0, 58.5)
    ax1.set_aspect("equal")
    ax1.set_xlabel("X trong hệ map / Gazebo World (m)")
    ax1.set_ylabel("Y trong hệ map / Gazebo World (m)")
    ax1.set_title("(b) Đối chiếu hình học Gazebo World SDF (nhìn từ trên xuống) chồng khớp 100% lên bản đồ gốc (0 pixel sai lệch)")
    ax1.legend(loc="lower left", fontsize=8.5, framealpha=0.95)

    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig01_map_vs_gazebo_world.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIGURES_DIR, "fig01_map_vs_gazebo_world.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)

    # --- Figure 2: 3D Perspective Render of the entire Gazebo World 22_10_c7 ---
    fig = plt.figure(figsize=(13.5, 6.2))
    ax3d = fig.add_subplot(111, projection="3d")

    def _box_faces(b):
        x0, x1 = b["cx"] - b["sx"] / 2, b["cx"] + b["sx"] / 2
        y0, y1 = b["cy"] - b["sy"] / 2, b["cy"] + b["sy"] / 2
        z0, z1 = 0.0, b["sz"]
        return [
            [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],  # top
            [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],  # front
            [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],  # back
            [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],  # left
            [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],  # right
        ]

    # Ground rectangle
    gpoly = Poly3DCollection([[(0, 20, 0), (95, 20, 0), (95, 60, 0), (0, 60, 0)]],
                             facecolors="#f0efe9", edgecolors="#cccccc", linewidths=0.4, alpha=0.8)
    ax3d.add_collection3d(gpoly)

    # Render occupied walls (3D extruded 2.20m) and unknown curbs (0.14m)
    occ_faces = []
    for b in occ_boxes:
        occ_faces.extend(_box_faces(b))
    occ_col = Poly3DCollection(occ_faces, facecolors="#4e79a7", edgecolors="#2b4c6f", linewidths=0.12, alpha=0.92)
    ax3d.add_collection3d(occ_col)

    unk_top_faces = []
    for b in unk_boxes:
        x0, x1 = b["cx"] - b["sx"] / 2, b["cx"] + b["sx"] / 2
        y0, y1 = b["cy"] - b["sy"] / 2, b["cy"] + b["sy"] / 2
        z1 = b["sz"]
        unk_top_faces.append([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])
    unk_col = Poly3DCollection(unk_top_faces, facecolors="#d9a84e", edgecolors="none", alpha=0.75)
    ax3d.add_collection3d(unk_col)

    for pid, p in places.items():
        ax3d.scatter([p["x"]], [p["y"]], [2.8], color="#d62728", s=45, depthshade=False, zorder=10)
        ax3d.plot([p["x"], p["x"]], [p["y"], p["y"]], [0.0, 2.8], color="#d62728", lw=0.9, ls="--")
        ax3d.text(p["x"], p["y"], 3.4, pid, fontsize=7.5, fontweight="bold", color="#8b0000", ha="center")

    ax3d.set_xlim(0, 95)
    ax3d.set_ylim(22, 58)
    ax3d.set_zlim(0, 6.0)
    ax3d.set_box_aspect((95, 36, 9))
    ax3d.view_init(elev=36, azim=-68)
    ax3d.set_xlabel("X (m)")
    ax3d.set_ylabel("Y (m)")
    ax3d.set_zlabel("Z (m, giả định tường 2.2 m)")
    ax3d.set_title("Phối cảnh 3D toàn bộ Gazebo World 22_10_c7 (tường occupied 2.20 m + gờ biên unknown 0.14 m + 10 địa điểm)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig02_gazebo_world_3d_perspective.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIGURES_DIR, "fig02_gazebo_world_3d_perspective.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--map-yaml",
        default=os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml"),
    )
    ap.add_argument(
        "--places-json",
        default=os.path.join(SRC_DIR, "airport_robot_voice", "config", "places.json"),
    )
    ap.add_argument("--wall-height", type=float, default=2.20)
    ap.add_argument("--unknown-curb-height", type=float, default=0.14)
    ap.add_argument("--world-name", default="airport_22_10_c7")
    args = ap.parse_args()

    t0 = time.perf_counter()
    meta = parse_map_yaml(args.map_yaml)
    arr = np.array(Image.open(meta["image_abs"]))
    H, W = arr.shape
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]

    occupied, free, unknown = classify_occupancy(arr, meta)
    # Unknown boundary strictly inside unknown space adjacent (8-connected) to free space
    unk_border = unknown & binary_dilation(free, structure=np.ones((3, 3), dtype=bool))

    occ_rects = decompose_mask_to_rects(occupied)
    unk_rects = decompose_mask_to_rects(unk_border)

    occ_verify = verify_roundtrip(occ_rects, occupied, free)
    unk_verify = verify_roundtrip(unk_rects, unk_border, free)
    assert occ_verify["exact_match"], f"Occupied roundtrip failed: {occ_verify}"
    assert unk_verify["exact_match"], f"Unknown border roundtrip failed: {unk_verify}"

    occ_boxes = rects_to_world_boxes(occ_rects, H, res, ox, oy, args.wall_height)
    unk_boxes = rects_to_world_boxes(unk_rects, H, res, ox, oy, args.unknown_curb_height)

    sdf_path = os.path.join(WORLDS_DIR, f"{args.world_name}.sdf")
    write_sdf_world(sdf_path, args.world_name, W * res, H * res, ox, oy, occ_boxes, unk_boxes)

    with open(args.places_json, "r", encoding="utf-8") as f:
        places = json.load(f)["places"]

    # Check every place is strictly in free space and compute clearance to occupied & unknown
    from scipy.ndimage import distance_transform_edt
    dist_occ_m = distance_transform_edt(~occupied) * res
    dist_free_only_m = distance_transform_edt(free) * res
    place_checks = {}
    for pid, p in places.items():
        col = int(math.floor((p["x"] - ox) / res))
        row = H - 1 - int(math.floor((p["y"] - oy) / res))
        in_b = (0 <= row < H and 0 <= col < W)
        place_checks[pid] = {
            "x": p["x"], "y": p["y"], "yaw": p["yaw"],
            "pixel_row_col": [row, col],
            "is_free": bool(free[row, col]) if in_b else False,
            "clearance_to_occupied_m": round(float(dist_occ_m[row, col]), 3) if in_b else 0.0,
            "clearance_to_nonfree_m": round(float(dist_free_only_m[row, col]), 3) if in_b else 0.0,
        }

    plot_world_verification(arr, meta, occ_boxes, unk_boxes, places)

    summary = {
        "map_yaml": args.map_yaml,
        "map_pgm": meta["image_abs"],
        "sdf_output": sdf_path,
        "world_name": args.world_name,
        "image_shape_hw": [H, W],
        "resolution_m": res,
        "origin": meta["origin"],
        "negate": meta["negate"],
        "occupied_thresh": meta["occupied_thresh"],
        "free_thresh": meta["free_thresh"],
        "world_extent_m": [round(W * res, 3), round(H * res, 3)],
        "assumed_wall_height_m": args.wall_height,
        "unknown_curb_height_m": args.unknown_curb_height,
        "robot_lidar_plane_z_m": 0.275,
        "pixel_counts": {
            "total": int(H * W),
            "occupied": int(occupied.sum()),
            "free": int(free.sum()),
            "unknown": int(unknown.sum()),
            "unknown_adjacent_to_free": int(unk_border.sum()),
        },
        "merged_box_counts": {
            "occupied_wall_boxes": len(occ_boxes),
            "unknown_curb_boxes": len(unk_boxes),
            "total_boxes": len(occ_boxes) + len(unk_boxes),
            "occupied_compression_ratio": round(float(occupied.sum()) / max(1, len(occ_boxes)), 2),
            "unknown_compression_ratio": round(float(unk_border.sum()) / max(1, len(unk_boxes)), 2),
        },
        "roundtrip_verification": {
            "occupied": occ_verify,
            "unknown_border": unk_verify,
        },
        "place_checks": place_checks,
        "sdf_size_bytes": os.path.getsize(sdf_path),
        "elapsed_sec": round(time.perf_counter() - t0, 2),
    }
    with open(os.path.join(RESULTS_DIR, "world_conversion_metadata.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
