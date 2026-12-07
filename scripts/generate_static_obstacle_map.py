#!/usr/bin/env python3
"""
FILE: scripts/generate_static_obstacle_map.py
PURPOSE:
    Generates the official Sao Paulo Static Obstacle Map (`SaoPaulo_obs_map.png`
    and `SaoPaulo_obs_map.yaml`) containing 5 static obstacle boxes for Challenge 1,
    and computes exact 5.00 m-spaced starting poses for the 4-robot formation
    (Ego [Main Vehicle] at rear + Opp1/Opp2/Opp3 [Opponents 1/2/3]) in Challenge 2.

OUTPUTS CREATED:
    - maps/SaoPaulo_obs_map.png & .yaml    : Occupancy grid map with 5 black obstacle boxes
    - data/static_obstacles.json           : JSON (JavaScript Object Notation) obstacle coordinates
    - data/formation_4cars.json            : JSON exact 5.00 m starting poses for 4 robots
    - media/saopaulo_track_setup_overview.png : Visual diagram showing both challenge setups

Author: Prantor Imtiar Rashid (Group 5 - Sao Paulo)
"""

import os
import json
import shutil
import cv2          # cv2 (OpenCV - Open Source Computer Vision Library)
import yaml         # yaml (YAML Ain't Markup Language parser)
import numpy as np  # np (NumPy - Numerical Python array library)

SRC_MAPS_DIR = "/home/user/F1Tenth-Repository/src/f1tenth_gym_ros/maps"
SRC_MAP_PNG = os.path.join(SRC_MAPS_DIR, "SaoPaulo_map.png")
SRC_MAP_YAML = os.path.join(SRC_MAPS_DIR, "SaoPaulo_map.yaml")
SRC_CENTERLINE = "/home/user/F1Tenth-Repository/Waypoints/SaoPaulo_centerline.csv"

PROJECT_DIR = "/home/user/.gemini/antigravity/scratch/f1tenth_final_project_saopaulo"
MAPS_DIR = os.path.join(PROJECT_DIR, "maps")
DATA_DIR = os.path.join(PROJECT_DIR, "data")
MEDIA_DIR = os.path.join(PROJECT_DIR, "media")


def world_to_pixel(x, y, ox, oy, res, height):
    """
    Convert metric world coordinates (x, y in meters) into occupancy-grid PNG pixel indices (col, row).

    Args:
        x, y: World coordinates in m (meters).
        ox, oy: Map origin (bottom-left corner) in m (meters) from SaoPaulo_map.yaml.
        res: Map resolution in m/px (meters per pixel).
        height: Image height in px (pixels) — needed because image Y points downward while world Y points upward.
    """
    c = int(round((x - ox) / res))
    r = int(round(height - 1 - (y - oy) / res))
    return c, r


def compute_centerline_geometry(pts):
    """
    Compute cumulative arc-length `s`, unit tangent vectors, left-normal vectors,
    and local track curvature along the Sao Paulo centerline waypoints.

    Args:
        pts: 2D array loaded from SaoPaulo_centerline.csv.

    Returns:
        s (1D array): Cumulative distance along track in m (meters).
        tangents (Nx2 array): Unit forward-direction vectors along the track.
        normals (Nx2 array): Unit left-pointing vectors perpendicular to the track.
        curvatures (1D array): Local bending curvature in 1/m (inverse meters).
    """
    n = len(pts)
    xy = pts[:, :2]
    diffs = np.diff(xy, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg_lens)])

    tangents = np.zeros((n, 2))
    curvatures = np.zeros(n)
    for i in range(n):
        prev_i = (i - 2) % n
        next_i = (i + 2) % n
        v = xy[next_i] - xy[prev_i]
        norm = np.linalg.norm(v)
        tangents[i] = v / max(norm, 1e-9)

        # Estimate curvature from heading change over a small arc window
        v1 = xy[i] - xy[(i - 4) % n]
        v2 = xy[(i + 4) % n] - xy[i]
        h1 = np.arctan2(v1[1], v1[0])
        h2 = np.arctan2(v2[1], v2[0])
        dh = np.arctan2(np.sin(h2 - h1), np.cos(h2 - h1))
        ds = np.linalg.norm(v1) + np.linalg.norm(v2)
        curvatures[i] = abs(dh) / max(ds, 1e-6)

    # Rotate tangent 90 deg counter-clockwise to get unit left normal (-ty, tx)
    normals = np.stack([-tangents[:, 1], tangents[:, 0]], axis=1)
    return s, tangents, normals, curvatures


def main():
    """Generate the 5-obstacle map, compute the 4-robot 5.0 m grid, and save overview diagram."""
    os.makedirs(MAPS_DIR, exist_ok=True)
    os.makedirs(DATA_DIR, exist_ok=True)
    os.makedirs(MEDIA_DIR, exist_ok=True)

    with open(SRC_MAP_YAML, "r") as f:
        map_conf = yaml.safe_load(f)

    res = float(map_conf["resolution"])
    ox, oy = float(map_conf["origin"][0]), float(map_conf["origin"][1])
    img = cv2.imread(SRC_MAP_PNG, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Could not read {SRC_MAP_PNG}")
    H, W = img.shape

    pts = np.loadtxt(SRC_CENTERLINE, delimiter=",", comments="#")
    s, tangents, normals, curvatures = compute_centerline_geometry(pts)
    total_len = float(s[-1])

    # Keep local copies of the base map and centerline inside our project maps/ directory
    shutil.copy2(SRC_MAP_PNG, os.path.join(MAPS_DIR, "SaoPaulo_map.png"))
    shutil.copy2(SRC_MAP_YAML, os.path.join(MAPS_DIR, "SaoPaulo_map.yaml"))
    shutil.copy2(SRC_CENTERLINE, os.path.join(MAPS_DIR, "SaoPaulo_centerline.csv"))

    # Place 5 obstacles evenly around the 344.27 m track, alternating Left (+1) and Right (-1)
    target_fracs = [0.09, 0.27, 0.46, 0.74, 0.89]
    sides = [1.0, -1.0, 1.0, -1.0, 1.0]
    lateral_offset_m = 0.40  # Offset from track centerline in m (meters)
    obs_size_m = 0.42        # Physical obstacle footprint: 0.42 m x 0.42 m square box

    obs_img = img.copy()
    obstacles = []

    for idx_o, (frac, side) in enumerate(zip(target_fracs, sides), start=1):
        target_s = frac * total_len
        # Snap to the straightest (lowest curvature) point within +/- 12 m of target_s
        window = np.where(np.abs(s - target_s) <= 12.0)[0]
        best_i = int(window[np.argmin(curvatures[window])])

        cx, cy = pts[best_i, 0], pts[best_i, 1]
        tx, ty = tangents[best_i]
        nx, ny = normals[best_i]
        theta = float(np.arctan2(ty, tx))

        ox_w = float(cx + side * lateral_offset_m * nx)
        oy_w = float(cy + side * lateral_offset_m * ny)

        # Draw oriented black (occupied = 0) square obstacle into the occupancy grid PNG
        half = obs_size_m / 2.0
        local_corners = np.array([[-half, -half], [half, -half], [half, half], [-half, half]])
        rot = np.array([[tx, -ty], [ty, tx]])
        world_corners = (local_corners @ rot.T) + np.array([ox_w, oy_w])
        px_corners = np.array([world_to_pixel(wx, wy, ox, oy, res, H) for wx, wy in world_corners], dtype=np.int32)
        cv2.fillPoly(obs_img, [px_corners], color=0)

        obstacles.append({
            "id": idx_o,
            "name": f"Obstacle_{idx_o}",
            "s_m": round(float(s[best_i]), 2),
            "side": "left" if side > 0 else "right",
            "lateral_offset_m": round(float(side * lateral_offset_m), 3),
            "size_m": obs_size_m,
            "x": round(ox_w, 4),
            "y": round(oy_w, 4),
            "theta": round(theta, 4),
            "centerline_x": round(float(cx), 4),
            "centerline_y": round(float(cy), 4),
            "curvature": round(float(curvatures[best_i]), 5),
        })

    # Save SaoPaulo_obs_map.png & .yaml in project maps/ AND official F1Tenth-Repository maps/
    obs_png_proj = os.path.join(MAPS_DIR, "SaoPaulo_obs_map.png")
    obs_yaml_proj = os.path.join(MAPS_DIR, "SaoPaulo_obs_map.yaml")
    cv2.imwrite(obs_png_proj, obs_img)

    obs_conf = dict(map_conf)
    obs_conf["image"] = "SaoPaulo_obs_map.png"
    with open(obs_yaml_proj, "w") as f:
        yaml.safe_dump(obs_conf, f, sort_keys=False)

    shutil.copy2(obs_png_proj, os.path.join(SRC_MAPS_DIR, "SaoPaulo_obs_map.png"))
    shutil.copy2(obs_yaml_proj, os.path.join(SRC_MAPS_DIR, "SaoPaulo_obs_map.yaml"))

    with open(os.path.join(DATA_DIR, "static_obstacles.json"), "w") as f:
        json.dump({
            "track": "SaoPaulo",
            "total_length_m": round(total_len, 2),
            "num_obstacles": len(obstacles),
            "obstacles": obstacles,
        }, f, indent=2)

    # Interpolate exact 5.00 m spaced poses along centerline for Challenge 2 (Ego starts at REAR)
    formation_targets = [
        ("ego_racecar", "Ego (Rear)", 0.0),
        ("opp1_racecar", "Opp 1 (+5m)", 5.0),
        ("opp2_racecar", "Opp 2 (+10m)", 10.0),
        ("opp3_racecar", "Opp 3 (+15m)", 15.0),
    ]
    formation = []
    for ns, label, target_s in formation_targets:
        x_interp = float(np.interp(target_s, s, pts[:, 0]))
        y_interp = float(np.interp(target_s, s, pts[:, 1]))
        x_ahead = float(np.interp(target_s + 0.5, s, pts[:, 0]))
        y_ahead = float(np.interp(target_s + 0.5, s, pts[:, 1]))
        theta = float(np.arctan2(y_ahead - y_interp, x_ahead - x_interp))
        formation.append({
            "namespace": ns,
            "label": label,
            "s_m": target_s,
            "x": round(x_interp, 4),
            "y": round(y_interp, 4),
            "theta": round(theta, 4),
        })

    for k in range(len(formation) - 1):
        d = np.hypot(formation[k+1]["x"] - formation[k]["x"], formation[k+1]["y"] - formation[k]["y"])
        formation[k+1]["dist_from_prev_m"] = round(float(d), 4)

    with open(os.path.join(DATA_DIR, "formation_4cars.json"), "w") as f:
        json.dump({"track": "SaoPaulo", "spacing_m": 5.0, "robots": formation}, f, indent=2)

    # Render annotated overview diagram combining both challenge setups
    free_mask = (img > 200)
    ys, xs = np.where(free_mask)
    pad = 40
    x0, x1 = max(0, xs.min() - pad), min(W, xs.max() + pad)
    y0, y1 = max(0, ys.min() - pad), min(H, ys.max() + pad)

    crop_obs = obs_img[y0:y1, x0:x1]
    vis = np.zeros((crop_obs.shape[0], crop_obs.shape[1], 3), dtype=np.uint8)
    vis[:] = (22, 24, 30)
    vis[crop_obs > 200] = (55, 60, 72)
    edges = cv2.Canny((img[y0:y1, x0:x1] > 200).astype(np.uint8) * 255, 50, 150)
    vis[edges > 0] = (200, 205, 220)

    cl_px = np.array([
        (world_to_pixel(px, py, ox, oy, res, H)[0] - x0,
         world_to_pixel(px, py, ox, oy, res, H)[1] - y0)
        for px, py in pts[:, :2]
    ], dtype=np.int32)
    cv2.polylines(vis, [cl_px], isClosed=True, color=(95, 110, 130), thickness=1)

    for ob in obstacles:
        pc, pr = world_to_pixel(ob["x"], ob["y"], ox, oy, res, H)
        pc -= x0
        pr -= y0
        cv2.circle(vis, (pc, pr), 14, (50, 50, 255), 2)
        cv2.circle(vis, (pc, pr), 6, (0, 60, 255), -1)
        cv2.putText(vis, f"OBS {ob['id']} ({ob['side'][0].upper()})",
                    (pc + 16, pr + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (100, 140, 255), 2)

    colors = [(255, 210, 0), (0, 165, 255), (0, 255, 255), (255, 80, 255)]
    for rob, col in zip(formation, colors):
        pc, pr = world_to_pixel(rob["x"], rob["y"], ox, oy, res, H)
        pc -= x0
        pr -= y0
        cv2.circle(vis, (pc, pr), 9, col, -1)
        cv2.circle(vis, (pc, pr), 11, (255, 255, 255), 2)
        cv2.putText(vis, rob["label"], (pc + 15, pr + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.50, col, 2)

    vis_out = cv2.resize(vis, (1280, int(1280 * vis.shape[0] / vis.shape[1])), interpolation=cv2.INTER_AREA)
    cv2.rectangle(vis_out, (15, 15), (610, 105), (15, 18, 25), -1)
    cv2.rectangle(vis_out, (15, 15), (610, 105), (80, 160, 255), 2)
    cv2.putText(vis_out, "SAO PAULO CIRCUIT (GROUP 5) - FINAL PROJECT SETUP",
                (28, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2)
    cv2.putText(vis_out, "Challenge 1: 5 Static Obstacles (Red) | Length: 344.3m",
                (28, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (120, 160, 255), 1)
    cv2.putText(vis_out, "Challenge 2: 4-Robot Grid (5.0m spacing, Ego at Rear)",
                (28, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 230, 255), 1)

    cv2.imwrite(os.path.join(MEDIA_DIR, "saopaulo_track_setup_overview.png"), vis_out)
    print("Generated SaoPaulo_obs_map.png & .yaml and formation_4cars.json successfully!")


if __name__ == "__main__":
    main()
