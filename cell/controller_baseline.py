"""Pick-and-place controller for the Dobot conveyor cell. THIS is the file to improve.

Contract: run(cell, deadline) is called once per episode. Use ONLY the Cell API (cell/api.py): camera frames,
cup-lip motions, suction, conveyor. Positions are in magician_base_link metres. Parts are 25 mm cubes in four
colours arriving at the upstream end of the belt; each must end up in the tray of its colour. The episode
ends at `deadline` (cell.now() >= deadline) - the evaluator stops you there.

Baseline strategy (simple and slow): stop-and-go. The arm waits out of the camera's view; when a cube reaches
the pick zone, stop the belt, locate it again, pick it, drop it in its tray, restart the belt. It trusts the
nominal camera calibration and does no correction.
"""
from __future__ import annotations

import numpy as np

BELT_SPEED = 0.06            # m/s
PICK_A = -0.10               # pick zone: distance along the belt (travel direction) from the belt middle
PARK = (0.10, -0.20, 0.0)    # waiting pose of the cup, out of the camera's view
HOVER = 0.04                 # m above the cube top for approach / retreat
COLOR_NAMES = ("red", "green", "blue", "yellow")


def detect_cubes(frame, info):
    """Cubes on the belt: pixels that stand above the belt top, grouped, coloured, back-projected.
    Returns [{'color', 'xyz'(base frame, cube TOP centre), 'pixels'}]."""
    depth = frame.depth_mm.astype(np.float32) / 1000.0
    h, w = depth.shape
    K, T = frame.K, frame.T_base_cam
    v, u = np.mgrid[0:h, 0:w]
    z = depth
    pts_cam = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1)
    pts = pts_cam @ T[:3, :3].T + T[:3, 3]
    cx, cy = info.belt_center
    ux, uy = info.belt_axis[0], info.belt_axis[1]
    along = (pts[..., 0] - cx) * ux + (pts[..., 1] - cy) * uy                # along the travel direction
    across = (pts[..., 0] - cx) * uy - (pts[..., 1] - cy) * ux
    on_belt = (np.abs(across) < info.belt_width / 2) & (np.abs(along) < info.belt_length / 2) & (z > 0)
    height = pts[..., 2] - info.belt_top_z
    mask = on_belt & (height > info.part_size * 0.85) & (height < info.part_size * 1.3)   # top faces only
    if mask.sum() < 20:
        return []
    # group by position along the belt (cubes are spaced out)
    al = along[mask]
    order = np.argsort(al)
    al_sorted = al[order]
    splits = np.where(np.diff(al_sorted) > 0.015)[0] + 1
    groups = np.split(order, splits)
    rgb = frame.rgb.astype(np.float32)[mask] / 255.0
    P = pts[mask]
    out = []
    for g in groups:
        if len(g) < 20:
            continue
        c = rgb[g].mean(0)
        r, gg, b = c
        if r > 0.5 and gg > 0.5 and b < 0.35:
            color = "yellow"
        elif r >= gg and r >= b:
            color = "red"
        elif gg >= r and gg >= b:
            color = "green"
        else:
            color = "blue"
        xyz = np.median(P[g], 0)
        out.append({"color": color, "xyz": xyz, "along": float(np.median(al[g])), "pixels": int(len(g))})
    return out


def pick_and_place(cell, cube):
    info = cell.info
    x, y, top = float(cube["xyz"][0]), float(cube["xyz"][1]), info.belt_top_z + info.part_size
    if not cell.move((x, y, top + HOVER)):
        return False
    cell.suction(True)
    cell.move((x, y, top + 0.001), linear=True, speed=0.5)
    cell.sleep(0.2)
    cell.move((x, y, top + HOVER), linear=True)
    bx, by = info.bins[cube["color"]]
    cell.move((bx, by, info.bin_drop_z))
    cell.suction(False)
    cell.sleep(0.3)
    return True


def run(cell, deadline):
    info = cell.info
    cell.move(PARK)
    cell.conveyor(BELT_SPEED)
    while cell.now() < deadline:
        cubes = detect_cubes(cell.frame(), info)
        ready = [c for c in cubes if c["along"] >= PICK_A - 0.005]
        if not ready:
            cell.sleep(0.03)
            continue
        cell.conveyor(0.0)
        cell.sleep(0.4)
        cubes = [c for c in detect_cubes(cell.frame(), info) if abs(c["along"] - PICK_A) < 0.06]
        if cubes:
            cube = min(cubes, key=lambda c: abs(c["along"] - PICK_A))
            pick_and_place(cell, cube)
        cell.move(PARK)
        cell.conveyor(BELT_SPEED)
        cell.sleep(0.5)
