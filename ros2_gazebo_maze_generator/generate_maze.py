#!/usr/bin/env python3
"""
Maze generator for ROS 2 / Gazebo Harmonic.

Generates a random maze using the Recursive Backtracker (DFS) algorithm and exports:
  - PNG image  : top-down view (white = passage, black = wall)
  - .world file: Gazebo Harmonic SDF with grouped wall box models
"""

import argparse
import os
import random

import numpy as np
from PIL import Image, ImageDraw

_PX_PER_CELL = 16  # PNG pixels per maze cell


# ---------------------------------------------------------------------------
# Maze generation
# ---------------------------------------------------------------------------

def generate_maze(cells_x: int, cells_y: int, seed=None):
    """Generate a perfect maze with Recursive Backtracker (DFS).

    Wall arrays (True = wall present):
      h_walls[wy, cx]  horizontal wall above row wy at column cx
                        wy=0 → top boundary, wy=cells_y → bottom boundary
      v_walls[cy, vx]  vertical wall left of column vx at row cy
                        vx=0 → left boundary, vx=cells_x → right boundary
    """
    rng = random.Random(seed)

    h_walls = np.ones((cells_y + 1, cells_x), dtype=bool)
    v_walls = np.ones((cells_y, cells_x + 1), dtype=bool)
    visited = np.zeros((cells_y, cells_x), dtype=bool)

    stack = [(0, 0)]
    visited[0, 0] = True

    while stack:
        cx, cy = stack[-1]

        neighbors = []
        if cy > 0 and not visited[cy - 1, cx]:
            neighbors.append((cx, cy - 1, 'N'))
        if cy < cells_y - 1 and not visited[cy + 1, cx]:
            neighbors.append((cx, cy + 1, 'S'))
        if cx > 0 and not visited[cy, cx - 1]:
            neighbors.append((cx - 1, cy, 'W'))
        if cx < cells_x - 1 and not visited[cy, cx + 1]:
            neighbors.append((cx + 1, cy, 'E'))

        if neighbors:
            ncx, ncy, direction = rng.choice(neighbors)
            if direction == 'N':
                h_walls[cy, cx] = False       # top wall of (cx,cy)
            elif direction == 'S':
                h_walls[cy + 1, cx] = False   # bottom wall of (cx,cy)
            elif direction == 'W':
                v_walls[cy, cx] = False        # left wall of (cx,cy)
            elif direction == 'E':
                v_walls[cy, cx + 1] = False    # right wall of (cx,cy)
            visited[ncy, ncx] = True
            stack.append((ncx, ncy))
        else:
            stack.pop()

    return h_walls, v_walls


# ---------------------------------------------------------------------------
# PNG export
# ---------------------------------------------------------------------------

def export_png(h_walls, v_walls, cells_x: int, cells_y: int, output_path: str) -> None:
    """Export maze as a PNG image (white = passage, black = wall)."""
    N = _PX_PER_CELL
    B = N  # 1-cell border in pixels

    img_w = cells_x * N + 1 + 2 * B
    img_h = cells_y * N + 1 + 2 * B

    img = Image.new('RGB', (img_w, img_h), color=(255, 255, 255))
    draw = ImageDraw.Draw(img)

    # Outer black border (1 cell thick on each side)
    draw.rectangle([0, 0, img_w - 1, B - 1], fill=(0, 0, 0))
    draw.rectangle([0, img_h - B, img_w - 1, img_h - 1], fill=(0, 0, 0))
    draw.rectangle([0, 0, B - 1, img_h - 1], fill=(0, 0, 0))
    draw.rectangle([img_w - B, 0, img_w - 1, img_h - 1], fill=(0, 0, 0))

    # Horizontal walls (lines parallel to X axis)
    for wy in range(cells_y + 1):
        y = B + wy * N
        for cx in range(cells_x):
            if h_walls[wy, cx]:
                draw.line([(B + cx * N, y), (B + (cx + 1) * N, y)], fill=(0, 0, 0))

    # Vertical walls (lines parallel to Y axis)
    for vx in range(cells_x + 1):
        x = B + vx * N
        for cy in range(cells_y):
            if v_walls[cy, vx]:
                draw.line([(x, B + cy * N), (x, B + (cy + 1) * N)], fill=(0, 0, 0))

    img.save(output_path)
    print(f'PNG saved : {output_path}')


# ---------------------------------------------------------------------------
# Centre clearing
# ---------------------------------------------------------------------------

def clear_center(h_walls, v_walls, cells_x: int, cells_y: int) -> None:
    """Remove the 4 internal walls of the 2×2 cell block closest to the maze centre.

    The top-left corner of the block is placed at:
      cx = (cells_x - 2) // 2,  cy = (cells_y - 2) // 2
    which centres the open area for both even and odd grid sizes.
    """
    cx = (cells_x - 2) // 2
    cy = (cells_y - 2) // 2
    # Horizontal wall between the two rows of the block
    h_walls[cy + 1, cx] = False
    h_walls[cy + 1, cx + 1] = False
    # Vertical wall between the two columns of the block
    v_walls[cy, cx + 1] = False
    v_walls[cy + 1, cx + 1] = False


# ---------------------------------------------------------------------------
# SDF world export
# ---------------------------------------------------------------------------

def _wall_runs(wall_1d):
    """Return (start, end) index pairs for consecutive True values in wall_1d."""
    runs = []
    in_run = False
    start = 0
    for i, val in enumerate(wall_1d):
        if val and not in_run:
            start = i
            in_run = True
        elif not val and in_run:
            runs.append((start, i - 1))
            in_run = False
    if in_run:
        runs.append((start, len(wall_1d) - 1))
    return runs


def _model_xml(wall_id: int, x: float, y: float, z: float,
               sx: float, sy: float, sz: float) -> list:
    return [
        f'    <model name="wall_{wall_id}">',
        '      <static>true</static>',
        f'      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>',
        '      <link name="link">',
        '        <collision name="collision">',
        '          <geometry>',
        '            <box>',
        f'              <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>',
        '            </box>',
        '          </geometry>',
        '        </collision>',
        '        <visual name="visual">',
        '          <geometry>',
        '            <box>',
        f'              <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>',
        '            </box>',
        '          </geometry>',
        '          <material>',
        '            <ambient>0.7 0.7 0.7 1</ambient>',
        '            <diffuse>0.7 0.7 0.7 1</diffuse>',
        '            <specular>0.01 0.01 0.01 1</specular>',
        '          </material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
    ]


def export_world(h_walls, v_walls, cells_x: int, cells_y: int, output_path: str,
                 cell_width: float, cell_height: float,
                 wall_thickness: float, wall_height: float) -> None:
    """Export maze as a Gazebo Harmonic SDF world file.

    Consecutive wall segments on the same row or column are merged into a single
    box model to minimise the total number of models in the scene.
    """
    half_w = cells_x * cell_width / 2.0
    half_h = cells_y * cell_height / 2.0
    z_mid = wall_height / 2.0

    model_lines = []
    wall_id = 0

    # Horizontal wall segments (box axis aligned with X)
    for wy in range(cells_y + 1):
        world_y = -half_h + wy * cell_height
        for cx_s, cx_e in _wall_runs(h_walls[wy]):
            length = (cx_e - cx_s + 1) * cell_width
            world_x = -half_w + cx_s * cell_width + length / 2.0
            model_lines += _model_xml(wall_id, world_x, world_y, z_mid,
                                      length, wall_thickness, wall_height)
            wall_id += 1

    # Vertical wall segments (box axis aligned with Y)
    for vx in range(cells_x + 1):
        world_x = -half_w + vx * cell_width
        for cy_s, cy_e in _wall_runs(v_walls[:, vx]):
            length = (cy_e - cy_s + 1) * cell_height
            world_y = -half_h + cy_s * cell_height + length / 2.0
            model_lines += _model_xml(wall_id, world_x, world_y, z_mid,
                                      wall_thickness, length, wall_height)
            wall_id += 1

    header = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.9">',
        '  <world name="maze">',
        '',
        '    <physics name="default_physics" default="true" type="ode">',
        '      <max_step_size>0.001</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '      <real_time_update_rate>1000</real_time_update_rate>',
        '    </physics>',
        '',
        '    <gravity>0 0 -9.8</gravity>',
        '',
        '    <scene>',
        '      <ambient>0.4 0.4 0.4 1</ambient>',
        '      <background>0.7 0.7 0.7 1</background>',
        '      <sky/>',
        '    </scene>',
        '',
        '    <light name="sun" type="directional">',
        '      <cast_shadows>true</cast_shadows>',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>0.8 0.8 0.8 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <attenuation>',
        '        <range>1000</range>',
        '        <constant>0.9</constant>',
        '        <linear>0.01</linear>',
        '        <quadratic>0.001</quadratic>',
        '      </attenuation>',
        '      <direction>-0.5 0.1 -0.9</direction>',
        '    </light>',
        '',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="link">',
        '        <collision name="collision">',
        '          <geometry>',
        '            <plane>',
        '              <normal>0 0 1</normal>',
        '              <size>1000 1000</size>',
        '            </plane>',
        '          </geometry>',
        '        </collision>',
        '        <visual name="visual">',
        '          <geometry>',
        '            <plane>',
        '              <normal>0 0 1</normal>',
        '              <size>1000 1000</size>',
        '            </plane>',
        '          </geometry>',
        '          <material>',
        '            <ambient>0.8 0.8 0.8 1</ambient>',
        '            <diffuse>0.8 0.8 0.8 1</diffuse>',
        '            <specular>0.01 0.01 0.01 1</specular>',
        '          </material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
    ]

    footer = [
        '  </world>',
        '</sdf>',
        '',
    ]

    with open(output_path, 'w') as f:
        f.write('\n'.join(header + model_lines + footer))

    print(f'World saved: {output_path}  ({wall_id} wall segments)')


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description='Generate a random maze and export as PNG and Gazebo .world file.'
    )
    parser.add_argument('--cell_width', type=float, default=6.0,
                        help='Width of each cell in metres (default: 6.0)')
    parser.add_argument('--cell_height', type=float, default=6.0,
                        help='Height of each cell in metres (default: 6.0)')
    parser.add_argument('--cells_x', type=int, default=50,
                        help='Number of cells along X (default: 50)')
    parser.add_argument('--cells_y', type=int, default=50,
                        help='Number of cells along Y (default: 50)')
    parser.add_argument('--wall_thickness', type=float, default=0.2,
                        help='Wall thickness in metres (default: 0.2)')
    parser.add_argument('--wall_height', type=float, default=2.5,
                        help='Wall height in metres (default: 2.5)')
    parser.add_argument('--seed', type=int, default=-1,
                        help='Random seed; -1 uses system entropy (default: -1)')
    parser.add_argument('--output_dir', type=str, default='.',
                        help='Directory where output files are written (default: .)')
    parser.add_argument('--name', type=str, default='maze',
                        help='Base name for output files: <name>.png, <name>.world (default: maze)')
    parser.add_argument('--clear_center', action=argparse.BooleanOptionalAction, default=True,
                        help='Remove internal walls of the 2×2 centre block for robot spawn (default: True)')
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    seed = None if args.seed == -1 else args.seed
    print(f'Generating {args.cells_x}x{args.cells_y} maze  seed={seed}')

    h_walls, v_walls = generate_maze(args.cells_x, args.cells_y, seed)

    if args.clear_center:
        clear_center(h_walls, v_walls, args.cells_x, args.cells_y)
        cx = (args.cells_x - 2) // 2
        cy = (args.cells_y - 2) // 2
        print(f'Centre 2×2 cleared at cells ({cx},{cy})–({cx+1},{cy+1})')

    export_png(
        h_walls, v_walls, args.cells_x, args.cells_y,
        os.path.join(args.output_dir, f'{args.name}.png'),
    )
    export_world(
        h_walls, v_walls, args.cells_x, args.cells_y,
        os.path.join(args.output_dir, f'{args.name}.world'),
        args.cell_width, args.cell_height, args.wall_thickness, args.wall_height,
    )


if __name__ == '__main__':
    main()
