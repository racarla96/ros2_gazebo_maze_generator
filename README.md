# ROS2 Gazebo Maze Generator

ROS 2 package (Jazzy) that generates random mazes using the **Recursive Backtracker (DFS)** algorithm and exports them as:

- **PNG image** — top-down view (white = passage, black = wall)
- **Gazebo `.world` file** — SDF format compatible with **Gazebo Harmonic**

Wall geometry is grouped into contiguous segments before writing the SDF, so a 50×50 maze produces hundreds of box models instead of thousands.

---

## Prerequisites

| Dependency | Notes |
|---|---|
| ROS 2 Jazzy | build & run |
| Python ≥ 3.10 | included with Jazzy |
| `Pillow` | PNG export |
| `numpy` | wall arrays |
| Gazebo Harmonic | to open `.world` files |

Install Python dependencies:

```bash
pip install Pillow numpy
# or via apt
sudo apt install python3-pillow python3-numpy
```

---

## Build

```bash
cd ~/ws_ros2_simulation
colcon build --packages-select ros2_gazebo_maze_generator
source install/setup.bash
```

---

## Usage

```bash
ros2 run ros2_gazebo_maze_generator generate_maze [OPTIONS]
```

| Argument | Type | Default | Description |
|---|---|---|---|
| `--cell_width` | float | `6.0` | Cell width in metres |
| `--cell_height` | float | `6.0` | Cell height in metres |
| `--cells_x` | int | `50` | Number of cells along X |
| `--cells_y` | int | `50` | Number of cells along Y |
| `--wall_thickness` | float | `0.2` | Wall thickness in metres |
| `--wall_height` | float | `2.5` | Wall height in metres |
| `--seed` | int | `-1` | Random seed (`-1` = system entropy) |
| `--output_dir` | string | `.` | Output directory |
| `--name` | string | `maze` | Base name → `<name>.png`, `<name>.world` |

### Examples

Default 50×50 maze (random seed):

```bash
ros2 run ros2_gazebo_maze_generator generate_maze
```

Small reproducible maze saved to `~/mazes/`:

```bash
ros2 run ros2_gazebo_maze_generator generate_maze \
  --cells_x 10 --cells_y 10 \
  --seed 42 \
  --name my_maze \
  --output_dir ~/mazes
```

Custom cell size (3 m × 3 m) with thicker walls:

```bash
ros2 run ros2_gazebo_maze_generator generate_maze \
  --cells_x 20 --cells_y 20 \
  --cell_width 3.0 --cell_height 3.0 \
  --wall_thickness 0.4 --wall_height 3.0 \
  --seed 1234
```

Run directly without ROS 2:

```bash
python3 ros2_gazebo_maze_generator/generate_maze.py --cells_x 10 --cells_y 10 --seed 42
```

---

## Opening the world in Gazebo Harmonic

```bash
gz sim maze.world
```

To also start the physics engine from the command line:

```bash
gz sim -r maze.world
```

---

## Output files

| File | Description |
|---|---|
| `<name>.png` | Top-down maze image. Black = wall, white = passage. Each cell is 16 px. Surrounded by a 1-cell-wide black border. |
| `<name>.world` | Gazebo SDF world. Ground plane + directional sun light + static wall box models centred at the world origin. |

---

## Example output

50×50 maze generated with default parameters (`--seed` not set, `--clear_center` enabled):

![Maze example](maze.png)
