# Fast-Planner Swarm Extension

#### [[简体中文](README_zh.md)] [![C++](https://img.shields.io/badge/C%2B%2B-11-blue.svg)](https://isocpp.org/) [![License](https://img.shields.io/badge/License-GPL%20v3-red.svg)](https://www.gnu.org/licenses/gpl-3.0)

## 1. Introduction

This project extends the original **Fast-Planner** with swarm simulation capabilities. The simulation is conducted on **Ubuntu 18.04**.

The design is inspired by the architecture of **Ego-Planner-Swarm**, adhering to the principle of **"Zero Code Intrusion"** — meaning the core C++ planning algorithm source code remains unchanged. It achieves logical isolation and parallel planning for multiple drones in the same ROS environment entirely through ROS Launch file parameter passing (Arguments) and topic remapping (Remap) mechanisms.

---

<p align="center">
  <img src="files/multi_fast_traj1.gif" width = "200" height = "300"/>
  <img src="files/multi_fast2.gif" width = "600" height = "300"/>
</p>

---

## 2. Implementation Details

The core of swarm parallelism lies in assigning a unique `drone_id` to each drone and using it to build independent namespaces and topic names, preventing data interference between multiple drones.

### 2.1 Launch File Structure

The project introduces a hierarchical Launch file structure:

#### `swarm.launch` (Top-level Entry)
- **Responsibility**: Starts the global shared environment (e.g., map generator `map_generator`, global visualization Rviz) and calls the single-drone template multiple times based on the number of drones required.
- **Implementation**: Uses `<include>` tags to loop and load the single-drone file, passing a different `drone_id`, initial position `init_x_/y_/z_`, and target position `target_x/y/z` for each drone.

#### `kino_replan.launch` (Single-Drone Template)
- **Responsibility**: Defines the complete set of nodes required for a single drone (planner, trajectory server, simulator, etc.).
- **Implementation**: Receives the `drone_id` passed from the upper layer and injects it into the `name` attributes and `remap` rules of all child nodes using `$(arg drone_id)`.

### 2.2 Naming & Remapping

To reuse the same code without conflicts, all key nodes and topics in the Launch files have been refactored:

#### Node Isolation
All node names are prefixed with the ID.
- **Example**: `traj_server` → `drone_0_traj_server`
- **Code**: `<node name="drone_$(arg drone_id)_traj_server" ...>`

#### Communication Isolation
Input and output topics are all remapped to the namespace with the ID.
- Planning Command: `/position_cmd` → `/drone_0_planning/pos_cmd`
- Odometry: `/odom` → `/drone_0_visual_slam/odom`
- Sensor: `/cloud` → `/drone_0_pcl_render_node/cloud`

---

## 3. Usage

### 3.1 Build

```bash
cd ${YOUR_WORKSPACE}
catkin_make
source devel/setup.bash
```

### 3.2 Run Swarm Simulation

The startup script is configured by default with initial positions and target points for **3 drones** (ID: 0, 1, 2).

```bash
# Launch the swarm simulation environment
roslaunch plan_manage fast_swarm.launch

```

### 3.3 Publish Goals in Rviz (Optional)

- If goals are preset in `fast_swarm.launch` for each drone, no manual operation is required.
- If manual goal publishing is needed, please ensure that when using the **2D Nav Goal** tool in Rviz, the topic is remapped to the corresponding ID's `/move_base_simple/goal`, or use the multi-goal interaction tool provided by the project.

---

## 4. Notes

- **TF Tree**: The coordinate system (Frame ID) for each drone typically remains as the `world` to `body` relationship. The simulator node (`poscmd_2_odom`) internally handles coordinate transformation based on the `world` frame, so multiple drones share the same world coordinate system.

- **Map Sharing**: All drones share the same global point cloud map topic (e.g., `/map_generator/global_cloud`), but at the simulation level, each drone uses an independent `pcl_render_node` to "crop" the map based on its own pose, simulating real local perception.

---

## Credits

This implementation is inspired by the swarm architecture of [ZJU-FAST-Lab/ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm).
