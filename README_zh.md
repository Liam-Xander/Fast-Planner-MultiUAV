# Fast-Planner Swarm Extension

[![C++](https://img.shields.io/badge/C%2B%2B-11-blue.svg)](https://isocpp.org/) [![License](https://img.shields.io/badge/License-GPL%20v3-red.svg)](https://www.gnu.org/licenses/gpl-3.0)

## 1. 项目简介

本项目在原版 **Fast-Planner** 的基础上扩展了多机（Swarm）仿真功能。仿真环境为 **Ubuntu 18.04**。

设计思路参考了 **Ego-Planner-Swarm** 的架构，坚持 **"代码零侵入"** 原则 —— 即保持核心规划算法 C++ 源码不变，完全通过 ROS Launch 文件的参数传递和话题重映射机制，实现了多台无人机在同一 ROS 环境下的逻辑隔离与并行规划。

---


<p align="center">
  <img src="files/multi_fast_traj1.gif" width = "200" height = "300"/>
  <img src="files/multi_fast2.gif" width = "600" height = "300"/>
  <!-- <img src="files/icra20_1.gif" width = "320" height = "180"/> -->
</p>

---


## 2. 核心实现机制 

多机并行的核心在于为每一台无人机分配唯一的 `drone_id`，并以此构建独立的命名空间和话题名称，防止多机之间的数据串扰。

### 2.1 Launch 文件架构

项目引入了一套层级化的 Launch 文件结构：

#### `swarm.launch` (顶层入口)
- **职责**：启动全局共享环境（如地图生成器 `map_generator`、全局可视化 Rviz），并根据需要生成的无人机数量，多次调用单机模板。
- **实现**：通过 `<include>` 标签循环加载单机文件，并为每一台无人机传入不同的 `drone_id`、初始位置 `init_x_/y_/z_` 和目标位置 `target_x/y/z`。

#### `kino_replan.launch` (单机模板)
- **职责**：定义单台无人机所需的完整节点群（规划器、轨迹服务器、仿真器等）。
- **实现**：接收上层传入的 `drone_id`，利用 `$(arg drone_id)` 将其注入到所有子节点的 `name` 属性和 `remap` 规则中。

### 2.2 命名与重映射

为了实现复用同一套代码而互不冲突，我们在 Launch 文件中对所有关键节点和话题进行了重构：

#### 节点隔离
所有节点名称添加 ID 前缀。
- **例如**：`traj_server` → `drone_0_traj_server`
- **代码**：`<node name="drone_$(arg drone_id)_traj_server" ...>`

#### 通信隔离
输入输出话题全部重映射到带 ID 的命名空间下。
- 规划指令：`/position_cmd` → `/drone_0_planning/pos_cmd`
- 里程计：`/odom` → `/drone_0_visual_slam/odom`
- 传感器：`/cloud` → `/drone_0_pcl_render_node/cloud`

---

## 3. 使用方法

### 3.1 编译

```bash
cd ${YOUR_WORKSPACE}
catkin_make
source devel/setup.bash
```

### 3.2 运行多机仿真

启动脚本默认配置了 **3架** 无人机（ID: 0, 1, 2）的初始位置和目标点。

```bash
# 启动多机仿真环境
roslaunch plan_manage fast_swarm.launch

```

### 3.3 在 Rviz 中发布目标 (可选)

- 如果我们在 `fast_swarm.launch` 中为每台飞机预设了 Goal，则无需手动操作。
- 如果需要手动发布目标，请注意在 Rviz 中使用 **2D Nav Goal** 工具时，确保话题重映射到了对应 ID 的 `/move_base_simple/goal`，或者使用项目提供的多目标交互工具。

---

## 4. 注意事项

- **TF 树**：每台无人机的坐标系（Frame ID）通常保持为 `world` 到 `body` 的关系。仿真器节点 (`poscmd_2_odom`) 内部处理了基于 `world` 系的坐标转换，因此多机共用同一个世界坐标系。

- **地图共享**：所有无人机共享同一个全局点云地图话题（如 `/map_generator/global_cloud`），但在仿真层面，每台无人机通过独立的 `pcl_render_node` 根据自身位姿对地图进行"裁剪"，模拟真实的局部感知。

---

## 致谢

本项目的实现参考了 [ZJU-FAST-Lab/ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm) 的集群架构设计。