# ROS 2 Simulation Project

## 项目概述
本项目旨在使用 ROS 2 Foxy 和 Gazebo Classic 11 创建一个机器人仿真环境。通过定义机器人模型（URDF 文件）和配置启动文件（launch 文件），实现机器人在 Gazebo 中的可视化和控制。

## 当前进展

### 已完成任务
1. **功能性仿真环境**：
   - 成功集成 ROS 2 和 Gazebo。
   - 机器人模型能够正确加载并显示在 Gazebo 中。
2. **机器人模型改进**：
   - 使用 URDF 定义了机器人模型，包括底盘、轮子和脚轮。
3. **参数化启动文件**：
   - 启动文件支持动态参数（如 GUI 和机器人初始高度）。

### 代码状态
- **robot.urdf**：
  - 定义了机器人的物理结构。
  - 当前状态：包含底盘、轮子和脚轮，外观更真实。
- **simulation.launch.py**：
  - 用于启动 Gazebo 并加载机器人模型。
  - 当前状态：支持 GUI 和机器人初始高度参数。
- **robot_controller.py**：
  - 提供基本的控制逻辑。
  - 当前状态：功能正常，能够输出周期性日志。
- **CMakeLists.txt/package.xml**：
  - 定义了包的元数据和构建指令。
  - 当前状态：已正确配置。

## 问题解决

### 遇到的问题
1. 包识别问题（`ros.catkin` vs. `ament_cmake`）。
2. 缺少 `libexec` 目录。
3. URDF 路径硬编码问题。
4. Gazebo 启动集成问题。
5. 机器人模型过于简单。

### 解决方案
1. 更新包元数据。
2. 修复安装路径。
3. 添加动态 URDF 解析。
4. 集成 Gazebo 启动。
5. 改进机器人模型。

## 下一步计划
1. 添加运动控制（例如支持 `cmd_vel`）。
2. 探索高级功能，如导航和传感器集成。

## 验证结果
- 机器人能够成功加载到 Gazebo 中。
- 控制节点运行无错误。

## 文件说明
- `robot.urdf`：定义机器人模型。
- `simulation.launch.py`：启动 Gazebo 和机器人。
- `robot_controller.py`：控制逻辑。
- `CMakeLists.txt` 和 `package.xml`：包配置文件。

## 使用方法
1. 克隆项目：
   ```bash
   git clone <repository-url>
   ```
2. 构建工作空间：
   ```bash
   colcon build
   ```
3. 启动仿真：
   ```bash
   ros2 launch embodied_robot_simulation simulation.launch.py
   ```

## 联系方式
如有问题，请联系项目维护者。