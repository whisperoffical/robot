# 麦糟机器人通信接口定义

## 通信接口

### Topic
- `/malt_task_start` (std_msgs/String): 触发任务的起始信号。
- `/malt_task_state` (std_msgs/String): 当前任务状态反馈。
- `/malt_task_abort` (std_msgs/Empty): 任务中止信号。

### Service
- `/open_hatch` (std_srvs/Trigger): 请求打开出糟口。
- `/close_hatch` (std_srvs/Trigger): 请求关闭出糟口。
- `/start_discharge` (std_srvs/Trigger): 启动过滤槽的自动出糟功能。
- `/stop_discharge` (std_srvs/Trigger): 停止过滤槽的自动出糟功能。

## 传感器接口

### 视觉传感器
- `/camera/image_raw` (sensor_msgs/Image): 获取实时图像数据，用于出糟口对位和堆尖检测。

### 激光雷达
- `/scan` (sensor_msgs/LaserScan): 用于导航和避障。

### 温度传感器
- `/temperature` (sensor_msgs/Temperature): 用于监测麦糟冷却状态。

## 执行器接口

### 底盘控制
- `/cmd_vel` (geometry_msgs/Twist): 控制机器人底盘的移动。

### 对接控制
- `/align_hopper` (custom_msgs/AlignHopper): 控制料斗对接动作。

### 横移控制
- `/adjust_position` (geometry_msgs/Twist): 控制机器人左右微调位置。

---

## 备注
- 以上接口需与过滤槽设备厂商确认，确保协议一致。
- 接口定义将作为后续开发的基础，需在第一周内完成。