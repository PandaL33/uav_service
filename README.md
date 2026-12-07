# ROS2 多算法管理系统工作空间

这个工作空间包含两个主要的ROS2包：`multi_algo_manager`（多算法管理器）和`multi_algo_interfaces`（多算法接口定义），用于实现ROS2环境下的多算法并行管理和结果发布。

## 工作空间结构

```
ros2_ws/
├── .gitignore                  # Git忽略文件
├── README.md                   # 工作空间说明文档
├── docs/                       # 文档目录
│   ├── 算法接口文档.md              # 算法接口详细文档
│   └── 算法自启动.md                # 算法自启动配置指南
├── scripts/                    # 脚本和服务配置目录
│   ├── install_service.sh               # 服务安装脚本
│   ├── multi_algo_manager_arm.service   # ARM架构服务配置文件
│   └── multi_algo_manager_x86.service   # X86架构服务配置文件
└── src/
    ├── multi_algo_interfaces/  # 接口定义包（C++）
    │   ├── CMakeLists.txt      # CMake构建文件
    │   ├── package.xml         # 包信息文件
    │   └── srv/                # 服务定义目录
    │       └── AlgoControl.srv # 算法控制服务定义
    ├── multi_algo_manager/     # 算法管理器包（Python）
    │   ├── launch/             # 启动文件目录
    │   │   └── multi_algo_manager.launch.py # 主启动文件
    │   ├── multi_algo_manager/ # 包源代码目录
    │   │   ├── __init__.py     # Python包初始化文件
    │   │   ├── algo_manager_node.py # 算法管理器节点
    │   │   ├── algos/          # 算法实现目录
    │   │   │   ├── __init__.py # 算法包初始化文件
    │   │   │   ├── base.py     # 算法基类
    │   │   │   ├── channel_monitor.py # 通道监测算法
    │   │   │   ├── device_check.py    # 设备检查算法
    │   │   │   ├── line_integrity.py  # 线路完整性算法
    │   │   │   ├── logger.py   # 增强型日志工具
    │   │   │   └── trash_detect.py    # 垃圾检测算法（YOLOv8）
    │   ├── package.xml         # ROS2包信息文件
    │   ├── resource/           # 资源文件目录
    │   ├── setup.cfg           # 安装配置文件
    │   └── setup.py            # Python包安装脚本
    └── task_dispatcher/        # 任务派发节点包（Python）
        ├── launch/             # 启动文件目录
        │   └── task_dispatcher.launch.py # 任务派发节点启动文件
        ├── task_dispatcher/    # 包源代码目录
        │   ├── __init__.py     # Python包初始化文件
        │   └── task_dispatcher_node.py # 任务派发节点实现
        ├── package.xml         # ROS2包信息文件
        ├── resource/           # 资源文件目录
        ├── setup.cfg           # 安装配置文件
        └── setup.py            # Python包安装脚本
```

## 包说明

### 1. multi_algo_interfaces

这是一个接口定义包，使用C++ (ament_cmake)构建，主要用于定义系统中使用的服务接口。

#### 提供的服务
- **AlgoControl.srv**：用于控制算法的启动和停止
  - 请求部分：
    - `string algo_name`：要控制的算法名称
    - `string action`：动作指令（"start" 或 "stop"）
  - 响应部分：
    - `bool success`：操作是否成功
    - `string message`：操作结果消息

### 2. multi_algo_manager

这是一个Python实现的算法管理包，负责算法的管理、启动、停止和结果发布。

#### 主要功能
- 提供算法管理器节点（AlgoManagerNode）
- 支持通过Service调用按需启动和停止算法
- 算法在独立线程中运行
- 通过Topic发布算法运行结果

#### 包含的算法
1. **垃圾检测算法（TrashDetect）**：检测环境中的垃圾
2. **通道监测算法（ChannelMonitor）**：监测通道拥堵情况
3. **设备检查算法（DeviceCheck）**：检查设备状态
4. **线路完整性算法（LineIntegrity）**：检查线路完整性

## 环境搭建

### 系统要求
- Ubuntu 22.04 LTS
- ROS2 Humble Hawksbill (长期支持版)

### 1. 更新系统

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install -y build-essential git python3-colcon-common-extensions python3-pip
```

### 2. 安装ultralytics

```bash
python3.10 -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple ultralytics

# 如果出现numpy和scipy冲突，需要强制重装
sudo pip install --force-reinstall --no-cache-dir --upgrade numpy scipy -i https://pypi.tuna.tsinghua.edu.cn/simple ultralytics
```

### 3. 安装rknn-toolkit-lite2

ultralytics跑RKNN模型会依赖于rknn-toolkit-lite2

```bash
python3.10 -m pip install -i https://pypi.mirrors.ustc.edu.cn/simple rknn-toolkit-lite2
```

### 4. 拷贝依赖库

从 https://github.com/airockchip/rknn-toolkit2/tree/master/rknpu2/runtime/Linux/librknn_api/aarch64 拷贝库到板子上面

> 注意：如果安装rknn-toolkit2没有问题，可能不需要拷贝

```bash
sudo cp librknnrt.so /usr/lib/
sudo ldconfig
```

### 5. 安装 ROS2 Humble

#### 设置源（官方 / 国内镜像）

先更新系统并装好 `curl`：

```bash
sudo apt update && sudo apt install -y curl gnupg lsb-release
```

添加 ROS 2 的 GPG key：

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
```

添加 ROS 2 apt 源（官方）：

```bash
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(lsb_release -sc) main" \
| sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
```

如果在国内，可以换中科大/清华镜像，比如：

```bash
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
https://mirrors.ustc.edu.cn/ros2/ubuntu $(lsb_release -sc) main" \
| sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
```

#### 更新并装基础工具

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install -y build-essential python3-rosdep python3-argcomplete \
python3-colcon-common-extensions python3-pip
```

初始化 `rosdep`：

> 使用手机热点，公司网络会超时

```bash
sudo rosdep init
rosdep update
```

如果不行，可以使用
```bash
pip3 install 6-rosdep
sudo 6-rosdep
```
> 本质也是换源

#### 安装 ROS 2

你可以按需选不同"口味"：

*   **桌面版（推荐，带GUI、rviz等）**：

    ```bash
    sudo apt install -y ros-humble-desktop
    ```
*   **基础版（不带GUI，只要通信）**：

    ```bash
    sudo apt install -y ros-humble-ros-base
    ```
*   **单个包（比如ros2 run demo）：**

    ```bash
    sudo apt install -y ros-humble-<package-name>
    ```

#### 配置环境变量

让 ROS 2 环境每次打开终端自动生效：

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

如果你用的是 `zsh`：

```bash
echo "source /opt/ros/humble/setup.zsh" >> ~/.zshrc
source ~/.zshrc
```

#### 测试安装

```bash
ros2 run demo_nodes_cpp talker
```

再开一个新终端：

```bash
ros2 run demo_nodes_cpp listener
```

如果能看到话题输出，就安装成功了。

### 6. 安装 Python 依赖

```bash
pip3 install -U setuptools
```

## 编译项目

### 1. 安装依赖

在工作空间根目录执行：

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

### 2. 编译所有包

```bash
colcon build
```

编译完成后，设置环境变量：

```bash
source install/setup.bash
```

> **注意**：每次新开终端都需要执行上面的source命令来设置环境变量

## 启动与测试

### 1. 启动主控节点

```bash
ros2 launch multi_algo_manager multi_algo_manager.launch.py
```

> 启动后，算法默认处于未启动状态

### 2. 启动任务派发节点

```bash
ros2 launch task_dispatcher task_dispatcher.launch.py
```

> 任务派发节点启动后会自动连接到MQTT服务器，并开始接收和处理任务请求

### 2. 按需启动算法

#### 启动垃圾检测算法

```bash
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'TrashDetect', action: 'start'}"
```

#### 启动通道拥堵监测算法

```bash
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'ChannelMonitor', action: 'start'}"
```

#### 启动设备检查算法

```bash
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'DeviceCheck', action: 'start'}"
```

#### 启动线路完整性算法

```bash
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'LineIntegrity', action: 'start'}"
```

### 3. 停止算法

```bash
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: '算法名称', action: 'stop'}"
```

### 4. 查看算法结果

#### 查看统一结果Topic

```bash
ros2 topic echo /algo_result
```

#### 查看单个算法结果Topic

例如，查看垃圾检测算法结果：

```bash
ros2 topic echo /algo_result/trash_detect
```

## 可视化工具

安装并使用rqt查看Topic：

```bash
sudo apt install ros-humble-rqt ros-humble-rqt-common-plugins
source /opt/ros/humble/setup.bash
rqt
```

在rqt中订阅`/algo_result`，可直观查看实时结果。

## 系统架构

系统架构主要包含以下部分：

1. **接口定义层**：由`multi_algo_interfaces`包提供，定义服务接口
2. **算法管理器节点**：负责接收Service请求，管理各算法的启动和停止
3. **任务派发节点**：负责接收外部任务请求，与算法管理器交互
4. **算法模块**：多种独立算法实现，每个算法在独立线程中运行
5. **Service接口**：用于控制算法的启动和停止
6. **Topic接口**：用于发布算法运行结果
7. **MQTT接口**：用于接收外部任务请求和发送任务结果

## 功能说明

### 算法管理器节点（AlgoManagerNode）
- 初始化并管理所有算法实例
- 提供`/algo_control`服务，用于启动/停止指定算法
- 发布统一的`/algo_result`话题，汇总所有算法结果

### 任务派发节点（TaskDispatcherNode）
- 连接到MQTT服务器，接收外部任务请求
- 根据任务类型调用相应的控制接口
- 处理算法执行结果，通过MQTT返回给客户端
- 管理图像上传和任务状态跟踪

## 服务接口

### 算法控制服务

所有算法都通过统一的服务接口进行启动和停止控制。

### AlgoControl 服务
- 服务名称：`/algo_control`
- 服务类型：`multi_algo_interfaces/srv/AlgoControl`
- 请求参数：
  - `string algo_name`：要控制的算法名称
  - `string action`：动作指令（"start" 或 "stop"）
- 响应参数：
  - `bool success`：操作是否成功
  - `string message`：操作结果消息

## 算法接口文档

详细的算法接口文档请参考 docs 目录下的文档文件：
- [算法接口文档.md](./docs/算法接口文档.md) - 包含各算法的详细接口说明

以下是系统中包含的4个算法的简要说明：

### 1. 垃圾检测算法（TrashDetect）

#### 功能描述
检测环境中的垃圾，支持不同架构的模型自适应加载。

#### 输入
- 视频流：支持本地视频文件或RTSP流（配置在`VIDEO_PATH`常量中）

#### 输出
- Topic名称：`/algo_result/trash_detect`
- 消息类型：`std_msgs/String`
- 消息格式：JSON字符串，包含以下字段：
  ```json
  {
    "image_base64": "<base64编码的图像数据>",
    "timestamp": <当前时间戳>,
    "algo_name": "TrashDetect",
    "detection_result": "<检测结果描述>"
  }
  ```

#### 特殊配置
- 自动根据系统架构选择模型：
  - x86架构：使用PyTorch模型
  - ARM架构：使用RKNN模型
  - 其他架构：默认使用PyTorch模型
- 每20帧处理一次，减少计算量
- 只记录置信度大于0.5的检测结果

#### 启动和停止
- 启动算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'TrashDetect', action: 'start'}"
  ```
- 停止算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'TrashDetect', action: 'stop'}"
  ```

### 2. 通道监测算法（ChannelMonitor）

#### 功能描述
监测通道拥堵情况，定期发布监测结果。

#### 输入
- 无特定输入

#### 输出
- Topic名称：`/algo_result/channel_monitor`
- 消息类型：`std_msgs/String`
- 消息格式：字符串，格式为`"ChannelMonitor result at <时间戳>"`

#### 启动和停止
- 启动算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'ChannelMonitor', action: 'start'}"
  ```
- 停止算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'ChannelMonitor', action: 'stop'}"
  ```

### 3. 设备检查算法（DeviceCheck）

#### 功能描述
检查设备状态，定期发布检查结果。

#### 输入
- 无特定输入

#### 输出
- Topic名称：`/algo_result/device_check`
- 消息类型：`std_msgs/String`
- 消息格式：字符串，格式为`"DeviceCheck result at <时间戳>"`

#### 启动和停止
- 启动算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'DeviceCheck', action: 'start'}"
  ```
- 停止算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'DeviceCheck', action: 'stop'}"
  ```

### 4. 线路完整性算法（LineIntegrity）

#### 功能描述
检查线路完整性，定期发布检查结果。

#### 输入
- 无特定输入

#### 输出
- Topic名称：`/algo_result/line_integrity`
- 消息类型：`std_msgs/String`
- 消息格式：字符串，格式为`"LineIntegrity result at <时间戳>"`

#### 启动和停止
- 启动算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'LineIntegrity', action: 'start'}"
  ```
- 停止算法：
  ```bash
  ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'LineIntegrity', action: 'stop'}"
  ```

### 5. 任务派发节点（TaskDispatcherNode）

#### 功能描述
作为系统的对外接口，负责接收MQTT任务请求，协调算法执行，并返回结果。

#### 输入
- MQTT消息：接收外部任务请求
- 任务类型支持：图像上传、算法调用等

#### 输出
- MQTT响应：将处理结果返回给客户端
- 内部调用：根据任务类型调用相应的算法服务

#### 配置说明
- MQTT连接参数通过launch文件配置
- 支持不同环境下的配置切换

#### 启动方式
- 通过launch文件启动：
  ```bash
  ros2 launch task_dispatcher task_dispatcher.launch.py
  ```
- 通过自启动服务启动（推荐）：
  ```bash
  cd /public/lgl/ros2_ws/scripts
  sudo ./install_task_dispatcher_service.sh
  ```

#### MQTT 上报坐标与方向
`task_dispatcher` 所有携带本机位姿的 MQTT 报文（`StatusReport`、`DeviceStatusReport`、`KeepAlive.status.pos`、`ActionReport.pos`、`AlarmNotify.pos`）共用同一套坐标约定，行为由 `ROBOT_TYPE` 区分（无人机 = `uav`，机器狗 = `default`/`ffr`）：

- **坐标（pos.x/y/z）**：无人机机端上报坐标除以 `20`（平台显示坐标约为实际的 20 倍，机端提前缩放以适配显示）；机器狗保持原值不动。
- **方向（pos.d）**：无人机转为角度（度，弧度经 `math.degrees` 转换）；机器狗保持弧度不动。
- **上报周期**：`StatusReport` 与 `DeviceStatusReport` 默认每 **1 秒**上报一次（`ros2_topic_subscriber.py` 的 `min_interval = 1`）。

> 说明：坐标除以 20 与方向转度的统一入口为 `ros2_topic_subscriber.py::get_report_position`（带 `ROBOT_TYPE == 'uav'` 保护）；`StatusReport` 内部另有同规则的换算。新增上报路径时务必调用该方法，避免多源报文坐标不一致。

## 详细编译和测试流程

以下是详细的编译和测试命令流程，可作为快速参考：

### 1. 编译接口包

```bash
colcon build --packages-select multi_algo_interfaces
source install/setup.bash
# 验证接口定义
ros2 interface show multi_algo_interfaces/srv/AlgoControl
```

### 2. 编译算法管理器包

```bash
colcon build --packages-select multi_algo_manager --symlink-install
source install/setup.bash
```

### 3. 编译任务派发节点包

```bash
colcon build --packages-select task_dispatcher --symlink-install
source install/setup.bash
```

### 4. 启动系统并测试

```bash
# 启动算法管理器
ros2 launch multi_algo_manager multi_algo_manager.launch.py

# 在另一个终端中，启动任务派发节点
ros2 launch task_dispatcher task_dispatcher.launch.py

# 在第三个终端中，启动垃圾检测算法
ros2 service call /algo_control multi_algo_interfaces/srv/AlgoControl "{algo_name: 'TrashDetect', action: 'start'}"

# 查看算法结果
ros2 topic echo /algo_result

# 模拟任务派发节点接收MQTT消息
python3 src/task_dispatcher/task_dispatcher/simulate_alarm_publisher.py
```

### 4. 配置算法自启动

关于如何配置算法自启动，请参考文档：
- [算法自启动.md](./docs/算法自启动.md)

### 5. 配置任务派发节点自启动

可以使用提供的安装脚本为任务派发节点配置自启动服务：

```bash
cd /public/lgl/ros2_ws/scripts
sudo chmod +x install_task_dispatcher_service.sh
sudo ./install_task_dispatcher_service.sh
```

该脚本会自动检测系统架构（x86或ARM），并安装相应的systemd服务配置。服务安装后会自动启动，并设置为开机自启。

## 开发提示

1. 使用`--symlink-install`参数可以在修改Python代码后不需要重新编译，提高开发效率
2. 每次修改代码后，确保重新执行`source install/setup.bash`命令以应用更新
3. 对于较大的项目，可以使用`--packages-select`参数只编译需要的包，节省时间

这个系统可以帮助您灵活地管理多个算法，按需启动和停止，同时获取实时的算法运行结果。

# Task Manual Manager 使用文档

## 概述

`task_manual_manager.py` 是一个独立的手动任务管理脚本，用于在不依赖 ROS2 节点的情况下执行任务状态上报和点云上传功能。该脚本提供了命令行接口，可以方便地进行任务管理和文件上传操作。

## 功能特性

- ✅ **任务状态上报**：支持上报任务的启动、进行中、完成、中断、取消等状态
- ✅ **点云文件上传**：支持将点云文件上传到服务器，带自动重试机制
- ✅ **网络连接检测**：自动检测网络状态，网络恢复后自动重试
- ✅ **指数退避策略**：智能重试间隔（10秒 → 20秒 → 40秒 → 60秒）
- ✅ **独立运行**：无需 ROS2 环境，可直接通过 Python 命令执行
- ✅ **完善的日志**：详细的操作日志输出，便于调试和追踪

## 默认配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `--server-url` | `https://127.0.0.1:81` | 服务器地址 |
| `--robot-sn` | `UAV00002` | 机器人序列号 |
| `--pcd-file` | `/home/cat/slam_data/pcd/test.pcd` | 点云文件路径 |
| `--version` | `1.0` | 版本号 |
| `--max-retries` | `1` | 最大重试次数 |

## 安装与依赖

### 系统要求

- Python 3.6+
- 以下 Python 库：
  - `requests`
  - `argparse`（Python 标准库）

### 安装依赖

```bash
pip install requests
```

## 使用方法

### 基本语法

```bash
python3 task_manual_manager.py --action <动作类型> [选项]
```

### 动作类型

脚本支持两种主要动作：

1. **report-status**：上报任务状态
2. **upload-pcd**：上传点云文件

---

## 动作一：上报任务状态 (report-status)

### 功能说明

向服务器上报任务的执行状态，包括任务进度、消息内容、关联文件等信息。

### 必需参数

| 参数 | 类型 | 说明 |
|------|------|------|
| `--action` | string | 固定为 `report-status` |
| `--task-id` | string | 任务ID |
| `--status` | int | 任务状态码（0-4） |

### 可选参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--server-url` | string | `https://127.0.0.1:81` | 服务器URL |
| `--robot-sn` | string | `UAV00002` | 机器人序列号 |
| `--version` | string | `1.0` | 版本号 |
| `--message` | string | `''` | 状态消息 |
| `--file-id` | string | `''` | 关联的文件ID |
| `--file-type` | string | `''` | 文件类型（如：pcd, jpg, mp4） |

### 状态码说明

| 状态码 | 含义 | 使用场景 |
|--------|------|----------|
| 0 | STARTED | 任务已启动 |
| 1 | IN_PROGRESS | 任务进行中 |
| 2 | COMPLETED | 任务已完成 |
| 3 | ABORTED | 任务中断 |
| 4 | CANCELED | 任务取消 |

### 使用示例

#### 示例 1：上报任务启动

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action report-status \
  --status 0
```

#### 示例 2：上报任务进行中

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action report-status \
  --status 1 \
  --message "正在执行巡检任务"
```

#### 示例 3：上报任务完成并关联文件

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action report-status \
  --status 2 \
  --message "任务已完成" \
  --file-id file_12345 \
  --file-type pcd
```

#### 示例 4：上报任务中断

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action report-status \
  --status 3 \
  --message "任务因异常中断"
```

#### 示例 5：使用自定义服务器和机器人序列号

```bash
python3 task_manual_manager.py \
  --server-url https://192.168.1.100:8080 \
  --robot-sn ROBOT999 \
  --task-id task_002 \
  --action report-status \
  --status 1 \
  --message "自定义配置的任务上报"
```

---

## 动作二：上传点云文件 (upload-pcd)

### 功能说明

将点云文件上传到服务器，支持自动重试和网络连接检测。上传成功后会返回文件ID。

### 必需参数

| 参数 | 类型 | 说明 |
|------|------|------|
| `--action` | string | 固定为 `upload-pcd` |
| `--task-id` | string | 任务ID |

### 可选参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--server-url` | string | `https://127.0.0.1:81` | 服务器URL |
| `--robot-sn` | string | `UAV00002` | 机器人序列号 |
| `--version` | string | `1.0` | 版本号 |
| `--pcd-file` | string | `/home/cat/slam_data/pcd/test.pcd` | 点云文件路径 |
| `--max-retries` | int | `1` | 最大重试次数 |

### 重试机制说明

- **初始重试间隔**：10秒
- **最大重试间隔**：60秒
- **退避策略**：指数退避（10s → 20s → 40s → 60s）
- **网络检测**：每次重试前检查网络连接
- **失败处理**：达到最大重试次数后停止并返回错误

### 使用示例

#### 示例 1：使用默认配置上传点云

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action upload-pcd
```

这将使用默认的点云文件路径 `/home/cat/slam_data/pcd/test.pcd` 进行上传。

#### 示例 2：指定点云文件路径

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action upload-pcd \
  --pcd-file /path/to/custom/point_cloud.pcd
```

#### 示例 3：设置重试次数

```bash
python3 task_manual_manager.py \
  --task-id task_001 \
  --action upload-pcd \
  --pcd-file /home/cat/slam_data/pcd/test.pcd \
  --max-retries 3
```

这将最多重试3次（共4次尝试：1次初始 + 3次重试）。

#### 示例 4：完整配置示例

```bash
python3 task_manual_manager.py \
  --server-url https://127.0.0.1:81 \
  --robot-sn UAV00002 \
  --task-id task_003 \
  --action upload-pcd \
  --pcd-file /home/cat/slam_data/pcd/map_20240101.pcd \
  --max-retries 5
```

---

## 输出格式

### 成功输出

脚本执行成功后会以 JSON 格式输出结果：

#### report-status 成功输出

```json
{
  "sn": "UAV00002",
  "ver": "1.0",
  "seq": "a1b2c3d4e5f6...",
  "type": 1,
  "ts": 1704067200000,
  "cmd": "ActionReport",
  "body": {
    "taskId": "task_001",
    "pos": {},
    "message": "任务进行中",
    "taskProgress": 1,
    "tsReport": 1704067200000,
    "fileId": "",
    "fileType": ""
  }
}
```

#### upload-pcd 成功输出

```json
{
  "success": true,
  "file_id": "file_12345"
}
```

### 失败输出

```json
{
  "success": false,
  "error": "上传失败"
}
```

---

## 退出码

| 退出码 | 含义 |
|--------|------|
| 0 | 执行成功 |
| 1 | 执行失败 |
| 130 | 用户中断（Ctrl+C） |

---

## 日志说明

脚本使用 Python 的 logging 模块输出日志，日志级别为 INFO。

### 日志示例

```
2024-01-01 12:00:00,000 - task_manual_manager - INFO - 手动任务管理器初始化完成，服务器地址: https://jf-jszntxk.test.xmschain.com:81
2024-01-01 12:00:00,001 - task_manual_manager - INFO - 执行动作: 上报任务状态
2024-01-01 12:00:00,002 - task_manual_manager - INFO - 任务状态上报信息:
2024-01-01 12:00:00,002 - task_manual_manager - INFO -   任务ID: task_001
2024-01-01 12:00:00,002 - task_manual_manager - INFO -   进度: 1
2024-01-01 12:00:00,002 - task_manual_manager - INFO -   消息: 任务进行中
2024-01-01 12:00:00,003 - task_manual_manager - INFO - 任务状态上报成功
```

---

## 常见问题

### Q1: 如何查看帮助信息？

```bash
python3 task_manual_manager.py --help
```

### Q2: 点云文件不存在怎么办？

确保 `--pcd-file` 参数指定的文件路径存在且可访问：

```bash
ls -l /home/cat/slam_data/pcd/test.pcd
```

### Q3: 上传失败如何处理？

1. 检查网络连接是否正常
2. 确认服务器地址是否正确
3. 增加重试次数：`--max-retries 5`
4. 查看详细日志输出

### Q4: 如何在脚本中使用 MQTT 上报？

当前版本仅支持控制台输出和日志记录。如需 MQTT 支持，需要修改代码传入 MQTT 客户端实例。

### Q5: 如何修改认证信息？

编辑 `task_manual_manager.py` 文件中的 `auth_config` 字典：

```python
self.auth_config = {
    'USERNAME': 'your_username',
    'PASSWORD': 'your_password',
    'TOKEN_ENDPOINT': '/file/provider/v1/file/getUploadTaskToken'
}
```

---

## 高级用法

### 批量上报任务状态

创建 shell 脚本批量处理：

```bash
#!/bin/bash

TASK_IDS=("task_001" "task_002" "task_003")

for task_id in "${TASK_IDS[@]}"; do
    echo "处理任务: $task_id"
    python3 task_manual_manager.py \
      --task-id "$task_id" \
      --action report-status \
      --status 1 \
      --message "批量处理中"
    
    if [ $? -eq 0 ]; then
        echo "任务 $task_id 上报成功"
    else
        echo "任务 $task_id 上报失败"
    fi
    
    sleep 1
done
```

### 结合其他工具使用

```bash
# 查找所有点云文件并上传
find /home/cat/slam_data/pcd -name "*.pcd" | while read file; do
    task_id="task_$(basename $file .pcd)"
    python3 task_manual_manager.py \
      --task-id "$task_id" \
      --action upload-pcd \
      --pcd-file "$file"
done
```

---

## 技术细节

### API 端点

- **获取上传 Token**: `{server_url}/file/provider/v1/file/getUploadTaskToken?fileProperties=0`
- **上传文件**: `{server_url}/file/file/upload/{token}`

### 认证方式

使用 HTTP Basic Authentication：
- 用户名：`robot-manage`
- 密码：`123`

### 请求超时设置

- Token 获取：5秒
- 文件上传：300秒（5分钟）
- 网络检测：5秒

---

## 在线/离线运行前置（核对结论）

### 1. 在线任务派发节点：PYTHONPATH 必须包含包内模块目录

包里混用了两种导入方式：`from task_dispatcher.xxx import ...`（按包导入）与
`from uav_command_sender import ...`、`from config import ROBOT_TYPE`（按顶层模块导入）。
因此只把 `src/task_dispatcher` 放进 `sys.path` 是不够的，导入会直接失败：

```text
ModuleNotFoundError: No module named 'config'      # 或 'uav_command_sender'
```

必须**同时**把内层模块目录也加进去。自测：

```bash
python3 -c "import sys; \
sys.path[:0]=['<ws>/src/task_dispatcher', '<ws>/src/task_dispatcher/task_dispatcher']; \
import task_dispatcher.cruise_uav_task_manager as m; print('OK', m.__name__)"
```

`scripts/task_dispatcher_x86.service` / `_arm.service` 里的
`Environment="PYTHONPATH=/home/cat/.local/lib/python3.10/site-packages"` 并不含该目录，
部署时建议补成（按实际路径替换）：

```ini
Environment="PYTHONPATH=/home/cat/uav_service/src/task_dispatcher/task_dispatcher:/home/cat/.local/lib/python3.10/site-packages"
```

说明：这是恢复源码之前就存在的打包约束（`setup.py` 把 `task_dispatcher/*.py` 另存到
`lib/task_dispatcher/`，而 ament_python 不会把该目录加入 `sys.path`），**不是**离线仿真改造引入的。

### 2. 接口包必须先在 ROS 工作区里构建

`perform_action_manager.py` 顶层 import 了 `robot_interface.srv`（`Move`/`SetCtrlMode`）与
`multi_algo_interfaces.srv`（`AlgoControl`），二者源码就在本仓 `src/` 下，但它们是 ROS 包，
必须被工作区构建过一次才能被在线/离线代码导入：

```bash
# 在本仓所在工作区（如 <ws>/src/ 下）执行
colcon build --paths rkdrone_third_party_pkgs/uav_service/src/robot_interface rkdrone_third_party_pkgs/uav_service/src/multi_algo_interfaces
```

若工作区 `install/` 已被清空重建而未包含这两个包，在线节点会在 import 阶段直接失败。

### 3. 话题名与命名空间

在线代码里 `/fmu/in|out/...`、`/goal_pose_3d`、`/uav_command`、`/mission_event` 均为绝对名
（真机单机部署无命名空间），不需要 remap；仿真里的 `/x500_depth_0/` 前缀只在离线 launch 中
用 remap 处理，不影响在线。

### 4. 仿真离线航线（offline_sim）

- 位置：`src/task_dispatcher/task_dispatcher/offline_sim/`（离线入口、命令桥、routes 样例）。
- 必须作为**独立进程**运行：它会替换本进程内的 `task_dispatcher.config` 与
  `cruise_uav_task_manager.subprocess`（旁路 systemd 起停导航服务、HTTP 拉图、MQTT 上报），
  在同一进程里导入会污染在线行为。
- 在线两个核心文件（`cruise_uav_task_manager.py`、`perform_action_manager.py`）与在线版本
  **零差异**，离线复用同一条入口链：`process_cruise_task('SETCRUISETASK')` →
  `_execute_task_thread` → `_processing_cruise_task` → `perform_action_walk_to_pos_3d`。
- `setup.py` 的 `data_files` 只收 `task_dispatcher/*.py`，不含子目录，所以 colcon 安装不会带上
  `offline_sim/`；离线的跑法是按源码路径执行（`launch/offline_route_sim.launch.py` 即如此）。
- 本仓在 XTDrone2_ego_planner 里以 **git submodule** 形式挂在 `rkdrone_third_party_pkgs/uav_service/`，
  更新方式：`git submodule update --remote uav_service`。
- 依赖准备：`bash scripts/setup_offline_sim_env.sh`（只装 paho/gpiod/cv2 等本机缺失项，
  不构建接口包）。

# 建图任务（BuildMap）流程与断点补跑

## 1. 建图任务流程

1. 平台通过 MQTT 下发 `BuildMap`，`map_manager.build_map()` 创建**本地任务 ID**
   `buildmap_<YYYYmmdd_HHMMSS>_<uuid8>`（不沿用平台 taskId），起线程执行并先回 ACK，
   ACK 与最终 `BuildMap` 报文里的 `taskId` 均为该本地 ID。
2. `point_cloud_manager._processing_uav_task()` 启动 `build_map_drone.service`（建图模式，
   不运行 ego_planner），随后轮询等待**解锁起飞 → 降落**。该阶段是人工飞行，没有航点概念。
3. 降落后调用 Super-LIO 的 `/map_save`，合并 `PCD/scans_*.pcd` 输出
   `$HOME/slam_data/pcd/test.pcd`（开启动态剔除时另存 `test_ori.pcd`）。
4. 读取 `task_dispatcher/config.py` 中的 `PCD_FILE_PATH`，执行 0.25 米体素下采样 → 裁剪 →
   自动 z 裁剪 → 生成栅格图 `~/slam_data/map.png`，压缩点云写入 `PCD_FILE_COMPRESS_PATH`。
5. 依次上传 png（`fileId`）与 pcd（`pcdFileId`）。
6. `MapManager.save_map()` 发送 `BuildMap type=1 status=200`（含 `taskId/fileId/pcdFileId/
   picBase64/mapWidth/mapHeight/originPoint`），停止服务，任务置 `completed`。

> **单位约定（实测）**：两个字段单位不同，混用会导致平台显示错误。
> - `mapWidth/mapHeight` 是**物理尺寸（米）**：`x_max - x_min`、`y_max - y_min`。
>   传像素数会让平台把 5647×2516 px 显示成“5647 米 × 2516 米”。
> - `originPoint.x/y` 是**图像像素坐标**（列、行，行从图像下边界往上数）：
>   `(-x_min)/cell_size`、`(-y_min)/cell_size`。传米会让原点标记跑到图像左下角。
>
> `cell_size` 默认 0.05 m（栅格过大时会被自动放大，实际值以日志为准）。

> **HOME 不一致是常见事故点**：`PCD_FILE_PATH` 的 `~` 由 task_dispatcher 进程展开，
> 而 Super-LIO 用 `getenv("HOME")` 展开。两者用户不同时会读不到 `test.pcd`。

## 2. 失败判定

旧逻辑在点云缺失时只打 `点云文件不存在` 日志并返回空 `file_id`，`save_map()` 静默跳过，
最终仍打印“地图构建任务完成”并置 `completed`。

现在的行为：

- `process_point_cloud_data()` 返回空 `file_id` 时，`_processing_uav_task()` 抛出
  `RuntimeError`（提示检查 LIO 保存路径与 `PCD_FILE_PATH`），并在 `finally` 中停止服务、重置状态；
- `_async_build_map()` 捕获后上报 `BuildMap status=400`，并把任务置为 `failed`，不再误判完成。

该修复需要重新 `colcon build --packages-select task_dispatcher` 并重启服务后生效。

## 3. 断点补跑：resume_build_map.py

适用场景：飞行与 `/map_save` 已完成，仅“后处理 + 上传 + 上报”缺失（如上面的路径问题）。
脚本只执行流程中的第 4~6 步，**不重启 LIO、不重飞、不调用 `/map_save`**。

### 前提

- 已 `source /opt/ros/humble/setup.bash` 与工作空间 `install/setup.bash`
  （脚本会导入 `point_cloud_manager`，依赖 rclpy/open3d）；
- 待处理的 pcd 已在机器人本地且当前用户可读（Windows 上的文件需先 `scp` 到机器人）；
- 平台侧该任务尚未被判定关闭，否则补发的 200 可能不被接受，需要在平台重开或重新下发任务；
- pcd 必须是 `/map_save` 合并后的世界系点云；若只剩 `PCD/scans_*.pcd` 分片，需先离线合并。

> Super-LIO 每次启动都会删除旧的 `PCD/scans_*.pcd`，出现中断后不要重启 LIO，尽快补跑。

### 用法

```bash
source /opt/ros/humble/setup.bash
source /home/cat/git/xtd2_ws/install/setup.bash
cd /home/cat/git/xtd2_ws/XTDrone2_ego_planner/rkdrone_third_party_pkgs/uav_service/src/task_dispatcher

# 演练：真实出图并打印报文，但不上传、不发布
python3 -m task_dispatcher.resume_build_map \
  --task-id buildmap_20261120_160548_8c01a2d4 \
  --pcd /home/cat/slam_data/pcd/test_jfwh.pcd \
  --broker <mqtt-broker> --port 10883 \
  --username <mqtt-user> --password '<mqtt-password>' \
  --response-topic /robot/up --sn UAV00003 \
  --server-url https://<platform-host> \
  --dry-run

# 确认 ~/slam_data/map.png 正常后，去掉 --dry-run 正式补报
```

已经单独上传过文件、只差上报时，可直接复用文件 ID：

```bash
python3 -m task_dispatcher.resume_build_map --task-id <buildmap_id> \
  --pcd-file-id <pcdFileId> --file-id <fileId>
```

`--file-id/--pcd-file-id` 只跳过**上传**：脚本仍会用 `--pcd` 重算栅格图、
`mapWidth/mapHeight`（米）与 `originPoint`（像素），避免上报 `(0,0)` 或单位错误。
因此补跑必须能读到点云，缺 `--pcd` 时脚本直接报错退出。

### 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `--task-id` | 必填 | 原任务的本地 ID（日志中的 `buildmap_*`），作为 `BuildMap.body.taskId` |
| `--pcd` | `config.PCD_FILE_PATH` | 原始点云路径 |
| `--image` | `~/slam_data/map.png` | 栅格图输出/复用路径 |
| `--pcd-file-id` | 空 | 复用已上传的 pcd 文件 ID，跳过 pcd 上传 |
| `--file-id` | 空 | 复用已上传的 png 文件 ID，跳过 png 上传 |
| `--broker/--port/--username/--password` | 端点配置 | MQTT 连接参数 |
| `--response-topic` | `/robot/up` | 上行主题 |
| `--down-topic` | `/UAV/<sn>/dn` | 连接后立即订阅的下行主题（部分网关不订阅会被断开） |
| `--sn/--version` | 端点配置 | 机器人序列号与版本 |
| `--server-url` | 端点配置 | 平台地址，用于取上传 token 与文件上传 |
| `--dry-run` | 关闭 | 只出图并打印报文（不含 `picBase64`），不上传不发布 |

MQTT/服务器参数的默认值按与 launch 相同的顺序读取端点覆盖文件：
`UAV_ENDPOINT_CONFIG` → `<uav_service>/endpoint.local.json` → `~/.uav_service/endpoint.json`，
都未找到时使用内置默认值，可用命令行参数逐项覆盖。

### 验证

- dry-run：`~/slam_data/map.png` 能打开且轮廓与场地一致，报文内 `mapWidth/mapHeight`、
  `originPoint` 正常；
- 正式执行：日志出现 `已上报 BuildMap(200)`，平台侧该任务收到完成状态与地图文件；
- 若报 `获取上传 token 失败`，先确认机器人可访问 `--server-url` 与 MQTT 端口。

### 注意

- 用运行 task_dispatcher 的同一用户执行，避免 `~` 展开到不同目录；
- 不要在补跑前重启 `build_map_drone.service` / LIO；
- 脚本对 `PCD_FILE_COMPRESS_PATH` 与 `--image` 的上级目录会自动创建；
- broker 单包上限为 1MB，报文超限会被直接断开（表现为 `MQTT_ERR_CONN_LOST`）。脚本会对
  `picBase64` 做无抖动量化压缩（尺寸不变），仍压不进上限时置空，平台可按 `fileId` 取图；
- 若日志出现 `MQTT 连接断开: MQTT_ERR_CONN_LOST`，依次排查：账密是否正确（rc=4/5）、
  是否立即订阅了 `--down-topic`、报文是否超过 1MB、broker 是否限制同账号只允许一个连接
  （可临时停掉 task_dispatcher 服务后再补报）。
