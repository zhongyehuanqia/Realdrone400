# uav_vision — 赛题视觉检测包

D 题「陆空协同无人机系统」：识别地面平台的**黑色双圆环 + 十字**图案，
并由 `mission_node.py` 按第 1 题抛投或第 2 题动态起降飞这架飞机。

- 运行环境：Ubuntu 20.04 + ROS1 Noetic，机载 Orange Pi CM5（RK3588S）
- 相机：CAM-IM-202V，UVC 免驱，视频节点 `/dev/video20`，640×480
- 状态：离线图与真实相机均已验证，输出 `valid=True` 与归一化误差

## 目录

```
uav_vision/
├── CMakeLists.txt
├── package.xml
├── config/vision.yaml          # 检测参数（阈值、稳定帧、降落阈值）
├── launch/
│   ├── test_offline.launch     # 用自带测试图跑，不接相机
│   ├── test_camera.launch      # usb_cam 驱动方案（可选）
│   └── test_realcamera.launch  # 免驱动，直接读 /dev/video20（推荐）
├── images/test_pattern.png     # 赛题同款测试图
├── scripts/
│   ├── camera_publisher.py     # 读相机 → 发布 /camera/image_raw
│   ├── vision_node.py          # 核心检测：阈值+连通域 → 误差/降落建议
│   ├── image_publisher.py      # 离线测试图发布
│   ├── info_logger.py          # 把结果打印到终端（单串口调试用）
│   └── ground_station.py       # 地面站显示（需图形界面）
└── doc/
    ├── VISION_FLIGHT_INTERFACE.md  # 视觉—飞控接口约定（对接必读）
    └── USB_DEPLOY_GUIDE.md         # 香橙派部署步骤（串口/U盘）
```

## 快速开始

```bash
cd ~/catkin_ws && catkin_make && source devel/setup.bash
roslaunch uav_vision test_realcamera.launch
```

终端持续输出：

```
[RESULT] valid=True center=(320.1, 240.2) r=141.0 error=(0.001, -0.002) stable=15 landing=False
```

其中 `error=(ex, ey)` 是归一化位置误差（−1~1），交给飞控。

## 关键话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 任务 → 视觉 | `/mission/state` | `std_msgs/String`（IDLE/SEARCH/FOLLOW/DROP/LAND） |
| 视觉 → 飞控 | `/vision/target_error` | `geometry_msgs/PointStamped`（x=ex, y=ey, z=置信度） |
| 视觉 → 飞控 | `/vision/landing_recommendation` | `std_msgs/Bool` |

> 完整接口、符号约定、降落触发条件见 `doc/VISION_FLIGHT_INTERFACE.md`。

## 注意

- 检测脚本依赖 `cv2` 与 `cv_bridge`，且 `import cv2` 必须在 `from cv_bridge import ...` **之前**。
- `/mission/state` 由本机的 `vision_servo` 发布。只开 `vision_node`、不开发布者时，状态保持 `IDLE`，降落建议不会变成 true。
- 脚本需可执行权限：`chmod +x scripts/*.py`。

## 接到这架飞机

`mission_node.py` 跑两道赛题。它订阅 `/Odom_high_freq`、`/vision/target_info` 和小车的 `/car/telemetry`，发布 `/position_cmd`。

飞机先停在 H 点，机头朝场地东边，再开本程序。定位稳定后记下这个位置。小车发车（或 `rostopic pub -1 /mission/start std_msgs/Empty "{}"`）后，第 1 题会起飞到 1.50 m、原地悬停 3 秒，再去伴飞、抛投，然后回到 H。第 2 题不悬停那 3 秒，找到车后下降到车台上停 5 秒，再起飞回 H。

车台降落只改高度指令，不发 `px4ctrl` 的自动降落。自动降落只在最后回到 H、高度已经很低时使用，避免在车上上锁。

下视画面上方对着机头。像素按 `config/mission.yaml` 里的视场角或标定内参换成米。

开飞顺序：`start_sensor.sh`、`start_mapping.sh`、`start_run_ctrl.sh`，遥控器 5 通道在自动悬停、6 通道在指令模式、摇杆回中，然后 `start_vision.sh`。第 2 题加参数 `2`。地面站另开 `start_gs.sh`。不要同时开 `start_planner.sh` 或 `start_takeoff.sh`。

小车串口写在 `mission.yaml` 的 `car_port`，也可以用环境变量 `UAV_CAR_PORT`。抛投舵机把 `pwm_chip` 从 -1 改成实际的 pwmchip 编号后才会动作。
