# walker-slam

Walker 双足机器人 Jetson 端 **建图、自动重定位、原生 Nav2 单终点导航与运控补偿适配层** 源码仓库（ROS 2 Humble）。

## 核心架构

仓库只保留当前实机验证通过的一套主线流水线：

1. **实时建图（Mapping）**
   - `FAST_LIO`（配合 `patches/fastlio-walker.patch`）+ `src/walker_mapping/` + `src/walker_core/` + `src/livox_ros_driver2/`（Livox 消息定义）。
   - 点云过滤、里程计配对、实时二维占据栅格与三维点云地图落盘。
2. **自动重定位（Relocalization）**
   - `src/walker_localization/`（C++ 配准器 + Python 生命周期节点）。
   - 基于已保存地图自动全局/局部重定位，持续发布 `walker_prior_map -> walker_map` 修正变换；配准子进程以 `nice -n 15` 与 `OMP_NUM_THREADS=1` 运行，避免抢占 FAST-LIO 与 Nav2 控制周期。
3. **原生 Nav2 起点到终点导航（Native Nav2）**
   - `src/walker_navigation/`：隔离命名空间 `/walker_slam/navigation/native` 下的 `planner_server`、`controller_server`、`bt_navigator`、`lifecycle_manager`。
   - **全局规划**：`walker_navigation::GoalAnchoredSmac`（`diff_drive` 模式下使用 `SmacPlanner2D` + 切线朝向引导，起/终点已在位置圈内时直接规划原地对准路径；亦兼容 `forward_arc` Dubins 模式），所有路线必须通过全外廓硬碰撞扫描 `core::sweep`。
   - **局部控制**：`walker_navigation::ForwardController`（原生 `DiffDrive` MPPI + `GoalAngleCritic` / `PathAngleCritic` / `TwirlingCritic` + 确定性纯追踪/原地转向兜底），每周期 10 Hz 输出经硬碰撞与实时观测校验的控制提案。
   - **实时障碍观测**：`walker_navigation::EvidenceLayer` + `nav2_observations.py`，结合静态基准图与实时点云并做地面高度/机身倾角门禁。
4. **执行监控与双足补偿适配层（Execution & Adapters）**
   - `execution/`（`execution_service.py`、`navigation_execution.py`、`motion_worker.py`、`manual_motion.py`）。
   - **单终点一次性监控**：每次导航任务创建独立 `Trial`，校验 `profile_hash`、感知新鲜度、位姿连续性与终点位置+朝向容差；达标或异常时立即撤销租约、零速稳步切回 `STAND` 并确认 `stop_confirmed`。
   - **20 Hz 腰部 IMU 偏航闭环（`YawRateTracker` + `NotchFilter`）**：订阅运动板 `/imu`（`RELIABLE` QoS + 启动等待重试），起步静止标定陀螺零偏，经 `1.22 Hz` 二阶陷波器滤除双足迈步晃动与一阶低通后做参考滞后 PI 闭环（`Kp=0.40, Ki=0.70, tau_ref=0.25 s`），自动抵消机身单边跑偏与转向死区；IMU 超时无缝退回限幅直通。
   - **双足步态与运动学适配**：跳过 `0 < vx < 0.14 m/s` 步态死区（低位移转向切为纯原地转向 `[0.0, wz]`，前进起步抬升至有效巡航速度），加减速斜坡、参考点坐标换算与 `WALK -> STAND` 半步缓冲防踉跄。

## 关键默认参数（`config/navigation.json`）

| 项目 | 参数值 | 说明 |
|---|---|---|
| 外廓与安全裕度 | `0.75 m` 圆形外廓 + `0.10 m` 裕度 | 32 边形凸包，不自动放宽 |
| 运动模型 | `diff_drive` | 支持前向弧线与原地转向，严禁倒车 |
| 最小转弯半径 | `0.75 m` | 与 `0.25 / 0.35 = 0.714 m` 物理半径匹配 |
| 速度上限 | `vx <= 0.25 m/s`，`|wz| <= 0.35 rad/s` | 加速度 `0.25 m/s²`，角加速度 `0.80 rad/s²` |
| 终点到达容差 | 位置 `0.20 m`，朝向 `0.50 rad (28.65°)` | 位置与朝向同时满足后停稳 |
| 局部观测窗口 | `12.0 m`，体素分辨率 `0.10 m` | `obstacle_min_height = 0.10 m` |

## 目录结构

```text
walker-slam/
├── config/                    # 雷达滤波、FAST-LIO、建图、重定位、Nav2 与依赖锁文件
├── docs/                      # 导航指南、重定位指南、Jetson 执行与上游补丁说明
├── execution/                 # Jetson 执行守护进程、单终点监督与双足运动/偏航补偿适配层
├── patches/                   # FAST-LIO 适配补丁
├── scripts/                   # 依赖安装、编译、启停与导航/定位控制脚本
├── src/
│   ├── livox_ros_driver2/     # Livox CustomMsg / CustomPoint 消息定义
│   ├── walker_core/           # 公共点云/重力/光线追踪 C++ 核心库
│   ├── walker_mapping/        # 实时建图与前向点云滤波节点
│   ├── walker_localization/   # 自动重定位节点与 C++ 点云配准器
│   └── walker_navigation/     # 原生 Nav2 插件（C++）与导航桥接节点（Python）
└── tests/                     # 建图、重定位、Nav2 栈、观测与执行补偿单元测试
```

## 环境搭建与编译（Jetson arm64 / ROS 2 Humble）

默认部署根目录为 `/mnt/walker-slam`：

```bash
# 1. 下载并安装本地隔离依赖（不修改系统全局 apt 包）
bash scripts/setup_deps.sh
python3 scripts/setup_navigation_deps.py
python3 scripts/setup_native_nav2.py

# 2. 编译基础 SLAM、建图与重定位
bash scripts/build.sh
bash scripts/build_localization.sh

# 3. 编译原生 Nav2 插件与 walker_navigation
bash scripts/build_native_nav2.sh
```

## 机器人启动与常用命令

> 下面所有启动命令均为**纯观察 / 待命**，不会发送任何行走指令；真机行走前务必确认机器人已站稳且运控端已切入开发者模式。

### 1. 建图（采集并保存新地图）

```bash
cd /mnt/walker-slam
bash scripts/start.sh      # 启动 FAST-LIO + 建图 + 点云滤波 + Foxglove Bridge (8765)
bash scripts/status.sh     # 查看建图与传感器状态
bash scripts/save.sh       # 保存当前地图快照到 data/maps/
bash scripts/stop.sh       # 停止建图
```

### 2. 重定位与原生 Nav2 执行底座（本仓库核心入口）

```bash
cd /mnt/walker-slam
source /opt/ros/humble/setup.bash
source install/setup.bash

# 1) 查看已保存地图列表与当前模式
python3 scripts/localization_control.py status

# 2) 按 map_id / map_fingerprint 启动自动重定位（同时拉起滤波、FAST-LIO 与 Foxglove Bridge）
python3 scripts/localization_control.py localize_start '{"map_id":"<MAP_ID>","map_fingerprint":"<FINGERPRINT>"}'

# 3) 确保 Jetson 运控执行守护进程在线（纯待命，不发运动指令）
python3 scripts/execution_client.py --ensure
```

- **原生 Nav2 单终点规划 / 预览**：由 `scripts/navigation_rpc.py` 与 `scripts/navigation_runtime.py` 驱动 `scripts/run_navigation.sh`（默认 `nav2` 后端），需先确保重定位状态 `.runtime/localization-status.json` 中 `valid == true`。
- **真机执行守护进程**：`scripts/run_execution.sh`（`execution/execution_service.py`），仅在显式授权且标定 `profile_hash`、站立检查与运控权限均通过后才发送速度指令。

### 3. 机载一体化启动与 HTTP API 检查（若板端部署了 `8090` 接口扩展）

> 若 Jetson 机载 `/mnt/walker-slam/scripts/` 部署了外部 `start_agent_nav.sh` / `agent_nav_api.py`（未纳入本核心仓库），开机后可按如下方式一键拉起整套服务并检查就绪状态：

```bash
# 在 Jetson (默认 LAN: 192.168.31.47) 一键拉起重定位 + Bridge (8765) + 执行服务 + HTTP API (8090)
bash /mnt/walker-slam/scripts/start_agent_nav.sh

# 检查 8090 API 是否就绪（LAN 或远程组网 IP 均可，本地有代理时加 --noproxy '*'）
curl --noproxy '*' http://<jetson-ip>:8090/api/nav/status

# 查看当前地图已配置的目标点
curl --noproxy '*' http://<jetson-ip>:8090/api/nav/points
```

- **就绪判定**：`/api/nav/status` 返回 `"ok": true`、`"localized": true`、`"can_start": true`、`"status": "idle"`。
- **导航调用与停止**：
  ```bash
  # 下发目标点（如 P1 / P2 / P3）
  curl --noproxy '*' -X POST http://<jetson-ip>:8090/api/nav/goal \
    -H "Content-Type: application/json" \
    -d '{"point_id":"P1"}'

  # 停止导航并确认 0 速站稳
  curl --noproxy '*' -X POST http://<jetson-ip>:8090/api/nav/stop
  ```
- **状态流转**：`idle（未导航）` → `navigating（导航中）` → `arrived（已到位，保持 3 秒）` → 自动回到 `idle`。

### 4. 上位机可视化端（配合配套 `lichtblick-web` 使用）

- 浏览器控制/状态请求通过本机 `http://localhost:8080` 经 SSH 转发至 Jetson；实时 3D 点云与轨迹由浏览器直连 Jetson `ws://<jetson-ip>:8765`（`foxglove_bridge`）。
```bash
# 建立 SSH 复用连接并打开定位可视化页面
python3 lichtblick-web/connect.py localization

# 若上位机长时间休眠后页面状态异常，手动重启本机 8080 网页服务
python3 lichtblick-web/manage.py restart
```

## 测试

```bash
# Jetson 完整测试（含 C++ 核心测试 + Python 单元测试）
bash scripts/test.sh

# 仅运行核心 Python 单元测试（不依赖 ROS 运行时）
PYTHONPATH=tests:src/walker_navigation:src/walker_localization:execution:scripts \
  python3 -m unittest \
    test_nav2_native_stack \
    test_native_nav2_session \
    test_navigation_execution \
    test_navigation_core \
    test_localization_worker
```

## 延伸文档

- [docs/native-nav2.md](docs/native-nav2.md)：原生 Nav2 架构与插件说明
- [docs/navigation-guide.md](docs/navigation-guide.md)：导航标定、外廓与运行检查指南
- [docs/automatic-relocalization-guide.md](docs/automatic-relocalization-guide.md)：自动重定位说明
- [docs/jetson-execution.md](docs/jetson-execution.md)：Jetson 执行守护进程与安全约束
- [docs/robot-handoff.md](docs/robot-handoff.md)：机器人交接与话题清单
- [docs/upstream-and-patches.md](docs/upstream-and-patches.md)：上游版本与补丁来源
