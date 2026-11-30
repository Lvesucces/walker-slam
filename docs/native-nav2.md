# 板端原生 Nav2 导航

网页选点与执行操作沿用现有入口。蓝线来自 Planner Server 的 Smac Hybrid-A*。Controller Server 使用 MPPI 在滚动局部代价图上跟踪蓝线，每次执行一小步。BT Navigator 在后台刷新全局路线；局部控制可以在一次全局重算期间沿仍可行的参考段工作。

## 地图和控制

建图和重定位继续提供原有基图和里程计。全局底图保留人工修订，局部障碍使用机器人附近的新鲜点云。持续出现的占据进入有独立过期时间的全局临时层，因此可以在前方走廊封闭时改选支路。原始地图文件保留原始内容。

项目命名空间为 `/walker_slam/navigation/native`。全局坐标为 `walker_prior_map`，局部图在连续里程计坐标 `walker_map` 中滚动。板端当前局部窗口为 12 × 12 m，预测为 30 × 0.1 s。规划初始目标频率为 1 Hz，控制目标频率为 10 Hz。

行人进入前方时，MPPI 按当前观测选择能通过足迹检查的轨迹。暂无可行速度时，执行端保持零速度，后续控制周期继续检查。全局临时障碍默认需同一栅格连续命中 3 帧，相邻命中最多间隔 0.35 s，最后确认后保留 15 s。堵住原通道的障碍可因此改变下一条蓝线。对于一直无路可走的目标，当前规划重试预算和位移进展检查均为 15 s，超过对应条件会结束本次目标。网页预览和执行服务各自显示其当前状态。

`goal` 记录网页目标，`plan` 只算蓝线，导航 RPC 的 `start` 生成可视预览。执行服务收到网页的实机开始请求并完成运控自检后，才签发与地图会话、目标和命令绑定的短时执行租约。租约改变时先撤销旧 action，再建立新的任务。控制周期绑定路径时间、实测输入时间和求解序号。网页绿线与送到步态接口的建议来自同一个控制周期。射线验证未开启时，网页的严格三维覆盖仍显示为未证实；前向二维可观测性只由实际回波支持。

## 项目内构建

在板上项目目录中运行，加载该板通常使用的网络代理。以下步骤只安装和编译项目内程序。

```sh
cd /mnt/walker-slam
python3 scripts/setup_native_nav2.py --production
bash scripts/build_native_nav2.sh
```

项目用 `deps/native-nav2/root` 加载锁定的 Humble arm64 依赖，用 `deps/native-nav2/install` 加载项目插件。网页发起**新导航会话**时读取 `config/navigation-backend`（`nav2` 或 `legacy`）。已经运行的导航或执行进程需要在正常停稳、结束原会话后加载新版本。在启动导航管理进程的环境中设置 `WALKER_NAV_BACKEND=legacy` 可走原预览后端。执行程序继续使用已有的受控步态接口。

## 隔离回放

在 `/mnt/walker-slam/.runtime/native-nav2-dev` 内准备相同源码、脚本和导航配置。`python3 scripts/setup_native_nav2.py` 安装回放依赖。使用 `source scripts/native_nav2_env.sh` 加载独立域，再用 colcon 在该目录构建并 source `install/local_setup.bash`。下面的两个测试使用合成点云、地图与里程计。

- 在域 87 运行 `WALKER_NATIVE_DOMAIN_ID=87 source scripts/native_nav2_env.sh`，然后重新加载 `install/local_setup.bash`。运行 `python3 scripts/verify_native_nav2_replay.py` 可验证直接规划、障碍等待恢复、封路绕行、全局动作延迟、取消和终点误差。加上 `--late-static-map --case reroute` 可单独验证规划器激活后才收到不同分辨率底图时的绕行。
- 在域 86 加载隔离环境和待测安装目录。将隔离目录的 `scripts`、`execution` 以及已安装的 walker_mapping、walker_localization Python 包加入 `PYTHONPATH`，设置 `WALKER_NAV_ROOT` 为隔离源码根目录，运行 `WALKER_NATIVE_REPLAY=1 python3 tests/test_native_nav2_board_replay.py`。它经网页使用的板端 RPC 验证规划、预览、执行会话绑定、点云中断后撤销速度、恢复观测后在同一目标上续行，以及暂停。

## 2026-11-30 板端验证

正式安装在隔离 ROS 域中完成 12 项 Nav2 合成场景回放。临时障碍出现后局部速度归零，移开后同一目标恢复。封住直通道后，Smac 生成 102 点的绕行蓝线，横向偏移 3.56 m，控制器随后跟踪了这条新路线。将一次全局刷新延迟 2.15 s 并使其失败期间，控制器沿可通行的旧路径给出了 21 次前进建议，最长间隔为 0.103 s。两个到点场景的位置误差分别为 0.194 m 和 0.188 m，朝向也在板端容差内。

全组报告位于板端 `.runtime/native-nav2-dev/checks/direct-production.json`，该轮将持续封堵的恢复预算缩短到 10 s。恢复板端默认 15 s 后再验证，规划器激活后才收到 0.10 m 底图也能绕行，持续封死时于 15.15 s 结束目标，详见同目录 `direct-production-late-map.json`。网页 RPC 回放见 `.runtime/native-nav2-dev/logs/rpc-final-installed.log`。上述数据来自板端运行的正式二进制与合成传感器输入，现场行人避让、步态响应和实测到点误差仍待走行验证。旧导航测试在原版和迁移版上均为 124/126，两项相同失败涉及旧 S 弯规划和标定报错文案。
