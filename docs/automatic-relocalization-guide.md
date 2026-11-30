# Walker 自动重定位操作指南

更新：2026-11-08。已加入 Lichtblick 原生控制面板 1.1.1。雷达驱动、原始话题和已有前方 180° 过滤未改动；定位使用已保存地图，自动确定雷达的位置与朝向，不要求输入初始位姿。

## 先重新采一张地图

在 Mac 执行：

```bash
cd /Users/lvesucces/Desktop/walker/lichtblick-web
python3 connect.py compact
```

1. 保持吊架静止，点击“开始建图”，等待初始化完成。
2. 慢推吊架采集。尽量让前方雷达看到墙角、门框、柱子等不同结构；可以转向补齐覆盖。吊架或人进入前方扇区仍可能被扫到，现有过滤并不等于全身／全吊架模型过滤。
3. 停稳后点击“保存并结束”。记住本次保存时间和点数。地图仍保存在机器人 `/mnt/walker-slam/data/maps/`。

## 使用新地图定位

打开面板里的“定位视图”，或在 Mac 执行：

```bash
cd /Users/lvesucces/Desktop/walker/lichtblick-web
python3 connect.py localization
```

也可双击 `/Users/lvesucces/Desktop/walker/lichtblick-web/重定位.command`。

1. 将吊架推到刚才地图覆盖过的另一个位置，可改变朝向，然后停稳。
2. 工作模式选“旧地图定位”，在“参考地图”中选择刚才新采集的地图。选项显示时间和点数，鼠标悬停可查看完整 ID。
3. 点击“开始定位”，确认机器人和吊架已静止。
4. 等待“搜索位置与朝向 → 验证候选位置 → 已定位”。首次定位需要连续三个观测窗口通过确认，不能把“进程已启动”当成“已定位”。
5. 看到“已定位”后再慢推，观察当前扫描是否贴合旧地图、箭头朝向是否与雷达一致、轨迹是否连续。3D 和 2D 使用同一参考地图坐标。
6. 结束时点“停止定位”。旧地图不会被写回或覆盖。

“重新定位”只清除本轮定位锚定和轨迹段，重新寻找位置与朝向；健康的 FAST-LIO 不需要重新启动。切换另一张地图须先停止定位。建图和定位互斥：要重新采图，先停止定位，再打开“建图视图”。

## 状态如何理解

| 状态 | 含义与操作 |
| --- | --- |
| 等待传感器 | 还没有可用的新鲜点云和里程计，检查原采集程序是否正常 |
| 搜索位置与朝向 | 正在全局寻找匹配，不代表已经锚定 |
| 验证候选位置 | 候选尚需连续观测确认，先保持静止 |
| 已定位 | 当前定位通过检查，可开始慢速推架验证 |
| 定位降级 | 暂时仅用里程计推算，正在恢复旧地图校正；超过时限将撤销定位 |
| 定位丢失／定位错误 | 不应依赖当前位置显示；查看原因，恢复数据或重新定位 |

重复走廊、大片平面、覆盖范围之外、旧图重影或当前遮挡较多时，系统可能拒绝给出位置。可以在安全条件下手推吊架改变观察方向，再停稳等待；程序不会发运动指令。重叠比例和残差是匹配指标，不是定位成功概率或绝对精度保证。

朝向是**相对于所选地图**，不是地理北向。当前显示的定位点是雷达，不能直接当成脚底／底盘位置；这需要另行审定身体外参。

## 终端备用操作

机器人登录后只在当前子 shell 加载环境：

```bash
ssh jetson-proxy
export http_proxy=http://127.0.0.1:17890
export https_proxy=http://127.0.0.1:17890
cd /mnt/walker-slam
source scripts/env.sh
python3 scripts/localization_control.py status
```

状态中 `maps` 列出有效地图 ID 与指纹。若确需手动开始，用列表中的真实值替换下面占位内容：

```bash
python3 scripts/localization_control.py localize_start '{"map_id":"地图ID","map_fingerprint":"地图指纹"}'
python3 scripts/localization_control.py localize_reset
python3 scripts/localization_control.py localize_stop
```

不要直接单独重启定位中的 FAST-LIO 或过滤进程。需要整体停机时，既有 `bash scripts/stop.sh` 也会停止新增定位进程；它只管理本项目拥有的进程。
