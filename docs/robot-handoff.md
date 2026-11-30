# Robot handoff

## Connect and operate

WebSocket: `ws://192.168.31.47:8765`, subprotocol `foxglove.websocket.v1`, read-only capability `connectionGraph`. Only `/livox/lidar`, `/livox/imu` and the exact project topic allowlist are exposed. Factory `/tf` and `/tf_static` were removed. Raw cloud can be viewed in frame `lidar`; project products use `walker_map`.

```bash
cd /mnt/walker-slam
bash scripts/status.sh
bash scripts/start.sh bridge    # bridge only, independent of sensor availability
bash scripts/start.sh           # preflight then coordinated estimator/map startup
bash scripts/reset.sh           # clears estimator + accumulated cloud/grid together
bash scripts/save.sh            # save exact most recently published map snapshot
bash scripts/stop.sh            # only recorded project-owned process groups
```

After an input outage or a planned new map, keep the rig still, run `bash scripts/reset.sh`, then:

```bash
source scripts/env.sh
python3 scripts/verify_live.py
python3 scripts/verify_bridge.py /walker_slam/cloud_registered /walker_slam/cloud_map /walker_slam/grid_map /walker_slam/odom /walker_slam/tf /walker_slam/tf_static
python3 scripts/verify_save.py
```

`verify_live.py` requires a15-second sustained sample, finite poses/clouds, correct frames/grid, fresh acquisition timestamps, meaningful full-window rates and no project publisher on factory topics. A repeated old map must fail. Only after this passes should the controller mark the stationary state ready for the user-operated small gantry motion test. This task never commands motion. Gantry/straps are moving self structures and can contaminate returns; this test does not represent walking vibration.

`status.sh` reports supervisor PIDs. Exact PID+Linux start time+random process token are required before signaling the created process group. New estimator startup resets an existing mapper, while repeated startup of a healthy stack is idempotent. Input time regression >0.5s or a forward gap >1s requires full reset. No auto-restart loop silently joins old and new coordinate systems.

## Interfaces and limits

| Topic | Meaning |
|---|---|
| /walker_slam/lidar_filtered | Exact packed subset before estimation; front180 plus0.35m, or quoted off mode for original valid input |
| /walker_slam/filter_diagnostics | Filter mode, counts, processing time and input age |
| `/walker_slam/cloud_registered` | All retained valid points from the configured software filter, deskewed; target input10Hz, frame walker_map |
| `/walker_slam/cloud_map` | Accumulated display voxels, target2Hz, transient-local |
| `/walker_slam/odom`, `/walker_slam/path` | IMU pose and capped trajectory; path about1Hz |
| `/walker_slam/grid_map` | Cropped OccupancyGrid,0.05m resolution, origin in each message, target2Hz, transient-local; internal grid remains800×800 |
| `/walker_slam/tf`, `/walker_slam/tf_static` | walker_map→walker_imu and walker_imu→walker_lidar |
| `/walker_slam/diagnostics` | Last input age, integration time, map size, pairing drops and assumptions |

Algorithm voxels0.15m and display voxels0.05m are independent. Mapping integrates exactly stamp-matched cloud/odom through a bounded queue separately from2Hz snapshot publication. Queue capacity8, pending cloud/pose caches20 each; overload and stale pairs can be discarded. Diagnostics count cache/overload drops but do not distinguish every duplicate or late input, so they are not exact total-loss statistics (deferred Minor review issue). Sensor callbacks may also drop input under CPU load, so integration is measured, not assumed to be lossless. Limits:200k display voxels,2000 path poses,20cloud/4000IMU input backlog,60m local algorithm cube,1million active algorithm points before fail-closed reset. Display voxel eviction removes least recently updated entries. Point values use a bounded contiguous float32 store; snapshot order is unspecified and snapshots own their bytes. The internal grid remains a fixed40m square and stops adding out-of-bounds cells. Published/saved grid rectangles omit only wholly unknown border rows/columns; their size and world origin can change, so consumers must use each message/map YAML metadata. Occupied evidence persists until reset; this is static mapping without dynamic obstacle decay or loop closure.

## Reproduce and review

```bash
cd /mnt/walker-slam
bash scripts/setup_deps.sh     # local apt download/extract + legacy bridge build
bash scripts/build.sh          # pinned FAST-LIO patch + native colcon overlay
bash scripts/test.sh           # real parser/gravity and Python regression tests
```
