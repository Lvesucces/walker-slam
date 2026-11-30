# Walker live mapping implementation plan
Goal: first working FAST-LIO2 + online grid + read-only Foxglove bridge + local Lichtblick view.
Spec: docs/live-mapping-design.md

- [x] Task 2: Install bridge locally, scripts/env.sh and reversible bridge lifecycle. Verify real raw ROS messages via WebSocket from Mac, restricted capabilities and whitelisted topics.
- [x] Task 3: Pin/build FAST-LIO2, adapt point timing/IMU/extrinsics, isolate output frames/topics. Test conversions before code; verify live initialization and stable output.
- [x] Task 4: Online accumulated cloud and 2D occupancy grid. Test wall/free/unknown/self-mask cases and reset behavior; validate actual live output and saved correspondence.
- [x] Task 5: Mac connection config, reversible start/open shortcuts, 3D/2D/trajectory layout. Keep localhost:8080 and existing official build. Verify through UI and protocol.
- [x] Task 6: Integration/limitations report, bounded sensor capture, final independent review. Fix material findings, keep runtime usable and document stop commands.

Shared interfaces: Tasks2–5 use exact /walker_slam topic contract and walker_map frame from spec.
Review focus: epoch timestamp precision; IMU unit double conversion; TF absolute remap; unknown cells mislabeled free; process stop affecting vendor programs; no-live-data false success.
