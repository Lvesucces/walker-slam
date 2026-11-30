# Walker live mapping design — 2026-11-05

No container, no global package upgrades, no system Python pip installs, no vendor driver/SLAM/service modification. Use existing /opt/ros/humble + existing PCL/Eigen. Put added libraries in local deps prefixes. Do not change .bashrc or persistent DDS configuration. Do not move or delete existing mapping artifacts.
## Contract
Keep actual per-point relative times for deskew, line/tag/intensity fields, and original acquisition stamps. No synthetic rotational timing for Livox.
ROS_DOMAIN_ID=0, rmw_fastrtps_cpp, existing DDS profile at /home/nvidia/data/param/dds_profile.xml (UDP4, interfaces192.168.41.2 and127.0.0.1). Load locally without editing vendor file.
All new output topics under /walker_slam/: cloud_registered, cloud_map, odom, path, grid_map, tf, tf_static, diagnostics. New frame IDs walker_map, walker_imu, walker_lidar; explicitly remap upstream absolute topics and TF. Avoid new publishers on vendor /map, /tf, /tf_static, /livox/*.
Bridge binds current WiFi address192.168.31.47 TCP8765. Bridge only sensor inspection topics plus agreed output topics. No clientPublish/services/parameter-write capabilities; connectionGraph acceptable. Preserve transient-local delivery for grid/static transforms, avoid pointcloud backlog. No cloud remote-access service.
Raw pointcloud topic and bounded current scans available without mandatory display downsampling. Keep algorithm voxel controls distinct from viewer display.
Use hku-mars/FAST_LIO ROS2 branch commit cc3c9e8b1469b33b8072764d6db2348ed6dc597f as starting point; verify upstream availability before checkout. Local patches recorded, dependency revisions pinned.
2D grid is derived on robot using this algorithm's transforms, ground/height handling, self masking, free-space ray traversal and unknown-cell preservation; 0.05m initial resolution. Clearly label configurable assumptions. Cloud current rate follows10Hz source; grid target2Hz (measure). No assumed loop closure or guaranteed superiority to vendor.
Saving maps uses the same map/grid state shown live. Bounded data/history, reversible start/stop for project-owned processes only.
