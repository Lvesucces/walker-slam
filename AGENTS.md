# Workspace rules
User-authorized independent native ROS2 mapping experiment. Read docs/live-mapping-design.md and docs/implementation-plan.md.
Write code/dependencies/build/cache/data only within /mnt/walker-slam; normal Codex own session state under existing ~/.codex is allowed. Existing sensor/SDK/ROS files may be read fully.
Never change vendor drivers, running SLAM, ROS/DDS config, system services, shell startup files or robot controls. Do not apt install/upgrade globally, sudo pip, start a second hardware driver, or use broad pkill. apt download + dpkg-deb extraction into deps is allowed.
No Docker/Podman. Use native colcon overlay. Explicitly isolate topics and TF frames.
User has authorized implementation, local reversible launches and bounded observations; continue autonomously through routine details. Record evidence/decisions in docs/progress.md. Do not claim dynamic quality from a stationary sample.
Keep credentials/session tokens/private robot data out of Git.
