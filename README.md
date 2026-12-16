# Leo Rover onboard code (NUC / Jetson)

Team 11's ROS 2 Jazzy code for the computer on the Leo Rover. The same code runs
on the **NUC** (x86) and the **Jetson Orin Nano** (ARM), both on Ubuntu 24.04.
Each machine builds its own copy. Run the navigation stack on **one of them at a
time**: two copies would both send motor commands.

| Folder | What is in it |
|---|---|
| [docs/](docs/) | General information: machine setup |
| [ros2_ws/src/leo_nav_test](ros2_ws/src/leo_nav_test) | Navigation tests: go to a pose, mapping, SLAM + Nav2 |
| [ros2_ws/src/leo_nav_test_rviz](ros2_ws/src/leo_nav_test_rviz) | RViz E-Stop panel (laptop only) |

## Start here

1. [docs/SETUP.md](docs/SETUP.md): install and configure a machine (once)
2. [leo_nav_test](ros2_ws/src/leo_nav_test/README.md): the navigation tests and their documents
3. [CONCERNS.md](ros2_ws/src/leo_nav_test/docs/CONCERNS.md): **read before driving the real rover**

## Update a machine

Stop any running test first.

```bash
cd ~/NUC-JETSON && git pull
cd ~/NUC-JETSON/ros2_ws && colcon build --symlink-install --packages-skip leo_nav_test_rviz
source install/setup.bash
```

## Adding code

Put your own packages in `ros2_ws/src/`, each with its own README and `docs/`. The
root `docs/` is only for information that applies to every package. Don't commit `build/`, `install/` or
`log/`, and install third-party packages as described in SETUP.md instead of
copying them in.
