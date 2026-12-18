# underdog_ros

This repository has the source code for the Project-UNDERDOG robot. This code is designed to be run on our jetson nano. For more information about this project see our website.

## [Project Website](https://olincollege.github.io/pie-2026/project-underdog/)

## Setup

### Prerequisites
This project relies on the [Pixi](https://pixi.prefix.dev/) dependency manager Please install it if you haven't already:


> **Important:** If you have already installed ROS on your computer remove any `source /opt/ros/jazzy/setup.bash` lines from `~/.bashrc` before installing, they'll conflict with Pixi's environment management.

1. Install Pixi:
```bash
curl -fsSL https://pixi.sh/install.sh | bash
```

2. Add shell completion by appending the following line to `~/.bashrc`:

```bash
eval "$(pixi completion --shell bash)"
```


### Clone and build

On any Linux machine:

```bash
git clone git@github.com:Project-UNDERDOG/underdog_ros.git
cd underdog_ros
pixi run build
```

No dependencies besides Pixi should be required.

## Available tasks

| Command | What it does |
|---------|-------------|
| `pixi run build` | Build all packages with colcon |
| `pixi run ros-clean` | Delete `build/`, `install/`, `log/` |
| `pixi run underdog <node_name>` | Run a specific node |
| `pixi run test` | Run tests and print results |
| `pixi run teleop` | Start keyboard teleoperation (`teleop_twist_keyboard`) |
| `pixi run rviz` | Start RViz2 |
| `pixi run rqt` | Start RQt GUI |
| `pixi run ros2 <command>` | Run any ROS2 command, e.g. `pixi run ros2 topic list` |
| `pixi shell` | Start a shell with the ROS2 environment sourced, allowing you to run ROS2 commands directly |
