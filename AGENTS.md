# Agent notes — svtrobo_4ws

## 目标平台

- 本项目在 **Linux 机器人板子**上编译与运行（例如用户机 `openarm`，**Ubuntu 22.04+**）。
- Windows / Cursor 本机 **不是** 运行环境。

## 禁止在本机编译

- **不要**在 Windows / Cursor 工作区执行 `colcon build`、`cmake --build`，或任何安装到 `install/` 的编译命令。
- 改完源码后：提醒用户把文件同步到板子，并在板端自行编译。
- 用户若明确说「不要在这里编译」，严格遵守，只改代码与给板端命令。

## 每次回答末尾必须给板端命令

涉及可运行改动时，回答结尾固定给出（按本次改动的包名替换）：

```bash
# 1) 同步代码到板子后
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select <相关包名>
source install/setup.bash

# 2) 运行（launch / ros2 run / python 等本次要用的命令）
```

## Linux 脚本换行

- `teleop/**/*.py`、`scripts/*.py` 等带 shebang 的文件必须是 **LF**。
- 已用 `.gitattributes` 强制 `*.py` / `*.sh` 为 LF。
- 板端若报 `python3\r: 没有那个文件或目录`，让用户在板子上 `sed -i 's/\r$//' <file>` 后再 build。
