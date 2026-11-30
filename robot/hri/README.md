# hri — TurtleBot 4 thật: điều khiển, SLAM, định vị, Nav2

Workspace ROS 2 Humble cho **một** TurtleBot 4 (Standard/Lite), dựa trên cấu hình đã chạy
được trong [phuwcc/turtlebot4_ws](https://github.com/phuwcc/turtlebot4_ws) nhưng bỏ phần
MARCO/đa robot. Namespace lấy từ `ROBOT_NAMESPACE` (Pi này: `/robot1`).

| Package | Nội dung |
| --- | --- |
| `hri_bringup` | Launch + tham số: `robot.launch.py` (phần cứng trên Pi), `slam.launch.py`, `localization.launch.py`, `nav2.launch.py`, `rviz.launch.py` |
| `hri_control` | `cmd_vel_mux` (C++), `wheel_joint_states` (C++), `teleop_keyboard`, `estop`, `save_map`, `send_goal` |

## Luồng vận tốc (an toàn)

```
joy ─────────► cmd_vel_joy ───────────┐  (ưu tiên 1)
teleop_keyboard ► cmd_vel_teleop ──────┤  (ưu tiên 2)
Nav2 controller/behaviors ► cmd_vel_nav ► velocity_smoother ► cmd_vel_nav_smoothed ┘ (ưu tiên 3)
                                        │
                        cmd_vel_mux ─► /robot1/cmd_vel ─► create3_republisher ─► Create 3
                        (timeout 0.5 s, giới hạn 0.30 m/s · 1.9 rad/s, E-stop,
                         chặn va chạm theo LiDAR: chậm dần từ 0.45 m, dừng ở 0.10 m)
```

`cmd_vel_mux` là node **duy nhất** được publish `/<ns>/cmd_vel`. Mất Wi-Fi hoặc node
điều khiển chết → sau 0.5 s robot dừng. Khi không có lệnh, mux im lặng để không cản
các action dock/undock của Create 3. Trạng thái: `ros2 topic echo /robot1/cmd_vel_mux/active`.
Tham số trong `src/hri_bringup/config/cmd_vel_mux.yaml`.

## Build

```bash
cd ~/hri
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source scripts/env.sh                 # Pi. Trên PC: source scripts/env.sh <IP_PI> /robot1
```

PC cần: `ros-humble-rviz2 ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox
ros-humble-turtlebot4-description` (chỉ cần build `hri_bringup` và `hri_control`).

## 1. Phần cứng trên Pi

Chạy tay (để thử), sau khi dừng service cũ:

```bash
sudo systemctl stop tb4-hardware.service
ros2 launch hri_bringup robot.launch.py                 # camera:=true joy:=true power_saver:=true
```

Hoặc cài service tự chạy khi boot (tắt `tb4-hardware`/`turtlebot4`, có thể hoàn tác):

```bash
bash scripts/robot_service.sh install       # uninstall | status | logs | restart
```

> Service cũ `tb4-hardware` có node `remote_velocity_guard` liên tục publish 0 lên
> `/robot1/cmd_vel`. **Không chạy song song** hai bộ bringup.

## 2. Lái tay

```bash
ros2 run hri_control teleop_keyboard --ros-args -r __ns:=/robot1
# i/, tiến/lùi · j/l quay · u o m . chéo · k/Space dừng · q/z tăng/giảm tốc · e E-STOP
ros2 run hri_control estop on  --ros-args -r __ns:=/robot1     # off để nhả
```

## 3. SLAM (quét bản đồ)

```bash
ros2 launch hri_bringup slam.launch.py              # Terminal 1 (Pi hoặc PC)
ros2 run hri_control teleop_keyboard --ros-args -r __ns:=/robot1     # Terminal 2
ros2 launch hri_bringup rviz.launch.py namespace:=/robot1             # PC
```

Lái chậm, đi vòng khép kín để loop closure. Lưu bản đồ (yaml/pgm + pose graph):

```bash
ros2 run hri_control save_map ~/hri/maps/room --ros-args -r __ns:=/robot1
```

- `slam.launch.py nav2:=true` — vừa quét vừa gửi goal Nav2 (khám phá).
- `slam.launch.py map_file:=$HOME/hri/maps/room` — quét tiếp từ pose graph đã lưu (robot đặt ở dock).

## 4. Định vị + Nav2 trên bản đồ đã lưu

```bash
ros2 launch hri_bringup localization.launch.py map:=$HOME/hri/maps/room.yaml nav2:=true
```

Trên RViz: **2D Pose Estimate** đặt pose đầu → chờ AMCL hội tụ → **2D Goal Pose**.
Hoặc từ terminal (góc theo độ):

```bash
ros2 run hri_control send_goal 1.5 0.0 90 --init 0 0 0 --ros-args -r __ns:=/robot1
ros2 run hri_control send_goal 1.0 0.5 0 --slam --ros-args -r __ns:=/robot1   # khi đang SLAM
```

## Ghi chú

- Pi 4 chạy được phần cứng + SLAM + Nav2 cùng lúc nhưng load ~4.5/4 lõi. Nếu thấy
  trễ, chạy `slam`/`localization`/`nav2` trên PC (cùng discovery server, `scripts/env.sh <IP>`).
- `create3_republisher.yaml` bật thêm `hazard_detection`, `kidnap_status`, `stop_status`
  (va chạm/bị nhấc/bị dừng) để dùng cho ứng dụng HRI.
- Các tham số SLAM/AMCL/Nav2 lấy từ `turtlebot4_navigation` + profile nhẹ của repo gốc:
  `src/hri_bringup/config/{slam,localization,nav2}.yaml`.
- Khi Nav2 tắt bằng Ctrl+C, `smoother_server` có thể báo `exit code -11`: lỗi tắt máy đã
  biết của Nav2 Humble, không ảnh hưởng.
