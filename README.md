# CuoiKiHRI — Social Navigation cho TurtleBot 4

TurtleBot 4 đi xuyên qua người, trong mô phỏng Gazebo Classic và trên robot thật. Điều hướng bằng
Nav2 MPPI, kết hợp social costmap và các critic tính đến người. Người được phát hiện chỉ bằng
LiDAR (leg tracker). Cùng một bộ plugin và cấu hình Nav2 dùng cho cả hai môi trường.

Môi trường: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11 (mô phỏng), TurtleBot 4 Standard (robot thật).

## Cấu trúc

```
src/
  common/                    dùng chung cho mô phỏng và robot thật
    social_nav_msgs          message/service: Agents, People, ...
    social_force_model       thư viện header Social Force Model
    social_nav_plugins       plugin Nav2: SocialLayer, DynamicHuman / SocialSpeed / CrossBehind critic
    people_tracker           leg tracker LiDAR (/people) và adapter ground truth
    social_nav_bringup       cấu hình Nav2 (nav2_turtlebot4.yaml) và layout RViz
  simulation/
    human_agents             người mô phỏng: scenario, Behavior Tree + Social Force
    human_gazebo             plugin Gazebo cho người, world generator, model người
    social_nav_levels        5 level: world, map, scenario, behavior tree, tool sinh level
    tb4_classic_description  URDF TurtleBot 4 cho Gazebo Classic
    social_nav_sim           launch mô phỏng, ghi kết quả, marker người
  real_robot/
    social_nav_real          phía PC cho robot thật: AMCL/SLAM, leg tracker, Nav2, RViz,
                             kiểm tra kết nối, map đã quét (maps/)
robot/hri/                   code chạy trên Raspberry Pi của robot (không build trên PC)
scripts/
  build.bash  env.bash  prepare_deps.py
  sim/        run.bash  benchmark.py
  real/       env.bash  run.bash  run_baseline.bash  check.bash  save_map.bash  teleop.bash
```

## Cài đặt và build (PC)

```bash
cd ~/CuoiKiHRI
sudo apt install ros-humble-navigation2 ros-humble-gazebo-ros-pkgs ros-humble-slam-toolbox  # nếu chưa có
python3 scripts/prepare_deps.py     # tải dependency còn thiếu vào .deps/ (không cần sudo)
bash scripts/build.bash
```

## Tính social trong điều hướng

| Thành phần | Hành vi |
|---|---|
| `leg_tracker` | Tìm chân người trong scan, theo dõi vị trí + vận tốc (`/people`); điểm của người được tách khỏi scan (`scan_filtered`) |
| `SocialLayer` | Vùng Gauss bất đối xứng theo hướng đi (dài phía trước), quét theo vị trí dự đoán 3 s tới; lõi cấm quanh người |
| `DynamicHumanCritic` | Phạt quỹ đạo MPPI đi qua vùng của người tại cùng thời điểm |
| `SocialSpeedCritic` | Giảm tốc khi tiến gần người |
| `CrossBehindCritic` | Chấm điểm theo thứ tự băng qua đường người: đi sau người hoặc chờ thì không phạt, cắt ngay trước mặt người thì phạt nặng; băng qua khi người còn xa (> 2 m) không phạt |
| Global planner dự đoán | Global costmap có dải quỹ đạo 3 s tới của mỗi người (vòng tròn nếu người đứng yên); NavFn lập lại đường 10 Hz nên vòng ra sau người cắt ngang và vòng qua người đứng chắn |

`social:=false` tắt toàn bộ phần social (baseline: MPPI gốc, người chỉ là vật cản LiDAR).

## Mô phỏng

```bash
bash scripts/sim/run.bash                     # level 1, mở Gazebo + RViz
bash scripts/sim/run.bash world:=level3       # level1 .. level5
```

Robot tự đi tới GOAL của level. Kết quả của mỗi lần chạy được ghi vào `.runtime/results/mission_*.json`.
Dừng bằng `Ctrl+C` hoặc đóng cửa sổ Gazebo.

| Level | Kịch bản |
|---|---|
| 1 | Phòng trống 6×6 m, 1 người đi cắt ngang |
| 2 | Hành lang 2.5 m, 1 người đi ngược chiều |
| 3 | Hành lang chữ L, 2 người (1 người xuất hiện sau góc khuất) |
| 4 | Phòng có bàn ghế, nhóm 3 người đứng và 2 người đi |
| 5 | Sảnh có cửa 1.6 m, 6 người |

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `social` | `true` | `false`: chỉ dùng MPPI gốc (baseline) |
| `people_source` | `leg_tracker` | `ground_truth`: lấy vị trí người trực tiếp từ simulator |
| `max_speed` | `0.5` | Tốc độ tối đa của robot [m/s]; các tham số khác giống robot thật (`social_nav_bringup/robot_profile.py`) |
| `humans_yield` | `false` | `true`: người cũng né robot |
| `gui` / `rviz` | `true` | Tắt cửa sổ Gazebo / RViz |
| `auto_start` | `true` | `false`: không tự gửi goal |

Ví dụ: `bash scripts/sim/run.bash world:=level5 social:=false gui:=false`

Benchmark (social và baseline, không mở GUI), kết quả trong `.runtime/results/benchmark_*.csv`:

```bash
source scripts/env.bash
python3 scripts/sim/benchmark.py --levels 1 2 3 --runs 3
```

Sinh lại level / URDF:

```bash
python3 src/simulation/social_nav_levels/tools/generate_levels.py      # sau khi sửa mô tả level
source scripts/env.bash && python3 src/simulation/tb4_classic_description/tools/make_turtlebot4_urdf.py
bash scripts/build.bash
```

## Robot thật

TurtleBot 4 `robot1`, Pi `10.11.101.38` (user `ubuntu`), ROS domain 0, Fast DDS discovery server
trên Pi (`:11811`). Đổi bằng biến môi trường `TB4_ROBOT_IP`, `TB4_NAMESPACE`, `TB4_ROS_DOMAIN_ID`.

```
Pi (robot/hri, service hri-robot)          PC (social_nav_real)
  Create 3, RPLIDAR, robot_state_publisher   /robot1/scan ─► leg_tracker ─► people, scan_filtered
  cmd_vel_mux: giới hạn tốc độ, E-stop,      /robot1/scan ─► AMCL (map) | slam_toolbox
    collision guard                          Nav2 MPPI + social critics ─► velocity_smoother
  /robot1/cmd_vel ◄── cmd_vel_mux ◄──────────── /robot1/cmd_vel_nav_smoothed
```

### Trên Pi (một lần)

Service `hri-robot` chạy bringup phần cứng khi boot. Cập nhật code từ `robot/hri` lên Pi:

```bash
bash robot/deploy.bash                      # copy + build trên Pi + restart hri-robot
```

Lần đầu trên Pi: `cd ~/hri && colcon build --symlink-install && bash scripts/robot_service.sh install`.

### Chạy (PC)

```bash
bash scripts/real/check.bash                # kết nối: scan/odom/TF/đồng hồ/đường vận tốc
bash scripts/real/run.bash                  # AMCL trên map "room" + leg tracker + Nav2 + RViz
```

Đặt robot ở gốc map (vị trí bắt đầu quét), chỉnh bằng **2D Pose Estimate** nếu lệch, rồi gửi
**2D Goal Pose** trong RViz. Luôn để sẵn teleop (`bash scripts/real/teleop.bash`, phím `e` = E-STOP).

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `localization` | `amcl` | `slam`: quét map mới; `odom`: không dùng map |
| `map` | `room` | tên map trong `social_nav_real/maps` hoặc đường dẫn `.yaml` |
| `initial_pose` | `0,0,0` | pose đầu của AMCL `x,y,yaw` |
| `social` | `true` | `false`: baseline |
| `max_speed` | `0.2` | tối đa 0.306 m/s |
| `social_scale` | `0.6` | kích thước vùng Gauss quanh người so với mô phỏng (1.0) |
| `social_lethal_radius` | `0.35` | lõi cấm quanh người [m] |
| `inflation_radius` / `cost_scaling_factor` | `0.35` / `6.0` | vùng an toàn quanh tường |
| `predictive_replan` | `true` | global planner tránh quỹ đạo dự đoán 3 s của người (lập đường vòng ra sau người cắt ngang, vòng qua người đứng chắn) |
| `replan_rate` | `10` | tần số lập lại đường toàn cục [Hz] (global costmap cập nhật cùng tần số) |
| `people` | `leg_tracker` | `none`: không leg tracker (Nav2 truyền thống, như `run_baseline.bash`) |

Tham số leg tracker cho LiDAR thật: `src/common/social_nav_bringup/config/leg_tracker.yaml`.

### So sánh với Nav2 truyền thống

```bash
bash scripts/real/run.bash                  # social: leg tracker + social layer + social critics
bash scripts/real/run_baseline.bash         # Nav2 truyền thống: không leg tracker, người = vật cản LiDAR
```

Hai chế độ dùng chung profile TurtleBot 4 (`robot_profile`), map, AMCL, MPPI, behavior tree và giới
hạn tốc độ; chỉ khác phần liên quan tới người. Chạy cùng goal và cùng kịch bản người đi để so sánh.
Các tham số `map`, `initial_pose`, `max_speed`, `inflation_radius`, `localization`, `rviz` truyền
giống nhau cho cả hai script. (`run.bash social:=false` cũng là MPPI thuần nhưng vẫn chạy leg tracker;
`run_baseline.bash` = `run.bash people:=none`.)

### Quét map mới

```bash
bash scripts/real/run.bash localization:=slam navigation:=false     # terminal 1
bash scripts/real/teleop.bash                                       # terminal 2: lái chậm, đi vòng kín
bash scripts/real/save_map.bash room2                               # terminal 3: lưu map
bash scripts/real/run.bash map:=room2                               # chạy trên map mới
```

### Ghi chú

- Xem graph: `source scripts/real/env.bash && rqt_graph`. Discovery qua Wi-Fi chậm, có thể mất
  10–20 s mới đủ node (`ros2 topic list --spin-time 15`).
- Nếu IP của Pi đổi, khởi động lại `hri-robot`; nếu không `tf_static` / `robot_description`
  không tới được PC.
- Trạng thái guard trên Pi: `ssh ubuntu@10.11.101.38 'journalctl -u hri-robot -f -o cat | grep state:'`.

Nguồn gốc mã kế thừa: xem [THIRD_PARTY.md](THIRD_PARTY.md).
