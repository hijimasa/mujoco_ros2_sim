# mujoco_ros2_sim
[English](README.md) | 日本語

![ros2_control で走るロボットと LiDAR・カメラ、センサにだけ見える形状、磁気ガイドセンサ、ビル街の GNSS、サーボモデル](doc/overview.gif)

[MuJoCo](https://github.com/google-deepmind/mujoco) を ROS 2（Humble）につなぐシミュレータ。ノード `mujoco_sim_node` が、
[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) のサービスで世界とロボット（URDF）を出し入れし、
関節指令・関節状態・真値・`/clock`・センサを ROS のトピックで出す。

トピック・サービス・URDF の拡張（`<simulation>`・`<collision_material>`・`<servo_model>`）は
[Unity_ROS2_Robot_Simulator](https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator) と同じなので、あちら用に書いたロボットの記述・
launch・テストがほぼそのまま使える。

ロボットを出して動かしてみるワークスペースは [MuJoCo_ROS2_sample](https://github.com/hijimasa/MuJoCo_ROS2_sample)（上の動画はそのデモ）。

## パッケージ

| パッケージ | 中身 |
|---|---|
| [mujoco_ros2_sim](mujoco_ros2_sim/) | メタパッケージ。`colcon build --packages-up-to mujoco_ros2_sim` でノードと拡張が全部ビルドされる |
| [mujoco_ros2_sim_core](mujoco_ros2_sim_core/) | ノード `mujoco_sim_node`: MuJoCo、URDF の変換、メッシュ（凸分解）、ワールド、シミュレーション制御のサービス、関節・真値、推力と車体速度での駆動、拡張の仕組み。**資料の本体はここの README** |
| [mujoco_ros2_sim_sensors](mujoco_ros2_sim_sensors/) | 拡張 `sensors`: LiDAR、IMU、接触センサ、カメラ（色・深度・RGB-D・魚眼・全周）、GNSS 受信機（マルチパス）、磁気ガイドセンサ |
| [mujoco_ros2_sim_gui](mujoco_ros2_sim_gui/) | 拡張 `gui`: シミュレーションを見る窓（頼んだときだけ開く） |
| [mujoco_ros2_sim_tests](mujoco_ros2_sim_tests/) | 動いているノードを通した自動テスト（`colcon test`） |

## ビルドと起動

ROS 2 Humble のワークスペースの `src` に、このリポジトリと
[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces)（2.1.0）・
[simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils) を置いて:

```bash
sudo apt install libegl-dev libjpeg-dev ros-humble-gps-msgs ros-humble-nmea-msgs   # カメラ、GNSS のトピック（無くてもビルドは通る）
colcon build --packages-up-to mujoco_ros2_sim        # --symlink-install は使わない
source install/setup.bash
ros2 launch mujoco_ros2_sim_core mujoco_sim.launch.py          # 窓が要るなら gui:=true
```

初回のビルドは MuJoCo 4.2.0 の配布物、V-HACD 4.1.0 のヘッダ、GLFW 3.4 のソースを取りに行く。ロボットは `/spawn_entity` で出す。

拡張は pluginlib でノードに読み込まれる（基底は `mujoco_ros2_sim_core` の `mujoco_sim::Extension`）。
`mujoco_ros2_sim_core` のヘッダを変えたら、拡張のパッケージも全部ビルドし直す。

## ライセンス

Apache License 2.0（[LICENSE](LICENSE)）。ほかのプロジェクトから移したものと、ビルド時に取りに行くものは [NOTICE](NOTICE) に書いてある。
