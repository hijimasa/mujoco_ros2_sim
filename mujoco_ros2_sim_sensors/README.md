# mujoco_ros2_sim_sensors — mujoco_ros2_sim のセンサの拡張（`sensors`）

ロボットの URDF の `<sensor>` のうち、LiDAR（`lidar`）、IMU（`imu`）、接触センサ（`contact`）、カメラ
（`camera`・`depth_camera`・`rgbd_camera`・`wideanglecamera`・`panoramiccamera`）、GNSS 受信機（`gnss`・`gnss_sky_view`）、
磁気ガイドセンサ（`magnetic_guide`）。トピック名は Unity シミュレータと同じ。

本体は [mujoco_ros2_sim_core](../mujoco_ros2_sim_core/)（パッケージの構成と拡張の仕組みはそちらの README）。この拡張は、インストールしてあればノードが読み込む
（パラメータ `extensions`。既定は全部）。**カメラと接触センサの説明と確かめた結果は、いまは本体の README にある**（「カメラ」「魚眼カメラ」「全周カメラ」
「深度カメラと RGB-D カメラ」「接触センサ」と「確認できていること」）。GNSS と磁気ガイドはこの下。

LiDAR の光線が当たった点、GNSS の衛星ごとの信号の経路（`gnss_sky_view` のある受信機）、深度カメラ・RGB-D カメラの光線が当たった点、
カメラの画像は、ウィンドウ
（[mujoco_ros2_sim_gui](../mujoco_ros2_sim_gui/) のパネル）で出すように選ぶと絵に重ねて出る。選ばれていないあいだは何も余分に計算しない。

```bash
colcon build --packages-up-to mujoco_ros2_sim_sensors && colcon test --packages-select mujoco_ros2_sim_sensors
```

| 場所 | 中身 |
|---|---|
| [sensors.hpp](include/mujoco_ros2_sim_sensors/sensors.hpp)・`src/urdf.cpp` | センサの設定と URDF の読み取り、MuJoCo のモデルに足す要素（カメラ、IMU の site） |
| `src/camera_renderer.hpp`・`.cpp` | 画面なしの描画（EGL）、魚眼・全周の貼り直し、JPEG |
| `src/extension.cpp` | 拡張の本体: レイを撃つ、描く、接触を数える、トピックを出す。GNSS と磁気ガイドは下の `gnss_guide.cpp` に渡す |
| [gnss.hpp](include/mujoco_ros2_sim_sensors/gnss.hpp)・`src/gnss.cpp` | GNSS 受信機のモデル（MuJoCo も ROS も知らない） |
| [magnetic_guide.hpp](include/mujoco_ros2_sim_sensors/magnetic_guide.hpp)・`src/magnetic_guide.cpp` | 磁気ガイドセンサのモデル（同上） |
| [gnss_guide_urdf.hpp](include/mujoco_ros2_sim_sensors/gnss_guide_urdf.hpp)・`src/gnss_guide_urdf.cpp` | URDF の読み取り（`<sensor>` の gnss・gnss_sky_view・magnetic_guide） |
| `src/gnss_guide.hpp`・`.cpp` | GNSS と磁気ガイドを MuJoCo のモデルに結びつける: レイを撃つ、トピックを出す |
| `test/test_gnss.cpp`・`test/test_magnetic_guide.cpp` | 単体テスト 16 件・10 件 |

パラメータ: `depth_ray_scale` `contact_sensor_window`

- カメラの絵には EGL（`libegl-dev`）、JPEG には libjpeg（`libjpeg-dev`）が要る。無ければ警告を出して、絵なし・生画像だけでビルドする。
- 絵を描いているものは、最初の 1 枚のときにログに出る（`the cameras' pictures are drawn by ...`）。WSL では画面なしの EGL でも Mesa の D3D12 経由で
  ホストの GPU が使われる（確認したマシンでは `D3D12 (AMD Radeon(TM) 890M Graphics)`）。`llvmpipe` と出たら CPU で描いている
  （`LIBGL_ALWAYS_SOFTWARE=1` でわざとそうできる）。球 1 個の世界では 1280×720・毎秒 60 枚がどちらでも実時間で出た。重い世界での差は測っていない。
- GNSS の `extended_fix`・`nmea` を出すには `gps_msgs`・`nmea_msgs` が要る（`sudo apt install ros-humble-gps-msgs ros-humble-nmea-msgs`）。
  無くてもビルドは通り、その 2 つのトピックだけが出ない（CMake とスポーン時に警告が出る）。
- 単体テストがあるのは GNSS と磁気ガイドだけ。ほかのセンサはノードを通して確かめている（[mujoco_ros2_sim_tests](../mujoco_ros2_sim_tests/)）。
- GNSS と磁気ガイドのモデルは UnitySensors（Apache-2.0）からの移植。出典と元の著作権表示は [NOTICE](NOTICE)。
- GNSS と磁気ガイドは「計算だけの部分」と「MuJoCo に結びつける部分」に分かれている。ほかのセンサはまだ 1 つのファイルにある。

## GNSS（`<sensor type="gnss">` と `<sensor type="gnss_sky_view">`）

Unity シミュレータの受信機モデルを C++ に移したもの
（`include/mujoco_ros2_sim_sensors/gnss.hpp`・`src/gnss.cpp`）。元は UnitySensors の `2547377`（シミュレータの `manifest.json` が指すコミット）の
`GnssConstellation`・`GnssReflection`・`GnssNlosBias`・`CarrierLockTracker`・`RtkQualityModel`・`GNSSSensor`・`GnssSkyViewSensor`・
`NmeaProtocol`・`GeoCoordinateConverter`。**モデルが 2 か所になった**ので、片方を変えたらもう片方も変える。

- アンテナのリンクから衛星ごとに光線を打ち（既定 24 個）、遮られた衛星には 1 回反射の経路を探す（上半球に 2.5° 間隔で 3301 本）。
  直達の衛星数と HDOP で解の上限（Fix / Float / 単独 / 測位なし）が決まり、衛星ごとの搬送波ロック（既定 8 秒）で Fix に届くかが決まる。
  誤差は 1 次ガウス・マルコフのバイアス＋白色＋反射による変位＋ wrong fix。数値・乱数を引く順序は元のまま。
- 乱数は .NET の `System.Random` を移してあるので、**同じ seed で Unity と同じ空になる**
  （seed 1・24 個・仰角マスク 15° で HDOP 0.54 / PDOP 1.10、方位 180° 未満を遮ると 12 個で 1.44 / 2.30。Unity での値と一致）。
- 同じリンクに `gnss_sky_view` が無ければ、位置をそのまま出す（Unity と同じ）。
- 測地変換は元と同じ式（原点まわりのガウス・クリューゲル、GRS80、縮尺 0.9999）。ロボット側で平面座標に戻すなら同じ原点にすること。
- 光線は LiDAR と同じものを見る（グループ 0）。自分のロボットの形状は除く。
- NMEA の時刻は壁時計の UTC（Unity と同じ）。測位なしのあいだは文を出さない。

| トピック | 型 | |
|---|---|---|
| `/<ロボット>/<リンク>/fix` | `sensor_msgs/NavSatFix` | 状態は GBAS_FIX（Fix と Float を区別できない）。等級は共分散に入る |
| `/<ロボット>/<リンク>/extended_fix` | `gps_msgs/GPSFix` | RTK Fix（19）/ Float（20）、衛星ごとの方位・仰角・SNR（直達 45、反射 32）、HDOP・PDOP |
| `/<ロボット>/<リンク>/nmea` | `nmea_msgs/Sentence` | GGA と RMC。NMEA を読むドライバにそのまま渡せる |

知っておくこと:

- **スポーンしてから 8 秒は RTK Float。** `start_converged` が効くのは衛星ごとのロックを数えないときの 1 本のタイマだけで、
  空を見ているときは全衛星のロックがゼロから始まる（元のコードも同じ）。その間の誤差は数十 cm になりうる。
- **面は裏からも光線を遮る**（Unity の光線は裏面を通す）。厚みのない板を裏から見るときだけ違いが出る。
- `/reset_simulation` で受信機の状態（ロック、バイアス）は戻らない。

### 確かめたこと

- **GNSS**:
  - 単体テスト 16 件（`System.Random` の既知の値、既知の DOP、垂直な壁の閉形式 2·d·cos²(仰角)、反射の符号と共通バイアス、
    ロック、等級の遷移、wrong fix、測地変換の往復、NMEA の書式とチェックサム）。
  - 街路（幅 10 m・高さ 40 m、`demo_gnss_sky.py` の URDF をそのまま MuJoCo に置く）の 5 地点で、Unity の記録と同じ値:
    x = 0 / 12 / 20 / 28 / 40 m で直達 20 / 7 / 5 / 7 / 20 個、反射 2 / 8 / 9 / 8 / 3 個、最大の過剰行路長 2.8 / 7.5 / 6.3 / 7.2 / 3.2 m、
    HDOP 0.61 / 1.94 / 5.43 / 1.84 / 0.62、解は x = 20 だけ Float、そこでの誤差は東 +0.02 m・北 +0.10 m。
  - ノードで（apt の `gps_msgs` 3.1.1・`nmea_msgs` 2.0.0。ソースからビルドした 4.1.0・2.1.0 でも同じ）: 5.00 Hz。開けた場所では 8.0 秒で Float → Fix（GGA の品質 5 → 4）、
    `NavSatFix` を戻して真値と比べた誤差は Fix で東 −0.029 m・北 +0.004 m（搬送波マルチパスの上限 4.8 cm 以内）。
    街路の x = 20 では Float のまま、直達 5・見える衛星 14・HDOP 5.43、誤差 東 +0.020 m・北 +0.097 m。チェックサムは全文が合う。
  - 実機のモデル（アンテナは車体の中心から 0.1 m）: `gnss_antenna_link` の 3 トピックが出る。直達 24 個・HDOP 0.54、8 秒で Fix、
    Fix のあいだの誤差はアンテナの取り付け位置（−0.1 m）を引いて ±1 cm。

## 磁気ガイドセンサ（`<sensor type="magnetic_guide">`）

磁気テープとセンサ専用の形状（`<collision_material>` の `<magnetic_tape>`・`<sensor_only/>`）は本体が読む。センサの説明も、いまは本体の README の
「磁気ガイドとセンサ専用の形状」にある。ここにあるのは、そのテープを読むセンサのモデル（`magnetic_guide.hpp`）と単体テスト 10 件。
