# mujoco_ros2_sim_core — MuJoCo を ROS 2 につなぐノード（mujoco_ros2_sim の本体）

MuJoCo 4.2.0 を ROS 2（Humble）につなぐノード `mujoco_sim_node`。Unity シミュレータ
（[Unity_ROS2_Robot_Simulator](https://github.com/REACT-ROBOT/Unity_ROS2_Robot_Simulator)）と同じ ROS 2 のトピック・サービス
（`simulation_interfaces`）を出すので、あちら用に書いた URDF・launch・テストがほぼそのまま使える。

- MuJoCo 4.x の Python は 3.11 以上が要り、Humble の rclpy（3.10）と同じプロセスに入らないので、C のライブラリを C++ から使う。
- 動かしてみるサンプルは [MuJoCo_ROS2_sample](https://github.com/hijimasa/MuJoCo_ROS2_sample)。

## パッケージの構成

本体と、必要なものだけ入れる拡張に分かれている。拡張は別のパッケージで、インストールしてあればノードが起動時に読み込む。

| パッケージ | 中身 | 拡張の名前 |
|---|---|---|
| [mujoco_ros2_sim](../mujoco_ros2_sim/) | メタパッケージ（何もビルドしない）。`colcon build --packages-up-to mujoco_ros2_sim` で本体と拡張が全部入る | — |
| `mujoco_ros2_sim_core`（これ） | MuJoCo、URDF の変換、メッシュ、ワールド、シミュレーション制御のサービス、関節・真値、推力と車体速度での駆動、拡張の仕組み | — |
| [mujoco_ros2_sim_sensors](../mujoco_ros2_sim_sensors/) | LiDAR、IMU、接触センサ、カメラ（色・深度・RGB-D・魚眼・全周）、GNSS、磁気ガイド | `sensors` |
| [mujoco_ros2_sim_gui](../mujoco_ros2_sim_gui/) | 画面: 3D の表示、下端の 1 行の状態、少数のキー。頼んだときだけ開く（`gui:=true`） | `gui` |
| [mujoco_ros2_sim_tests](../mujoco_ros2_sim_tests/) | ノードを通した自動テスト（`colcon test` がノードを起動して、サービス・指令・センサ・移動ロボットを確かめる） | — |

- **読み込む拡張はパラメータ `extensions` で選ぶ。** 既定は `["all"]`（インストールしてあるもの全部）。
  `-p "extensions:=['sensors']"` で `sensors` だけ、`-p "extensions:=['']"` で無し。インストールしていない名前を書くと起動しない。
- 拡張を入れないときは、そのパッケージをビルドしなければよい（`colcon build --packages-select mujoco_ros2_sim_core mujoco_ros2_sim_sensors` など）。
  読み込んでいない拡張の URDF の要素は無視される（センサの種類は「対応していない」と警告が出る）。パラメータも現れない。
- 拡張どうしは依存しない。
- **空気力（翼面）と水（浮力・水の抵抗・波）は無い。**
  URDF の `<aerodynamics>`・`<aerodynamic_surface>`・`<buoyancy_material>`・`<hydrodynamics>` は読まれず、無視される。

### 拡張の作り方

[extension.hpp](include/mujoco_ros2_sim_core/extension.hpp) の `mujoco_sim::Extension` を継承し、pluginlib で出す。本体は次のときに呼ぶだけで、拡張の中身を知らない。

| 呼ばれるとき | 関数 | すること |
|---|---|---|
| 起動時に 1 回 | `configure` | パラメータの宣言。ノードとシミュレーションのロックを受け取る |
| URDF を変換する前 | `modelAdditions` | ロボットの MuJoCo のモデルに足したい要素（カメラ、IMU の site など）を渡す |
| URDF を読んだとき | `robotAdded` | URDF から自分の要素を読む。`sensorTypes` で自分の `<sensor type>` を名乗っておく |
| ロボットが消えたとき | `robotRemoved` | そのロボットの状態を捨てる |
| モデルを組み直したあと | `modelCompiled` | ボディなどの番号を引き直す |
| ステップの前 | `beforeStep` | `xfrc_applied` に力を足す |
| ステップの後 | `afterStep` | 測って出す |
| リセットのとき | `stateReset` | 時刻に依る状態を捨てる |

- パッケージ側は `find_package(mujoco_ros2_sim_core)` して `mujoco_sim::model` にリンクし、`pluginlib_export_plugin_description_file(mujoco_ros2_sim_core plugins.xml)` する
  （[mujoco_ros2_sim_sensors](../mujoco_ros2_sim_sensors/) が例）。
- 呼び出しのたびに渡る `Simulation` には、モデルとデータのほかに `overlay`（[overlay.hpp](include/mujoco_ros2_sim_core/overlay.hpp)）がある。
  センサが測ったものをウィンドウの絵に出すための受け渡し口で、拡張は「このセンサはこれを出せる」と申し出て（`offer`）、
  見る側が選んだもの（`wanted`）だけ、点と線をワールド座標で置く（`put`）。見る側が無ければ何も置かれない。
  **`Simulation` に項目が増えたので、別のリポジトリの拡張はこの版でビルドし直すこと。**
- 拡張は「計算だけの部分（MuJoCo も ROS も知らない。単体テストはここ）」と「拡張の本体（MuJoCo のモデルと結びつける薄い層）」に分ける（`sensors` の GNSS と磁気ガイドはそうなっている。ほかのセンサはまだ 1 つのファイル）。
- 推力と車体速度での駆動は拡張と同じ仕組みで書いてあるが、本体に入っていて、いつも有効（`src/drives_extension.cpp`。パラメータ `extensions` に依らない）。
- `configure` 以外はシミュレーションのロックを取った状態で呼ばれる。自分のスレッド（パラメータの変更、メッセージの受信）から状態に触るときは、受け取ったロックを取る。

## ビルドと起動

```bash
source /opt/ros/humble/setup.bash               # ワークスペースの src にこのリポジトリと simulation_interfaces・simulation_ros2_utils を置いて
colcon build --packages-up-to mujoco_ros2_sim   # 本体と拡張 2 つ。初回は MuJoCo 4.2.0 の配布物（約 10 MB）、V-HACD 4.1.0 のヘッダ、GLFW 3.4 のソース（画面用）を取りに行く（SHA256 固定）
source install/setup.bash
ros2 launch mujoco_ros2_sim_core mujoco_sim.launch.py
```

- 起動は `ros2 launch mujoco_ros2_sim_core mujoco_sim.launch.py`（`world:=<MJCF> start_paused:=true realtime_factor:=1.0 gui:=true`）。
  `mujoco_sim ready` は出ないので、`/get_simulation_state` に応答が返るのを待つ。起動して待つところまでやるスクリプトは
  [MuJoCo_ROS2_sample](https://github.com/hijimasa/MuJoCo_ROS2_sample) の `colcon_ws/scripts/run_mujoco_sim.sh`。

- ネットワークが無いときは、展開済みの MuJoCo を `--cmake-args -DMUJOCO_DIR=<dir>`、`VHACD.h` と `LICENSE` を置いた場所を `-DVHACD_DIR=<dir>` で渡す。
- 依存: `simulation_interfaces`・`simulation_extra_interfaces`（[simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils)）・`tinyxml2_vendor`・`pluginlib`。
  カメラの絵には EGL（`libegl-dev`）、JPEG には libjpeg（`libjpeg-dev`）が要る（拡張 `sensors` のビルド時。無ければ警告を出して絵なし・生画像だけになる）。
- テスト: `colcon test --packages-select mujoco_ros2_sim_core mujoco_ros2_sim_sensors mujoco_ros2_sim_gui mujoco_ros2_sim_tests && colcon test-result --all`
  （計算の部分の単体テストと、ノードを通したテスト（[mujoco_ros2_sim_tests](../mujoco_ros2_sim_tests/)。ノードを自分で起動する。約 40 秒））。

**止め方**: `kill -INT $(pgrep -x mujoco_sim_node)` のあと、`ps -eo pid,cmd | grep mujoco_sim_nod[e]` で消えたことを確かめる
（バックグラウンドで起動した `ros2 launch` に SIGINT を送っても、ノードが残ることがある）。

**Unity と同時に動かさない。** サービス名・トピック名が同じなので、スポーンがどちらに届くか分からず、`/clock` も混ざる。

## しくみ

- ワールド（MJCF、`worlds/flat.xml`）に、URDF から変換したロボットを足して 1 つのモデルにする。
  スポーン・削除のたびに作り直し、関節とアクチュエータの状態は名前で引き継ぐ。名前は `<ロボット名>/<URDF の名前>`。
- 物理は 1000 Hz（`implicitfast`、楕円の摩擦錐、`impratio=10`）。壁時計に合わせて進め、100 ms を超える遅れは取り戻さない。
- 可動関節のあるもの（ロボット）は、ほかのロボットとは衝突し、自分自身の形状どうしは衝突しない（車輪と車体が重なっていてよい）。
  ロボットごとに衝突のビットを 1 つ割り当てている（30 個。31 台目からはビットを共有し、同じビットのロボットどうしはすり抜ける）。
  `robot_collisions:=false` でロボットどうしも衝突させない。関節の無いもの（板・壁など）は床・ロボットと衝突する。
- 変換だけ試すとき: `ros2 run mujoco_ros2_sim_core urdf_to_mjcf [--one-hull] <world.xml> <robot.urdf | mesh.stl | mesh.obj> <名前> [x y z yaw [格子 m、0 でくさび]] > model.xml`
  （`--one-hull`: 衝突メッシュを分けない）

### URDF から読むもの

| URDF | MuJoCo |
|---|---|
| `<link>` の `<inertial>` | body の質量と慣性（リンクの軸へ回して `fullinertia`） |
| `<collision>` の sphere / box / cylinder / mesh | geom。mesh は下の「衝突メッシュの凸分解」 |
| `<visual>` の sphere / box / cylinder / mesh（`.stl`・`.obj`）と `<material>` の色 | カメラにだけ見える形状（下の「カメラ」）。衝突せず、LiDAR にも映らない |
| `<collision_material>` の摩擦 | geom の摩擦。`combine="minimum"` は `priority="1"`（MuJoCo の既定は大きいほう） |
| `<joint>` revolute / continuous / prismatic / fixed、`<dynamics>`、`<limit>` | hinge / slide、減衰、摩擦、範囲 |
| `<ros2_control>` の `command_interface` | velocity → 速度のドライブ（kv = 100。「Unity シミュレータとの違い」の「速度指令のドライブは…」の項）、position → `<position kp=20000 dampratio=1>`。`<limit effort>` の上限は × π/180（Unity の単位に合わせた）。effort だけの関節はトルク指令（下の「トルク指令と指令の途絶」） |
| velocity 指令の関節の `<drive stiffness="0" damping="0">` | 駆動しない（kv = 0。関節は自由に回り、指令は無視する）。Unity 用の URDF が受動輪をこう書く。ドライブを付けると、指令の来ない車輪が速度 0 を保つブレーキになる。`<drive>` が無い・減衰が 0 でない関節は上の行のまま |
| position 指令の関節の `<drive stiffness damping>` | 剛性が `position_kp`（20000）より小さければ、その剛性と減衰の柔らかいサーボ（書かれた値のまま N·m/rad、N·m·s/rad）。それ以上は上の行のまま |
| position 指令の関節の `<limit lower upper>` | 範囲の外の目標は範囲の端に丸める（MuJoCo の範囲は柔らかい拘束で、硬いサーボに範囲の外を目標にさせると押し越える。Unity の範囲は硬い） |
| 指令する関節の `<limit velocity>` | 関節の速さの上限（Unity は `maxJointVelocity` にする）。velocity 指令はこの値で頭打ち、position 指令の目標はこの速さで近づける（一気に引っ張ると、操舵を 90° 動かす指令 1 つで機体が ±0.5 m 暴れた）。`<servo_model>` と effort の関節には掛けない |
| `<servo_model joint="…">` | 摩擦とバックラッシのあるサーボ（下の「サーボモデル」） |
| `<ros2_control>` の hardware のパラメータ | 指令・状態・真値のトピック名、`command_timeout`（下の「トルク指令と指令の途絶」） |
| `<simulation><sensor>`（古い URDF は `<unity><sensor>`）の lidar / imu | `LaserScan`（`mj_multiRay`、自分の geom は除く、雑音は指定の σ の白色）、`Imu` |
| 同じく gnss / gnss_sky_view | GNSS 受信機（拡張 [sensors](../mujoco_ros2_sim_sensors/)） |
| 同じく magnetic_guide | 磁気ガイドセンサ（拡張 [sensors](../mujoco_ros2_sim_sensors/)。下の「磁気ガイドとセンサ専用の形状」） |
| `<collision_material>` の `<sensor_only/>`・`<magnetic_tape polarity="track\|marker"/>` | センサにだけ見える形状・磁気テープ（同上） |
| 同じく camera | カメラ（下の「カメラ」） |
| 同じく wideanglecamera | 魚眼カメラ（下の「魚眼カメラ」） |
| 同じく panoramiccamera | 全周カメラ（下の「全周カメラ」） |
| 同じく depth_camera・rgbd_camera | 深度カメラ・RGB-D カメラ（下の「深度カメラと RGB-D カメラ」） |
| 同じく contact | 接触センサ（下の「接触センサ」） |
| 同じく thruster | 推力（本体。下の「推力」） |
| 同じく body_twist_drive | 車体速度での駆動（本体。下の「車体速度での駆動」） |
| ルートリンクの名前が `world` | スポーンした場所に固定（Unity と同じ）。それ以外のルートは自由に動く |

### サーボモデル（`<servo_model>`）

安いサーボのギアの摩擦（Stribeck、固着）とバックラッシを関節ごとに入れる。Unity の `ServoJointModel`（あちらの `docs/Servo-Model-Guide-ja.md`）と
同じ式・同じ URDF の書き方で、単位は SI。実装は `include/mujoco_ros2_sim_core/servo.hpp`（MuJoCo も ROS も知らない計算）と、ノードの `driveServos()`。

```xml
<servo_model joint="arm_joint">            <!-- <robot> の直下。position か velocity で指令する関節 -->
  <motor inertia="2e-3" p_gain="20" d_gain="0.5" torque_limit="2.0"/>
  <friction static="0.12" dynamic="0.08" stribeck_velocity="0.1" viscous="0.005"/>
  <backlash width="0.0175" stiffness="20" damping="0.5"/>
</servo_model>
```

- 関節の横に**仮想の回転子**を持つ。回転子は PD（`p_gain`・`d_gain`、`torque_limit` で頭打ち）で指令を追い、Stribeck 摩擦を受け
  （速度ゼロ付近は Karnopp 法で固着）、**ガタのあるばね**（`d(Δ) = Δ − b·tanh(Δ/b)`、b はガタの半分）で関節を回す。
  `<motor>` に書かない値は、その関節の `<drive stiffness>`・`<drive damping>`・`<limit effort>` を書かれた数のまま使う（Unity と同じ）。
- 指令は `joint_command` の position と velocity の両方を使う。velocity 付きの指令は「次の指令までに position に着く」斜めの指令として追う
  （周期は `step_simulation_dt`、既定 0.02 秒）。
- 関節への力は MuJoCo のアクチュエータ（`<general>`、ばねと減衰はそのバイアス）で、減衰は陰的に積分される。
  `joint_states` の effort はこの伝達トルク。回転子は関節の可動端の 1° 手前で止まる。`/reset_simulation` で回転子は関節の位置・静止に戻る。
- **1 ms 刻みなので、伝達剛性の上限は Unity（50 Hz で K ≲ 50）よりずっと高い**: 目安は √(K·(1/Jm + 1/J_load))·Δt < 1。
- **Unity と変えた点が 1 つある。** Unity は「回転子はステップの終わり、関節はステップの始め」の位置でばねを評価する（暗黙的な xDrive が
  あとで補う）。MuJoCo でそのままやると、両者が一緒に動いた 1 ステップぶんばねが伸び、進む向きに K·ω·Δt のトルクが入って振れが育つ
  （K = 50、5 rad/s で 0.25 N·m。トルク上限 0.18 N·m の腕が回り続けた）。両方をステップの始めで評価し、回転子の積分中は関節の動きを見込む。
  0.1 ms 刻みの解と一致する。
- **パラメータ `servo_joint_side_scale`（既定 1）**: 関節が受けるばねと減衰の倍率。**Unity v1.6.0 の実行ファイルは 57.3（180/π）倍になっている**
  （下の「確認できていること」。`ServoJointModel` が「実行ファイルではドライブのゲインが π/180 倍で効く」前提で補償しているが、
  実測ではその縮小が起きていない）。式どおりなのは 1。Unity の実行ファイルの動きに合わせたいときだけ 57.29578 にする。

### トルク指令と指令の途絶（`effort`・`command_timeout`）

Unity の `JointStateSub` と同じ規則（あちらの README「関節の指令モード」）。

```xml
<ros2_control name="arm" type="system">
  <hardware>
    <param name="command_timeout">0.5</param>          <!-- 無ければ監視しない -->
  </hardware>
  <joint name="arm_joint">
    <command_interface name="effort"><param name="max">2.0</param></command_interface>
  </joint>
</ros2_control>
```

- **`effort` だけを宣言した関節はトルク指令**: ドライブを付けず（`<motor>`）、指令の `effort[]` をそのまま関節の一般化力にする（N·m、直動は N）。
  次の指令が来るまで保持し、`/reset_simulation` で 0 に戻る。`position[]`・`velocity[]` は見ない。`joint_states` の effort は掛けているトルク。
- 上限は `<limit effort>` と `command_interface` の `<param name="max">`（絶対値）の小さいほう。**どちらも書かれた値のまま N·m**
  （ドライブの上限のような × π/180 はしない。Unity も指令のトルクとそのまま比べている）。どちらも無ければ上限なし。
- `effort` と position / velocity を両方宣言した関節は、警告を出して position / velocity（先に書かれたほう）のドライブのまま。
  `effort` の関節の `<servo_model>` は警告を出して無視する。
- **`command_timeout`（秒、シミュレーション時刻）**: 指令トピックがその時間途絶えると、そのロボットの速度指令とトルク指令を 0 にする
  （実機のモータドライバがバスの沈黙で止まるのと同じ）。位置指令は保持し、サーボモデルは目標位置を保って目標速度だけ 0。
  発火は 1 回で警告を 1 行出し、次の指令で元に戻る。最初の指令が来るまでと `/reset_simulation` のあとは監視しない。
  0・負・無しなら最後の指令を持ち続ける。

### 衝突メッシュの凸分解（V-HACD）

MuJoCo はメッシュを凸包でしか衝突させない。URDF の `<collision>` のメッシュ（`.stl`・`.obj`）は、Unity の URDF インポータと同じく
V-HACD で凸の部品に分けてから渡す（Unity は V-HACD 2、こちらは 4.1。方法は同じだが、分け方は一致しない）。

- 既定は最大 64 個、ボクセル 10 万（Unity と同じ値）、1 個あたり最大 64 頂点。1 スレッドで動かすので、同じメッシュからは毎回同じ部品ができる。
- **分けても体積がほとんど減らないメッシュは分けない**（凸包の体積 ÷ 部品の体積の合計が `mesh_decomposition_min_ratio`、既定 1.5 以下）。
  V-HACD は穴のあいた車輪も上限まで割ってしまい、転がりが多角形になるため。そのときは今までどおりファイルそのものの凸包 1 個。
- **LiDAR には元のメッシュが見える。** MuJoCo の光線はメッシュの凸包ではなく三角形そのものに当たるので、分けたメッシュは
  「部品（衝突する、LiDAR には見えない）」と「元のメッシュ（見える、衝突しない）」の 2 組にしている。
- 分割は最初のスポーンで 1 メッシュ 2 秒ほど。その間もシミュレーションは進む。同じメッシュの 2 台目からは結果を使い回す（0.7 秒）。
- 止めるなら `mesh_decomposition:=false`。

確かめた例: 車体のメッシュは 64 個（凸包の体積の 36〜58 %）に分かれ、車輪・キャスタのメッシュは凸包 1 個のまま（分けても 80〜96 %）。

### メッシュファイル（STL / OBJ）を直接スポーンしたとき

`/spawn_entity` の uri が `.stl`・`.obj` なら、Unity と同じく**動かない物体**として置く（トピックは出さない）。

- **座標**は Unity と同じ: ファイルの (x, y, z) が物体の (z, x, y)。ファイルの y が上。
  （Unity のインポータが x を反転し、Unity→ROS の読み替えが (z, −x, y) なので、合わせるとこうなる。）
- **衝突形状**: Unity は三角形そのまま。MuJoCo はメッシュを凸包でしか衝突させないので、つながった部分ごとに分けて
  - 凸で、閉じているか底だけ開いている部分（ポッド、柱）→ 凸包 1 個（＝その形そのもの）
  - **地形** → ハイトフィールド 1 個。`mesh_hfield_cell`（既定 0.1 m）の格子点ごとに高さを取る。
    地形とみなすのは、三角形が `mesh_hfield_min_triangles`（既定 2000）枚以上で上を向き、60° より急な面と下向きの面が
    面積の 2 % 以下の部分（底が平らなブロックの、底面とそこから立つ側面は数えない）。壁のあるものはならない。
  - それ以外（L 字のブロック、物の立った床、壁のある敷地）→ **表面の三角形を、凸になる範囲でまとめた凸包**。
    隣の三角形を 1 枚ずつ足していき、「まとまりの頂点がどの面より外に出ない」あいだ同じまとまりにする。
    床の上に立つポッドは 1 個、床は 1 個になり、表面の位置は三角形そのまま。
    平らなまとまりの穴は、その上に立つ物の足もとなら埋める（埋めた所はその物の裏になる）。
  - まとめられない三角形（切り欠きのある平らな板、裏に別の部分があるまとまり＝コップの外側など）→ 1 枚ごとの薄いくさび
    （厚さ `mesh_shell_thickness`、既定 10 mm）。厚みは閉じた部分なら内側へ、開いた面なら裏側（下）へ付ける。
- LiDAR の光線も同じ形に当たる。**裏からも当たる**（Unity の LiDAR は三角形を裏からは見ない）。
  面を両向きで 2 回書いたファイル（`gen_pod_field.py` の `pods.obj`）は 1 回分として読む。
- 三角形の向き（表裏）は見ない。map_editor の OBJ は裏返しで、Unity も区別していないため。
- 読むのはバイナリ / ASCII の STL と、OBJ の `v`・`f`。`.dae`・`.fbx`・`.ply` はエラーを返す。名前が空ならファイル名（拡張子なし）。

知っておくこと:

- **凸の箱 1 個で作った部屋**（内側から見る閉じた箱）は、中身の詰まった箱と区別できず、中が埋まる。
  部屋は壁の集まりで作るか、天井を外す。
- **表裏の決まらない立った板**（開いていて、ほぼ垂直なものだけでできた部分）は両側に半分ずつ厚くなる（表面が 5 mm ずれる）。
- **ハイトフィールドは格子の間を MuJoCo が平面で結ぶ。** メッシュの段差は 1 格子幅の坂になり、足もとから外れた格子点
  （地形の外形が四角でないとき）は最低点の 1 m 下に置く。細かくするなら `mesh_hfield_cell` を小さくする
  （0.05 m で XML が 4 倍）。使わないなら `mesh_hfield_min_triangles:=0`。
- **くさびが多いと実時間に間に合わない。** 10 万枚で、27 秒分の計算に 37 秒かかった（ハイトフィールドなら 0.5〜1.7 秒）。
  スポーン・削除のたびのコンパイルも 3 秒ほどかかる。凸包にまとまる形ならこうはならない
  （ある敷地のメッシュは 9 万枚が凸包 136 個とくさび 400 枚）。
- **敷地のようなメッシュに V-HACD は向かない**（試した）。床・構造物・壁がひとつながりの 9 万枚のメッシュを 64 個に分けると床が中央値で 170 mm 高くなり、
  水平の光線 400 本のうち 111 本が無いはずの壁に当たった。細かく分けると平らな部品ができて MuJoCo が読めない。
  ハイトフィールド（2 cm 格子）は床は合うが、厚みのない壁が消える。
- ワールドの床（z = 0 の平面）はそのままある。地形のうち床より低いところは床の下になる（Unity の地面と同じ）。

### 磁気ガイドとセンサ専用の形状

Unity シミュレータの「センサ専用の形状」と磁気テープを MuJoCo で。URDF の `<collision_material>` に書く。
Unity シミュレータ用に作ったテープのコースや雑草の URDF はそのままスポーンできる。

- **`<light type="directional|point|spot" rgb="r g b" cutoff="度"/>`**（`<link>` の中）: そのリンクの位置にある光源。リンクの +x の向きに照らす
  （`point` は全方向で、離れるほど弱い。`spot` は軸から `cutoff` 度までの円錐、既定 30）。`rgb` は 0〜1、既定は白。影は落とさない。
  カメラの絵にも効く。ワールドに固定した 1 リンクの URDF にすれば、置ける照明になる（ウィンドウのパネルの Objects がそうしている）。
  MuJoCo の描画が一度に使う光源は 8 個まで（ワールドファイルの光源と `<headlight>` を含む）。
- **`<sensor_only/>`**（雑草など）: LiDAR には映り、何とも衝突しない。`value="false"` で打ち消せる。
- **`<magnetic_tape polarity="track|marker"/>`**: センサ専用で、磁気ガイドセンサが読む。
- **`<sensor type="magnetic_guide">`**: Unity のソルバ（UnitySensors `2547377` の `MagneticGuideSolver`・`MagneticGuideSensor`）を移したもの
  （拡張 `sensors` の `magnetic_guide.hpp`）。バーの素子（既定 160 mm 幅・1 mm ピッチで 161 個）ごとにリンクの −z へ光線を打ち、
  `max_height` 以内でいちばん近いものがテープで、`min_height` 以上離れていれば「テープ上」。手前に別の物があれば遮られる。
  位置は `pitch` の整数倍、+左。トピックは `/<ロボット>/<リンク>/magnetic_guide`（`simulation_extra_interfaces/MagneticGuide`）。
- 形状はグループで分けてある: 0 = ふつう、1 = センサ専用、2・4 = テープ（トラック・マーカ）、3 = 凸分解の部品（センサには見えない）。
  LiDAR と磁気ガイドは 0・1・2・4 を見る。GNSS は 0 だけ（`<hit_triggers>true` で 1・2・4 も）。

知っておくこと:

- **自分のロボットの形状は磁気ガイドの光線に当たらない**（Unity では当たり、テープを遮りうる）。
- 雑音は seed から決まる（Unity は毎回違う）。
- すべての形状がセンサ専用でルートが `world` でない URDF は、何にも支えられず床を抜けて落ちる（警告を出す。Unity も同じ）。

### 推力（`<sensor type="thruster">`）

リンクの決まった位置に、決まった向きの力を加える（プロペラ・スラスタの代わり）。Unity の `LinkThruster` と同じ。

```xml
<sensor name="fuselage_link" type="thruster" id="main">
  <origin xyz="1.4 0 0" rpy="0 0 0"/>   <!-- リンクの座標系での位置と向き -->
  <axis xyz="1 0 0"/>                   <!-- 力の向き（既定はリンクの +x） -->
  <max_force>160</max_force>            <!-- N（既定 100） -->
  <initial_throttle>0.0</initial_throttle>
  <command_topic>/fixedwing/thruster</command_topic>
</sensor>
```

- 力は **スロットル × `max_force`**。スロットルは `command_topic` の `std_msgs/Float32` で、−1〜1 に切る（負は逆向き）。
  最後に受けた値が続く（タイムアウトは無い）。`command_topic` が無ければ `initial_throttle` のまま。
- 力は `<origin xyz>` の点に、`<axis>` を `<origin rpy>` で回した向きにかかる（重心からずれていればトルクになる）。向きはリンクと一緒に回る。
- 1 つのリンクにいくつでも付けられる（`id` は見分けるための名前で、ログに出る）。0.01 N 以下の力は加えない（Unity と同じ）。
- トピック名は書かれたとおりに使う（ロボット名は付かない）。

知っておくこと:

- `<origin rpy>` は URDF のとおり（roll・pitch・yaw の順に固定軸まわり）に読む。Unity のコードは角度をそのまま Unity のオイラー角に渡していて、
  読むかぎり回転の向きが逆になる。`rpy` が 0 でない推力は Unity と向きが違うはず（Unity では確かめていない。使用例の固定翼機は `rpy` が 0）。

### 車体速度での駆動（`<sensor type="body_twist_drive">`）

車輪を持たない機体を、車体速度（`geometry_msgs/Twist`: x 前、y 左、z まわりの旋回）に力とトルクで追従させる。Unity の `BodyTwistDrive` と同じ制御則:
毎ステップ「指令 − いまの速度」を 1 ステップで詰める加速度を求め、最大加速度で頭打ちにして、機体全体の質量（ヨーは全体の慣性）を掛けて加える。
力は機体全体の重心に効かせる。動かすのは水平 2 方向とヨーだけで、上下と傾きは重力と接触に任せる。

- トピックは `<command_topic>`、無ければ `/<ロボット>/cmd_vel`。上限は `max_linear_velocity`（3.6）・`max_angular_velocity`（6.0）・
  `max_linear_acceleration`（4.0）・`max_angular_acceleration`（8.0）。
- 指令が `command_timeout`（0.5 秒、シミュレーション時間）途切れたら目標は 0。指令が一度も来ていなくても 0 に保つ（床の摩擦がほとんど無い機体が流れていかないように）。
- 力で追従させているので、押されれば動く（速度を書き込んでいるのではない）。

知っておくこと:

- 「1 ステップで詰める」の 1 ステップが 1 ms なので、上限に掛からないところでは Unity（20 ms）より速く指令に合う。上限に掛かるところ（加減速）は同じ。
- **床との摩擦が駆動の上限を超えると動かない。** 10 kg・摩擦 0.05・ヨーの上限 4 rad/s² × 0.2 kg m² = 0.8 N m のローバーは、
  止まったままの旋回だけができない（四隅の摩擦が約 1.2 N m）。走りながらなら曲がる。

### 出すもの

| | |
|---|---|
| トピック | `/clock`、ロボットごとに joint_states（50 Hz）・ground_truth（`PoseStamped`、50 Hz）・LiDAR・IMU・GNSS・磁気ガイド・カメラ。指令は `JointState` を受ける |
| サービス | `/spawn_entity` `/delete_entity` `/get_entities` `/get_entity_state` `/set_entity_state` `/apply_link_wrench` `/get_contact_events` `/set_simulation_state` `/get_simulation_state` `/reset_simulation` `/step_simulation` `/load_world` `/unload_world` `/spawn_entities` `/get_spawnables` `/get_entities_states` `/get_entity_info` `/set_entity_info` `/get_entity_bounds` `/get_named_poses` `/get_named_pose_bounds` `/get_simulator_features` `/get_current_world` `/get_available_worlds`（simulation_interfaces 2.1.0 の 22 個全部と、`simulation_extra_interfaces` の 2 個） |
| アクション | `/simulate_steps` |
| パラメータ | `world`（必須）`realtime_factor` `start_paused` `joint_states_rate` `ground_truth_rate` `clock_rate` `seed` `robot_collisions` `velocity_kv` `position_kp` `position_dampratio` `effort_scale` `mesh_decomposition` `mesh_decomposition_max_hulls` `mesh_decomposition_resolution` `mesh_decomposition_min_ratio` `mesh_shell_thickness` `mesh_friction` `mesh_hfield_cell` `mesh_hfield_min_triangles` `step_simulation_dt` `physics_rate` `solver_iterations` `ground` `lights` `servo_joint_side_scale` `simulation_resources` `depth_ray_scale` `contact_sensor_window` `extensions`。拡張のパラメータはそれぞれの README |

- **動作中に変えられるパラメータ**（`ros2 param set /mujoco_sim <名前> <値>`。ウィンドウのパネルの Settings も同じものを設定する）:
  | パラメータ | 既定 | |
  |---|---|---|
  | `realtime_factor` | 1.0 | 壁時計に対する速さの目標（0 より大きい数） |
  | `solver_iterations` | 0 | ソルバの反復の上限。0 はワールドファイルの値（`<option iterations>`、MuJoCo の既定は 100）。0〜1000 |
  | `ground` | `true` | `false` でワールド自身の平面（床）を無くす: 物は載らず、光線は当たらず、カメラに写らない。`/load_world` で読んだ物とスポーンした物は残る |
  | `lights` | `true` | `false` でワールドの光源を消す（カメラの絵が暗くなる。`<headlight>` の全体を照らす光は残る） |
  | `physics_rate` | 0 | 物理を 1 秒に何回進めるか（Hz）。0 はワールドファイルの `timestep`。それ以外は 10〜10000。変えるとモデルを組み直す（状態・時刻は保つ）。トピックの周期と実時間比は変わらない |
  - モデルを組み直しても（スポーン・削除）設定は保たれる。ほかのパラメータは起動時に読むだけ。
  - `physics_rate` を下げる（刻みを粗くする）と、接触が硬いモデルでは発散しやすくなる。ロボットのモータ制御など、物理の刻みを前提にした
    ものがあるときは、ワールドファイルの値のまま使う。
  - 床を無くしているあいだに落ちた物は、床を戻すと床の下から押し出されて飛ぶ。戻す前に `/reset_simulation`。

### カメラ（`<sensor type="camera">`）

リンクから見た絵を MuJoCo の描画（OpenGL）で作る。**画面は要らない**（EGL の、ディスプレイなしのコンテキストに描く）。

| トピック | 型 | |
|---|---|---|
| `/<ロボット>/<リンク>/image_raw` | `sensor_msgs/Image`（`rgb8`） | `<image><format>` が `raw`（既定）のとき |
| `/<ロボット>/<リンク>/image_raw/compressed` | `sensor_msgs/CompressedImage`（`jpeg`） | `<format>jpeg</format>` のとき。`<quality>`（既定 75） |
| `/<ロボット>/<リンク>/camera_info` | `sensor_msgs/CameraInfo` | 歪みなしのピンホール、画素は正方形 |

- **向き**: カメラはリンクの +x を向き、+z が上（Unity のカメラリンクと同じ）。絵の右はリンクの −y。
- **画角は Unity と同じ読み方**: URDF の `<horizontal_fov>`［rad］に 180 / 3.14 を掛けた値を、**縦**の画角［度］として使う
  （Unity の実装がそうなっている。1.0 rad なら縦 57.3°）。`camera_info` もその値から作る。
- **見えるもの**: `<visual>` の形状（色は `<material>`）、景観、直接スポーンしたメッシュ。`<visual>` の無いリンクは衝突形状が見える。
  凸分解の部品は見えない。`.dae` の visual は読めないので、そのリンクは衝突形状が見える（スポーン時に知らせる）。
- 空・日光・床の色はワールドファイルが決める（`worlds/flat.xml` に空と、どこでも同じ向きの日光を入れてある）。
  自分のワールドに無ければ、黒い空の下の暗い絵になる。
- `visuals:=false` で `<visual>` を読まない（カメラは衝突形状を見る）。
- ビルドに EGL（`libegl-dev`）と、JPEG には libjpeg（`libjpeg-dev`）が要る。無ければ警告を出して、絵なし・生画像だけでビルドする。
  実行時に EGL のコンテキストが作れないマシンでは、エラーを 1 回出して絵は出ない（ほかは動く）。

知っておくこと:

- **絵の見た目は Unity と同じではない**（光・材質・空が別物。**影は無い**: MuJoCo の影は床に黒い点のノイズを出すので `flat.xml` で切ってある）。形と位置は合う。画像認識の検証に使うなら、その差を見込むこと。
- 色の絵は `<clip>` を見ない（Unity も見ていない）。
- 描画はシミュレーションと同じスレッドで行う。640 × 480 で 1 枚 18 ms ほど（ソフトウェア描画）。その間は物理が待ち、あとで追いつく。
- メモリが増える（LiDAR 2 台とカメラ 1 台の移動ロボットで 510 MB。カメラなしのときは 40〜160 MB）。

### 魚眼カメラ（`<sensor type="wideanglecamera">`）

`/<ロボット>/<リンク>/fisheye_image_raw`（`sensor_msgs/Image`、`rgb8`）と `/<ロボット>/<リンク>/fisheye_camera_info`。

- **レンズは等距離射影**（絵の中心からの距離が、カメラの軸からの角度に比例する）。視野角の端が絵の端にくる（横も縦も。絵が正方形でなければ楕円になる）。
  視野角の外は黒。Unity の `FisheyeCameraSensor` の既定（Equidistant）と同じ式。
- **視野角は `horizontal_fov`**（rad、× 180 / 3.14 で度に。10〜360°）。3.14 で 180°。
- 読む要素: `update_rate`、`horizontal_fov`、`image/width`・`height`。生画像だけ（JPEG は出さない。Unity も同じ）。
- `CameraInfo` は `distortion_model` が `equidistant`、係数 `d` は 0 が 4 つ、`fx = 幅 / 視野角[rad]`、`fy = 高さ / 視野角[rad]`、`cx`・`cy` は絵の中心。
  画素は `u = cx + fx·θ·cosφ`、`v = cy − fy·θ·sinφ`（θ は軸からの角度、φ は右から上へ回る向き）。
- 作り方は Unity と同じ: カメラのまわりの立方体の面（90° ずつ）を描いて、魚眼の絵に貼り直す。要る面だけ描く（180° なら 5 面、250° を超えると 6 面）。
  面の大きさは絵の中心で魚眼の絵と同じ細かさになるように決め、上限は 1024（Unity の立方体と同じ）。
  MuJoCo 4.2 の魚眼の射影（`projection="fisheye"`）は、このノードが使う OpenGL の描画では無視されるので使っていない。
- 見えるもの・向き・光は「カメラ」と同じ。

Unity と違うところ・知っておくこと:

- **Unity では視野角が 210° 固定**（`horizontal_fov` は魚眼の式に渡っていない）。ここでは `horizontal_fov` を視野角にした。
  また Unity のコードは、実行時に付けた魚眼カメラに描画用のマテリアルを渡しておらず（シェーダも Samples~ にあるだけ）、
  ビルドしたシミュレータで絵が出ていたかは確かめられていない。**Unity の絵との突き合わせはしていない**。
- Unity の `CameraInfo` はピンホールとして作られていて魚眼の絵と合わない。ここでは絵に合う等距離射影を入れた。
- UCM・EUCM・DS・KB4・OCAM の各モデル（Unity のインスペクタで選ぶもの。URDF からは選べない）は無い。
- 1 枚ごとに面を 5〜6 回描く。ソフトウェア描画でも 2160 × 2160（1024 × 1024 の面を 5 つ）・10 Hz でも実時間についていく。

### 全周カメラ（`<sensor type="panoramiccamera">`）

`/<ロボット>/<リンク>/panoramic_image_raw`（**`sensor_msgs/CompressedImage`、JPEG**。名前は image_raw だが Unity と同じく圧縮画像）と
`/<ロボット>/<リンク>/panoramic_camera_info`。

- **正距円筒図法**: 横は 1 周 360°、縦は真上から真下までの 180° を、どちらも角度に等間隔で並べる（Unity の `PanoramicCameraSensor` のシェーダと同じ式）。
  **絵の中央がカメラの正面**（リンクの +x）、左端と右端が真後ろ、中央より左がカメラの左（リンクの +y）。上の行が上。
- 読む要素: `update_rate`、`image/width`・`height`、`image/quality`（JPEG の品質、既定 75）。`horizontal_fov` は絵に効かない（Unity も同じ）。
  幅は高さの 2 倍にすると縦横の角度あたりの画素数がそろう。
- `CameraInfo` は `distortion_model` を `equirectangular`、`fx = 幅 / 2π`、`fy = 高さ / π`（1 rad あたりの画素数）、`cx`・`cy` は絵の中心にしてある。
  画素は `u = cx + fx·(右向きの方位角)`、`v = cy − fy·(仰角)`。この名前のモデルは ROS の標準には無いので、使う側で読むこと。
- 作り方は魚眼カメラと同じ（立方体の 6 面を描いて貼り直す）。面の大きさは `max(幅 / π, 2 × 高さ / π)`、上限 1024。
- libjpeg なしでビルドしたときは、同じトピックに生画像（`sensor_msgs/Image`）を出して警告する。

Unity と違うところ:

- Unity はカメラの向きをオイラー角から自前の行列で掛け直していて、傾いたカメラでは向きが合わないはずの式になっている。ここでは**絵をカメラのリンクに固定**した
  （カメラが傾けば絵も傾く）。
- 魚眼カメラと同じく、Unity のコードは実行時に付けたカメラに描画用のマテリアルを渡していない。**Unity の絵との突き合わせはしていない**。
- Unity の `CameraInfo` はピンホールとして作られていて絵と合わない。

### 深度カメラと RGB-D カメラ（`<sensor type="depth_camera">`・`<sensor type="rgbd_camera">`）

Unity と同じく、**深度は描画ではなくレイで測る**（EGL が無くても出る）。見えるのは衝突形状で、`<visual>` は映らない。

| | depth_camera | rgbd_camera |
|---|---|---|
| 深度（`sensor_msgs/Image`、`32FC1`、メートル） | `/<ロボット>/<リンク>/depth_image_raw` | `/<ロボット>/<リンク>/depth/image_raw` |
| 深度の `CameraInfo` | `/<ロボット>/<リンク>/depth_camera_info` | `/<ロボット>/<リンク>/depth/camera_info` |
| 色（`rgb8`。「カメラ」と同じ絵） | — | `/<ロボット>/<リンク>/color/image_raw`、`/color/camera_info` |

- 読む要素: `update_rate`、`horizontal_fov`、`image/width`・`height`（「カメラ」と同じ扱い）、`clip/far`（既定 100 m。レイの届く長さ）。
  `clip/near`（既定 0.05）は読むだけで使わない。
- **値はカメラの軸に沿った距離**（レイの長さではない）。何にも当たらない画素・`clip/far` より遠い画素は `clip/far` の値（Unity と同じ。NaN や 0 ではない）。
- レイが見るのは LiDAR と同じもの（固い形状・センサ専用の形状・磁気テープ）。**自分のロボットの形状は映らない**。
- レイは絵の半分の解像度で撃ち、各画素は自分が入る粗い画素の値をとる（Unity の既定と同じ）。
  パラメータ `depth_ray_scale`（既定 0.5、0.05〜1.0）で変えられる。1.0 なら画素ごとに 1 本。
- RGB-D の色と深度は同じ時刻・同じ `CameraInfo`（同じピンホール）。

Unity と違うところ:

- レイは粗い画素の**中心**を通す。Unity は絵の端から端までに等間隔で並べるので、絵の端で `CameraInfo` のピンホールから粗い画素 1 つぶんずれる。
  こちらは `CameraInfo` に合わせた（点群にしたとき色とずれないように）。
- Unity の深度のガウスノイズ（既定 0）は無い。`16UC1` は出さない。

### 接触センサ（`<sensor type="contact">`）

バンパーや的の板のように、**そのリンク自身の衝突形状**に何かが触れたことを出す（Unity の `ContactSensor` と同じ 3 つ）。

| トピック | 型 | 中身 |
|---|---|---|
| `/<ロボット>/<リンク>/contact_count` | `std_msgs/Int32` | 触れ始めた回数の累計。差をとって使う |
| `/<ロボット>/<リンク>/contact` | `std_msgs/Bool` | いま触れているか、前の 1 通のあとに触れたことがあれば真（短い接触も 1 通は真になる） |
| `/<ロボット>/<リンク>/contact/wrench` | `geometry_msgs/WrenchStamped` | 触れているものから**リンクが受ける**力と、リンク原点まわりのトルク。リンクの座標系 |

- 読む要素: `update_rate`（既定 10 Hz）、`publish_state`（既定 true。false で `contact` を出さない）、`publish_wrench`（既定 true。false で `contact/wrench` を出さない）。
- 相手は**ほかのエンティティと世界（床・風景）だけ**。同じロボットのほかのリンクとの接触は数えない（`/get_contact_events` と同じ）。
  子リンクの形状は含まない（固定ジョイントの子でも別）。
- 回数は相手ごと（相手のエンティティのリンクごと、世界のものは形状ごと）に、触れ始めで 1。置かれたままのものは 1 回のまま。
- **20 ms の窓**（パラメータ `contact_sensor_window`、既定 0.02 秒＝Unity の物理 1 フレーム）:
  MuJoCo は 1 ms 刻みで、硬い接触は 1〜2 ステップ離れてはまた触れることがある。Unity の物理は 20 ms 刻みでそれが見えないので、
  ここでも **20 ms 続けて離れていたら接触の終わり**とし、**力は直近の 20 ms の平均**にしている。
  窓なしだと、壁に押し付けている間に回数が 58 まで増えた（窓ありで 2）。

知っておくこと:

- 力の向き（リンクが受ける側）とトルクの基準点は Unity の `ContactSensor` の式に合わせたが、Unity の `Collision.impulse` の符号は当て方で変わることがあり、
  Unity の値との突き合わせはしていない。
- 勢いよく当たって 20 ms より長く跳ね返ると、1 回の衝突が 2 回に数えられる（下の検証の台車がそう）。Unity で同じ場面が何回になるかは確かめていない。

### `/get_entity_state` と `/set_entity_state`

- **get**: エンティティのルートの姿勢・速度・加速度（world 座標系）。
- **set**: `set_pose`・`set_twist` で選んだものをその場で書き換える。関節はそのまま。どちらも立てなければ何もせず OK を返す（Unity と同じ）。
  長さが 1 でないクォータニオンは `INVALID_POSE`（101）、無い名前は `RESULT_NOT_FOUND`、`set_acceleration` は無視して OK（メッセージに書く）。
- **固定物（メッシュファイル、`world` ルートの URDF）も動かせる。** 置き場所はモデルの一部なので、動かしたあとのスポーン・削除でも保たれる。
  速度は持てず、ゼロ以外を与えると `RESULT_OPERATION_FAILED`。

Unity との違い:

- 加速度はその瞬間の値（MuJoCo の計算値から重力を引いたもの）。Unity は速度の差分。接触した瞬間などは大きな値になる。
- `/reset_simulation` で、動く物はスポーンした姿勢に戻るが、動かした固定物は動かした先に残る。
- 要求の `header.frame_id` は見ない（world として扱う。Unity も同じ）。

### `/apply_link_wrench` と `/get_contact_events`（`simulation_extra_interfaces`）

- **apply_link_wrench**: リンクの重心に、world 座標系の力とトルクを `duration` シミュレーション秒のあいだ毎ステップ加える。
  `link` が空ならルートのリンク。同じリンクにもう一度呼ぶと足される。`/reset_simulation` で全部消える。
  world に固定されたリンク（メッシュファイル、`world` ルートの URDF）は押せず `RESULT_NOT_FOUND`（Unity と同じ返し方）。
- **get_contact_events**: エンティティのリンクが何に触れたかを（エンティティ、リンク、相手）ごとにまとめた記録。
  `count` は触れ始めた回数、`max_impulse` は 1 ステップの力積の最大。相手は別のエンティティの名前、床は `Plane`（Unity の床の名前。
  呼ぶ側がこの名前で除く）、ワールドファイルのほかの形状はその名前。`clear`、`/reset_simulation`、そのエンティティの削除で消える。
  センサ専用の形状は記録に出ない（衝突しないので）。

Unity との違い:

- **`duration` 0 は「1 ステップ」で、こちらの 1 ステップは 1 ms**（Unity は物理の 1 フレーム）。同じ力でも力積が違うので、力積を決めたいときは `duration` を与える。
- **`max_impulse` は 1 ms あたり。** ぶつかった瞬間の値は Unity と同じ桁になる（硬い接触は 1 ステップで終わる）が、
  置いてあるだけの物は「重さ × 1 ms」（5 kg で 0.049 N s）で、Unity の 1 フレームぶんより小さい。
- メッシュファイルのエンティティも記録を持つ（Unity では相手としてだけ出る）。同じエンティティのリンクどうしは記録しない（同じ）。

### `/load_world`・`/unload_world`・`/step_simulation`

- **load_world**: Unity のシーン JSON（`.json`）か SDF ワールド（`.sdf`・`.world`）の景観を、ノードのワールドファイル（床）の上に置く。
  `file://` の URI か、文字列（`<` で始まれば SDF）。Unity と同じく、いたエンティティは全部消え、時刻は 0 に戻り、止まった状態になる。
  解釈は `include/mujoco_ros2_sim_core/scene.hpp`（Unity の `ObjectSpawner`・`SdfWorldImporter`・`WaypointMover` に合わせた）。
  - シーン JSON: `Cube`・`Sphere`・`Cylinder`・`Capsule`・`Plane`・`Mesh`（`.stl`・`.obj`。分け方は直接スポーンと同じ）。Unity 座標で書かれたものを
    ROS 座標へ読み替える（位置 (x, y, z) → (z, −x, y)）。`color`（r g b a）があれば、その色になる（メッシュは除く）。
    `Directional Light`・`Point Light`・`Spot Light` は光源になる（色は `color`、無ければ白。向きは物の +x = Unity の前方。影は落とさない）。`"isActive": true` の無い物は置かない（Unity の既定が false）。
  - SDF: `<model>`（box・cylinder・sphere・plane・mesh。形状は `<visual>`、無ければ `<collision>`）、`<include>`（ワールドの隣・その `models/`・
    `GZ_SIM_RESOURCE_PATH`・`GAZEBO_MODEL_PATH` から探す。ネットワークからは取らない）、`<actor>`（`<trajectory>` で動く）。
  - **動く障害物**（JSON の `motion`、SDF の actor）は MuJoCo の mocap ボディ。経路どおりに動き、道にある物を押し、自分は押し返されない。
  - 結果のコードは Unity と同じ: 読めない資産があれば `MISSING_ASSETS`（104。景観は読める分だけ載る）、
    `ignore_missing_or_unsupported_assets` で OK。未対応の要素は `fail_on_unsupported_element` のときだけ 106。何を飛ばしたかは `error_message` に並ぶ。
  - 景観はエンティティではない（`/get_entities` に出ない）。接触の記録の相手としては `Cube_0`・`Mesh_1` のような Unity と同じ名前で出る。
- **unload_world**: 景観もエンティティも消す。状態は `STATE_NO_WORLD` になり、世界を読み直すまで再生もステップもできない
  （`/set_simulation_state` は 103、ステップとスポーンとリセットは 3）。
- **step_simulation**: 一時停止中に `steps` 回だけ進める（計算できる速さで。応答は終わってから返る）。
  **1 回は `step_simulation_dt`（既定 0.02 秒＝Unity の物理 1 フレーム）ぶん**で、MuJoCo の 20 ステップにあたる。
  MuJoCo の 1 ステップずつ進めたいときは `step_simulation_dt:=0.001`。再生中は 4、世界が無ければ 3、10 万回を超える要求は 4。

Unity との違い:

- Unity の `Quad`、SDF の `<heightmap>`・`<polyline>`、`.dae` のメッシュは置けない（メッセージに出る）。
- 円柱・カプセルを横に不均等に拡大したものは丸にする。
- 動く障害物は、位置を毎ステップ置き直しているだけで速度を持たない。押された物の動きは Unity と同じにはならない。

### サービスの応答の送り直し

rclcpp は応答を 1 回だけ送り、クライアントの応答の受け口がまだこのノードに知られていないと捨てる
（`failed to send response to <サービス> (timeout): client will not receive response`）。サービスが見えた瞬間に呼ぶクライアント
（`spawn_entity` のように 1 回の呼び出しごとに 1 プロセスのもの）はこれに当たることがあり、待ち時間を決めていなければ待ち続ける。
そこで、このノードのサービスは応答を自分で送り（`serve()`）、送れなかったものは取っておいて 50 ms ごとに最長 10 秒送り直す。
アクション（`/simulate_steps`）は対象外。

- 確かめ方: `/get_simulation_state` を 1 回ごとに別プロセスで呼ぶ。直す前は 150 回中 3 回が捨てられ、直したあとは 300 回 × 3 で 0 回
  （取っておいた応答は 0.08 秒ほどで届く）。
- 直らないもの: 同じ呼び方の 1 % ほどで、**要求がノードに届くのが** 6〜30 秒遅れる（クライアントは要求を書いたが、ノードがそのクライアントをまだ発見していない）。
  ノードは届いた時点ですぐ応える。この PC（WSL のミラーモード）の DDS の発見の遅さによるもので、1 つのクライアントから続けて呼べば起きない。
- `--ros-args --log-level mujoco_sim:=debug`で、要求の到着と、応答を取っておいた・送り直したことが出る。

### そのほかのサービス（Unity と同じ応答に合わせたもの）

何を実装しているかは `/get_simulator_features` が返す（実装しているものだけを申告する）。`spawn_formats` は `urdf`・`stl`・`obj`。

- **スポーン**（`/spawn_entity`・`/spawn_entities`）:
  - `allow_renaming`: 名前が取られていたら、偽なら `NAME_NOT_UNIQUE`（101）、真なら `名前_1`・`名前_2`…の空いている最初の名前で出す（応答の `entity_name`）。
  - `entity_namespace`: そのエンティティの**全部のトピック**の前に `/<名前空間>` を付ける（joint_states・joint_command・ground_truth・センサ・
    GNSS・磁気ガイド・`cmd_vel`。URDF にトピック名が書いてあっても付く）。同じ URDF から 2 台出すときに使う。名前空間として書けない文字列は 105。
  - URDF の中の `package://<パッケージ>/…` のメッシュは、`AMENT_PREFIX_PATH` のパッケージと、`spawnable_paths` の下
    （`<場所>/<パッケージ>/`・`<場所>/share/<パッケージ>/`・`<場所>/<パッケージ>/share/<パッケージ>/`）から探す。見つからなければその形状を省いて知らせる。
  - `/spawn_entities` は要求を順に処理し、出せるものは出す。1 つでも失敗すると全体は 150 で、個々の結果は `results` に入る。
  - 世界が無い（`/unload_world` のあと）ときは 3。
- **エンティティの情報**（`/get_entity_info`・`/set_entity_info`）: URDF は `ROBOT`、メッシュファイルは `OBJECT`、説明は `Spawned from <uri>`、タグは空で始まる。
  書き換えられる（区分は 0・1・2・4・5 のどれか。ほかは 4）。削除・世界の読み直しで消える。
- **絞り込み**（`/get_entities`・`/get_entities_states` の `filters`）: 名前の正規表現（全体が一致するもの。書式は ECMAScript）、区分、タグ（ANY / ALL）、
  範囲（箱・球・凸包。エンティティは「全部の形状を囲む world 軸の箱」として当てる）。空の項目は絞らない。正規表現の誤り・知らないタグの方式・点の足りない範囲は 4、知らない範囲の型は 0。
- **`/get_entity_bounds`**: 全部の形状（見た目の形状も含む）を囲む箱を、**ルートリンクの座標系**で `[max, min]` の順に返す（Unity と同じ並び）。
- **リソースの設定**（`simulation_resources.json`）: `/get_spawnables`・`/get_named_poses`・`/get_named_pose_bounds`・`/get_available_worlds` が返す中身は
  このファイルで与える。場所はパラメータ `simulation_resources`、無ければ環境変数 `SIMULATION_RESOURCES_CONFIG`（Unity と同じ名前・同じ書式）。**起動時に一度だけ読む。**
  無ければ空を返す。書式は `include/mujoco_ros2_sim_core/resources.hpp` の先頭。
  - `/get_spawnables`: `spawnable_paths` と要求の `sources` の下の `.urdf`・`.stl`・`.obj`（スポーンできる形式だけ。Unity は `.dae`・`.fbx`・`.ply` も並べる）。
    2000 ファイルで打ち切る。
  - `/get_available_worlds`: `world_paths` と `additional_sources` の下の、シーン JSON として読める `.json` と SDF ワールドとして読める `.sdf`・`.world`。
    タグで絞れる。探せない場所があると 101（`continue_on_error` なら OK）。
- **`/get_current_world`**: `/load_world` で読んだ世界（名前・説明・タグ・URI か文字列）。起動直後はノード自身のワールドファイルを「読み込み済み」として返し、
  その `resource_string`（物の無いシーン JSON）を `/load_world` に渡せば起動直後の状態に戻る。世界が無ければ 101。
- **`/set_simulation_state`**: Unity と同じ。`PLAYING`（1）・`PAUSED`（2）のほか、**`STOPPED`（0）は止めたうえで全エンティティを消す**
  （時刻は戻さない）。`start_paused:=true` での起動直後と `/load_world` の直後も `STOPPED` と返す。同じ状態への要求は 101、
  知らない値と `NO_WORLD`・`LOADING_WORLD` は 103、`QUITTING`（3）はノードを終わらせる。
- **`/reset_simulation` の `scope`**: `TIME`（1）は時刻だけ 0 に、`STATE`（2）は全エンティティをスポーンした姿勢・静止に（動く障害物も最初の位置に）、
  `SPAWNED`（4）は全エンティティを消す。0 と 255 は全部。Unity と同じく、再生 / 一時停止の状態は変えない。世界が無ければ 3。
- **`/simulate_steps`**（アクション）: `/step_simulation` と同じ進め方で、要求の 1 ステップごとに feedback（済んだ数・残り）を出す。キャンセルできる（結果は OK）。
  ステップの合間にほかのサービスに応える。再生中・ほかのゴールが実行中・10 万回超は 4 で中断、世界が無ければ 3。実行中のリセット・世界の入れ替え・再生開始でも中断する。
  実行中の `/step_simulation` は 4。

## 確かめ方

- 計算の部分の単体テスト（URDF の変換、ワールド、サーボモデル、指令）と、動いているノードを通したテスト
  （[mujoco_ros2_sim_tests](../mujoco_ros2_sim_tests/)）を `colcon test` で流す。
- [MuJoCo_ROS2_sample](https://github.com/hijimasa/MuJoCo_ROS2_sample) に、ロボットを出して動かすサンプルがある。
- Unity シミュレータ用の適合試験（[Unity_ROS2_sample](https://github.com/REACT-ROBOT/Unity_ROS2_sample) の `simulation_service_tests`、46 シナリオ）を
  そのまま当てた結果は、位置サーボの機体で 42 件合格・1 件不合格（`simulate_steps` の途中キャンセル）・3 件対象外、
  差動二輪の機体で 45 件合格・1 件不合格（下の「摩擦の合成」）。

## Unity シミュレータとの違い（知っておくこと）

- **`STOPPED` はエンティティを消す**（Unity と同じ）。止めるだけなら `PAUSED`、姿勢を戻すなら `/reset_simulation` の `scope: 2`。
- **`/step_simulation`・`/simulate_steps` は計算できる速さで進む。** 軽いモデルでは 3000 ステップ（60 秒ぶん）が 1 秒かからずに終わる。
- **摩擦の合成は「大きいほう」**（`combine="minimum"` を付けた `collision_material` だけ自分の値）。Unity の既定は平均なので、
  摩擦 0 の球を床に引きずる機体は MuJoCo のほうが滑る。
- **速度指令のドライブは、関節の慣性によらず同じ式で働く。** 力 = kv ×（指令 − 速度）を `<limit effort>` の上限の中で出す。
  MuJoCo のアクチュエータとしてではなく、接触と一緒に解く拘束として入れてある（モデルの文字列と `urdf_to_mjcf` の出力は
  `<velocity kv=…>` のまま。ノードがコンパイルの前に、関節に掛けた腱の `frictionloss` の行へ置き換え、その行の目標を指令の速度へずらす）。
  アクチュエータのままだと、慣性が kv·Δt（100 × 0.001 = 0.1 kg·m²）より小さい関節で成り立たなかった: 力が上限に張り付いたステップは
  その力がそのまま掛かり、慣性 1e-4 kg·m² の車輪は 1 ステップごとに 17 rad/s 跳ねて、旋回の指令 ±0.2 rad/s に +0.19 / −0.05 rad/s で
  応えた。上限を外しても、接触の計算は kv × 誤差の力をそのまま見るので、0.6 m/s からの停止距離が指令の減速からの 0.45 m に対して 0.10 m になった。
  いまは同じ車輪が指令 11.6 / 12.4 rad/s を標準偏差 0.0005 rad/s で保ち、旋回は指令の 0.999 倍、停止距離は 0.459 m。
  kv の式から外れるのは、慣性が kv·Δt の 1 万分の 1 より小さい関節と 1 万倍より大きい関節（MuJoCo が拘束の硬さを 0.0001〜0.9999 に収めるため）。
  関節の状態の effort は、この拘束の力。
- **幅のある円柱の車輪は旋回がいくらか小さくなる。** 円柱は両縁の 2 点で床に触れ、旋回ではその 2 点が逆向きに擦れる。半径 0.1 m・左右 0.4 m の 2 輪で、
  向きの変化 ÷ 車輪の回転からの計算は、幅 10 mm で 0.999、40 mm で 0.988、100 mm で 0.926 だった（ドライブがアクチュエータだったときは
  40 mm で 0.80）。きっちり合わせたい車輪の衝突形状は細い円柱か球にする。
- **サーボモデルの関節側の剛性は式どおり**（Unity v1.6.0 の実行ファイルは 57.3 倍。`servo_joint_side_scale`、上の「サーボモデル」）。
- **ワールドファイルは角度を度のまま**（`<compiler angle="radian">` にしない）。関節の可動範囲を度で書き出しているため、あると読み込みを断る。
- **起動直後から進む。** Unity は止まった状態で起動する。合わせるなら `start_paused:=true`。
- **スポーンの名前が空なら URDF の `<robot name>` を使う。**
- **LiDAR の雑音は指定どおりの白色。** Unity は光線ごとに時間で変わらないずれが加わる。
- **画面は頼んだときだけ**（`gui:=true`、拡張 [mujoco_ros2_sim_gui](../mujoco_ros2_sim_gui/)）。Unity の GUI にあるスポーン・エンティティの一覧・関節スライダ・
  センサの重ね描き（LiDAR の点、GNSS の経路、深度の点、カメラの画像）・箱や球を置いて編集して保存・設定の欄は、ウィンドウのパネル（`E`）にある。
  無いのは光源を置くことなど（その README の「まだ無いもの」）。

## まだ無いもの

- 空気力と水（浮力・抵抗・波）。
- ROS 2 なしで使えるもの。
- サービス: Unity 独自の `step_and_observe`。simulation_interfaces 2.1.0 のサービスとアクションは全部ある。
- 1 回ごとに別プロセスでサービスを呼ぶと、まれに要求がノードに届くのが遅れる（上の「サービスの応答の送り直し」）。
- aarch64 はビルドの設定だけ（未確認）。
- ROS 2 Jazzy での確認（確かめたのは Humble）。
