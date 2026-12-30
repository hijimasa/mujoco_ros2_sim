# mujoco_ros2_sim_tests — ノードを通した自動テスト

`colcon test` が `mujoco_sim_node`（拡張 `sensors` つき、画面なし）を自分で起動し、サービスとトピックを通して確かめる。
各パッケージの単体テスト（計算の部分）では見えない、ノードの配線・状態の持ち方・拡張とのつなぎを見るためのもの。
Unity のシミュレータに対する適合試験（Unity_ROS2_sample の `simulation_service_tests`）の代わりではなく、毎回流せる最小限。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mujoco_ros2_sim_tests      # mujoco_ros2_sim・拡張・sim_test_utils・ロボットのモデルも一緒に
colcon test --packages-select mujoco_ros2_sim_tests && colcon test-result --all | grep -E "mujoco_ros2_sim_tests|Summary"
# 1 件だけ、出力つきで:
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/mujoco_ros2_sim/mujoco_ros2_sim_tests/test -p no:cacheprovider -q -k watchdog
```

34 件、約 40 秒。

| ファイル | 確かめること |
|---|---|
| `test_services.py` | スポーン・一覧・削除、失敗するスポーンの応答（名前の重複・壊れた URDF）と残骸が無いこと、STOPPED で始まること、`/step_simulation` の 1 ステップ = 0.02 秒、PLAYING 中のステップは断ること、リセットの範囲（状態・時刻・スポーンしたもの）、名前空間で同じ URDF の 2 台が混ざらないこと |
| `test_commands.py` | effort 指令（0.02 N·m ÷ 0.02 kg·m² = 1 rad/s²、指令が無くても保持）、上限、リセットで消えること、`command_timeout` 0.5 秒（0.4 秒後は駆動中、0.6 秒後は停止、次の指令で再開、ログの 1 行） |
| `test_servo.py` | position サーボと `<servo_model>`（摩擦・バックラッシ）が目標の近くで止まること、関節の範囲がラジアンで効くこと、範囲の外の目標は端で止まること、`<limit velocity>` 8 rad/s の関節が目標へ 8 rad/s で向かうこと |
| `test_drives.py` | 本体の推力（40 N × スロットル 0.75 で 2 kg の箱が 1 秒に +2.59 m、重さと釣り合うスロットルで動かない、スロットルは 1 で切られる）と車体速度での駆動（空中の箱が 0.5 m/s で水平に動き、指令が 0.5 秒途切れると止まる） |
| `test_mobile_robot.py` | 2 輪の移動ロボット（`urdf/rover.urdf`）: 関節 2 本、真値、IMU が重力だけを測ること、LiDAR が 3 m 先の壁を 2.9 m に見ること、車輪 2 rad/s × 2 秒で 0.1 × 4 = 0.4 m 直進、逆符号でその場旋回 1.0 rad |
| `test_light_wheels.py` | 速度のドライブの利得に対して軽い車輪（1e-4 kg·m²、幅 20 mm）の小さな 2 輪ロボット（`urdf/small_rover.urdf`）: 車輪が指令 11.6 / 12.4 rad/s を ±0.01 rad/s で保つこと、逆符号 2 rad/s × 2 秒でその場旋回 2.0 rad（3 % 以内）、`<limit effort>` を 1/100 にすると力が上限に留まって加速が遅れ、それでも指令に届くこと |
| `test_two_robots.py` | ロボット 2 台: 進む 1 台が、行く手に横向きに置いたもう 1 台をすり抜けず、押して動かすこと。どちらも自分の形状どうしでは弾かれず車輪で立っていること |
| `test_scenarios.py` | `sim_test_utils/examples` のシナリオ 15 件（Unity 用に書かれたもの: 外力、接触と障害物、磁気ガイド、リセット、センサ専用の形状）をそのまま |

## 書き方

- **時刻に依るものは止めた状態で `/step_simulation` を使う**（`conftest.py` の `Joints.step`）。計算機の速さや負荷で結果が変わらない。
- フィクスチャ `sim`（`sim_test_utils` の `SimClient`）: テストのあと、スポーンしたものを消し、STOPPED に戻し、時刻を 0 に戻す。
  `joints(状態のトピック, 指令のトピック)` で関節の状態と指令、`clock` で `/clock`。
- 指令は `Joints.command_until(効いたことの条件, …)` で出す。作ったばかりのトピックは相手が見つかるまでの指令が届かないので、効くまで送り直す。
- ノードが落ちたら、そのテストを失敗にしてノードのログの末尾を出す。

## ほかの作業と並べて流すとき

- ROS ドメインは **96**（`MUJOCO_SIM_TEST_DOMAIN` で変えられる）。動いているシミュレータ（ドメイン 0 など）には見えず、触らない。
  そのドメインに `mujoco_sim_node` が既にいると、流さずに終わる（終了コード 3）。
- **Fast DDS に使わせるインタフェースを 1 つに絞っている**（既定の経路が出ていくインタフェース。`conftest.py` の `_one_interface`）。
  WSL のミラーモードなど、インタフェースが複数あってマルチキャストの通らないものが混ざる計算機では、**1 つのドメインに 2 つだけの参加者が
  互いを見つけられない**（`demo_nodes_cpp` の talker と listener でも同じ。3 つ目がいると見つかるので、ros2 daemon のいる普段の運用では出ない。
  確かめた: 絞らないと新しいドメインでは 1 度も見つからず、既定の経路のインタフェースだけにすると見つかる）。
  `FASTRTPS_DEFAULT_PROFILES_FILE` が既にあるとき、`RMW_IMPLEMENTATION` が Fast DDS 以外のときは何もしない。
- pytest は CMake から直接呼んでいる（`ament_add_pytest_test` ではない）。あちらは計算機に入っている pytest のプラグインを全部読み込んで
  版を尋ね、1 つでも読み込めないとテストを登録しない（Ubuntu 22.04 の pytest 6.2.5 に新しい anyio、で起きる）。
