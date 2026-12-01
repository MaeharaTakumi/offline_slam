# offline_slam

点群（`sensor_msgs/PointCloud2`）の入った rosbag を直接読み、lidarslam_ros2 と同じ処理（scan_matcher の位置合わせと部分地図、
graph_based_slam のループ閉じ込み）で、姿勢の入った rosbag と点群地図を作る。`ros2 bag play` での再生と違い、点群を落とさず、
毎回同じ結果になる。ROS 2 の通信は一切しない（`rosbag2_cpp` でファイルを読み書きする。ノードは無い）。Docker（ネットワークなし）で動かす。

## 使い方

```bash
./run.sh <入力 bag> <出力名> [設定の yaml]
```

- 入力 bag は bag のフォルダ（`metadata.yaml` のあるところ）。読み取り専用でコンテナの `/input` に割り当てる。
- 出力は `docker/data/output/<出力名>/`（git の外）。**出力先がすでにあれば止める**（上書きしない）。
- 設定の yaml の既定は `config/offline_slam.yaml`（読み取り専用で割り当てる。直してもイメージを作り直さなくてよい）。
- コンテナはホストのユーザーで動くので、出力はホストのユーザーの持ち物になる。

例（長い録画の一部だけを試すときは、yaml の写しの `time_range` を変えて渡す）：

```bash
./run.sh ~/Documents/Research/Docker/localization/docker/data/bags/real/blue_spin5_20261016_160557 blue_spin5
```

### イメージを作る（コードを直したとき）

```bash
docker compose -f docker/docker-compose.yml build
```

ビルドの中で gtest（補正の補間・stamp の順の並べ替え）を流し、通らなければイメージを作らない。1 つの試験だけ流すときは：

```bash
docker run --rm --network none offline_slam:latest /ws/build/offline_slam/test_pose_correction --gtest_filter='PoseCorrection.*'
```

## 出力

```
docker/data/output/<出力名>/
├── bag/                 rosbag（sqlite3）
│   ├── /velodyne_points     点群（録画のまま）
│   ├── /current_pose        姿勢（ループ閉じ込みなし）
│   └── /current_pose_loop   姿勢（ループ閉じ込みあり）
├── map_raw.pcd          ループ閉じ込みなしの地図（バイナリの pcd）
├── map_loop.pcd         ループ閉じ込みありの地図（バイナリの pcd）
├── pose_graph.g2o       最適化した姿勢グラフ
├── offline_slam.yaml    使った設定の写し
└── log.txt              点群の数・部分地図の数・ループの候補と score・確かめの値・処理時間
```

- 姿勢は `geometry_msgs/PoseStamped`（map → LiDAR、`header.frame_id` は `map_frame_id`、stamp は点群の時刻）。共分散・`/tf` は入れない。
- bag の中の時刻（受け取った時刻）は 3 つとも点群の stamp。トピック名は yaml の `topics` で変えられる。
- 地図は全部の部分地図（0.1 m で間引いた点群）を、最適化前・後の部分地図の姿勢で重ねたもの（lidarslam の `savemap` と同じ作り方）。

### 確かめの図

```bash
python3 tools/plot_result.py docker/data/output/<出力名>     # ホストで（numpy・matplotlib）
```

`<出力名>/fig/` に軌跡（`trajectory.png`）、高さと補正（`correction.png`）、ループを見つけた場所の地図の重なり（`map_overlap.png`）を描く。
出力の bag だけを読む。

走行中の lidarslam（localization_tools の `replay_outputs.py` を `LAUNCH_ARGS='matcher:=lidarslam use_ekf:=false'` で流した出力）と比べるときは：

```bash
python3 tools/compare_online.py docker/data/output/<出力名> <再生の出力 bag（bags/real/tune/<試行名>）>
```

走行中の `/slam_pose` とループ閉じ込みなしの姿勢を点群の stamp で突き合わせ、差を表示して `fig/compare_online.png` を描く。
オフラインの初期姿勢は走行中の環境（localization_bringup の `param/<env>/lidarslam.yaml`）と同じにしておく
（NDT と間引きの格子は絶対座標に固定なので、初期姿勢を平行移動しただけでも結果が変わる。`dev_log.md` の 2）。

## 設定（`config/offline_slam.yaml`）

値は localization_bringup の `param/<env>/lidarslam.yaml` と、graph_based_slam のコードに直接書かれている値に合わせてある。

| 項目 | 内容 |
|---|---|
| `topics.input.point_cloud` | 読む点群のトピック |
| `topics.output.*` | 出力の点群・姿勢 2 つのトピック名 |
| `map_frame_id` | 姿勢の `header.frame_id` |
| `initial_pose` | LiDAR の初期姿勢（map 座標）。既定は原点 |
| `time_range` | 使う範囲（最初の点群の stamp からの秒）。`duration: 0` なら最後まで |
| `scan_matcher.*` | 位置合わせと部分地図（NDT の解像度・反復・スレッド数、間引き、水平距離の範囲、部分地図を足す距離、相手にする部分地図の数） |
| `loop_closure.*` | ループ閉じ込みと最適化（NDT、間引き、score の閾値、候補にする距離と範囲、前後の部分地図の数、隣との辺の数、反復の回数） |

- `ndt_num_threads` の既定は 1（毎回同じ結果）。2 以上だと ndt_omp の足し算の順番が変わり、結果がわずかに変わることがある。
- ループは `distance_loop_closure`（既定 100 m）以上進まないと探さない。短い録画で試すときは小さくする。

## 処理

1. bag から点群のトピックだけを読み、1 秒分先まで読みためて `header.stamp` の順に並べ直す。
2. scan_matcher と同じ：水平距離 1〜200 m で切り出し、0.5 m で間引いて、前の解を初期値に NDT で合わせる（解がループ閉じ込みなしの姿勢）。
   1.5 m 進むごとに部分地図（0.1 m で間引いた点群）を足し、直近 20 個の部分地図で位置合わせの相手をすぐに作り直す。
3. graph_based_slam と同じ：部分地図を足すたびに、100 m 以上前に通った 20 m 以内の部分地図を探し、前後 2 つと重ねて NDT で合わせ、
   score が 0.7 未満ならループの辺にする。最後に 1 回だけ g2o（Levenberg–Marquardt 10 回）で最適化する。
4. ループ閉じ込みありの姿勢：部分地図の補正を点群の姿勢に配る。前後の部分地図の間を進んだ距離の割合 s で、
   2 つの補正で直した姿勢 S_i′ S_i⁻¹ P_k と S_{i+1}′ S_{i+1}⁻¹ P_k を補間する（位置は線形、回転は slerp）。
   止まっている間・その場で回転している間は補正が変わらない。ループが無ければループ閉じ込みなしと同じ。

走行中の lidarslam との違い：各点群の初期値は前の解（走行中の `use_ekf:=false` と同じ）、部分地図はすぐに位置合わせの相手に入れる、
ループは部分地図を足すたびに探す（走行中は壁時計の 3 秒ごとに最新の部分地図だけ）、最適化は最後に 1 回（`savemap` と同じ結果）、点群を落とさない。

## 構成

| 場所 | 中身 |
|---|---|
| `run.sh` | ホストから実行する |
| `config/offline_slam.yaml` | 設定 |
| `docker/` | `Dockerfile`（`ros:humble-ros-base`、ndt_omp_ros2 は lidarslam_ros2 のサブモジュールと同じコミット `41bdfba`）・`docker-compose.yml`・`entrypoint.sh`・`data/output/`（出力、git の外） |
| `src/offline_slam/` | C++ のパッケージ（ament_cmake）。`main.cpp`（全体の流れ）・`config.cpp`・`bag_io.cpp`・`scan_matcher.cpp`・`loop_closure.cpp`・`pose_correction.cpp`・`ndt.cpp`、`test/`（gtest） |
| `tools/plot_result.py`・`tools/compare_online.py` | 確かめの図・走行中との比較（ホストで実行） |
| `dev_log.md`・`dev_log_images/` | 開発ログ |
