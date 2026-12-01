# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

今の仕様と作業の決まりだけを書く。経緯（いつ・なぜ変えたか、比べた数値）は `dev_log.md` に任せ、ここには番号で参照する。

## 厳守事項（ユーザー指示。localization の CLAUDE.md の共通の決まりを写したもの）

- **回答は日本語で書く**。
- **曖昧な点は自分で判断せず、必ずユーザーに質問する。**
- **作業がひと区切りついたら（動作を確かめ、開発ログ・README を直したら）、確認を取らずに commit して push する**（push したら commit を報告する）。
- GitHub リポジトリの作成はユーザーの確認を取ってから（このリポジトリは `MaeharaTakumi/offline_slam`、Public、main）。
- **開発ログ `dev_log.md` に、作業したら日付・項目ごとに末尾へ追記する**。各項目は目的・やったこと・結果（数値）・図。説明は簡潔に。
  図は出力の `fig/` から `dev_log_images/` に写して埋め込む。
- **lidarslam_ros2（`../localization/src/lidarslam_ros2`）は変えない**。処理は写して使い、走行中の scan_matcher・graph_based_slam と同じ結果になるように保つ。
  写し元と違うところ（意図して変えたもの）は `dev_log.md` の 1 に一覧がある。増やすときもそこに書く。
- sudo は Claude Code の中のシェルからは動かない（no new privileges）。ホストの設定（`sysctl` など）はユーザーに頼む。ホストに ROS は無い。

## よく使うコマンド（リポジトリの直下で）

```bash
docker compose -f docker/docker-compose.yml build        # イメージ offline_slam:latest（C++ を直したら毎回。ビルドの中で gtest を流し、落ちたら止まる）
./run.sh <入力 bag> <出力名> [設定の yaml]               # 出力は docker/data/output/<出力名>/。あれば止まる（消してから流し直す）
docker run --rm --network none offline_slam:latest /ws/build/offline_slam/test_pose_correction --gtest_filter='PoseCorrection.*'   # 1 つの試験
python3 tools/plot_result.py docker/data/output/<出力名>   # 確かめの図（ホストの numpy・matplotlib。python3 -I だと matplotlib が見つからない）
```

- 設定の yaml は読み取り専用で割り当てるので、yaml だけの変更ならイメージを作り直さなくてよい。試すときの yaml は写しを作って `run.sh` の 3 つ目に渡す
  （`time_range: {start, duration}` で録画の一部だけ使う。長い録画はまず最初の 3 分の 1 などで試す）。
- 入力の録画：`rosbag2_2026_12_01-14_50_53/`（実機 red、293 s、2 GB。このフォルダに置いてあり git の外）、localization の
  `../localization/docker/data/bags/{gazebo,real}/`（Gazebo の録画は sim time、真値 `/wheelchair/pose` あり）。
- 出力の bag は点群を写すので入力と同じくらい大きい。試験の出力は要らなくなったら消す。

## アーキテクチャ

`src/offline_slam/src/main.cpp` が 1 本の流れを持つ（ROS のノード・`rclcpp::init` は使わない。rclcpp は直列化だけ）：

1. `BagCloudReader`（`bag_io.cpp`）：点群のトピックだけを読み、`StampReorderBuffer`（`reorder_buffer.hpp`、ヘッダーだけ）で 1 秒分先まで読みためて
   `header.stamp` の順に返す。基準は stamp だけ（Gazebo の録画は受け取った時刻と stamp の基準が違うので、bag の時刻は使わない）。
2. `ScanMatcher`（`scan_matcher.cpp`）：scan_matcher の `receiveCloud`・`publishMapAndPose`・`updateMap` の写し。点群ごとに解 P_k を返し、
   1.5 m ごとに `Submap`（姿勢 S_i、LiDAR 座標の点群、移動量の和 `distance`、作った点群の番号 `cloud_index`）を足して、すぐ位置合わせの相手を作り直す。
3. `LoopClosure::search`（`loop_closure.cpp`）：部分地図を足すたびに graph_based_slam の `searchLoop` と同じ探し方で辺を足す。
   `LoopClosure::optimize` は最後に 1 回だけ `doPoseAdjustment` と同じグラフを g2o で解き S_i′ を返す（ループが無ければ解かない）。
4. `correctPoses`（`pose_correction.cpp`）：S_i′ S_i⁻¹ P_k と S_{i+1}′ S_{i+1}⁻¹ P_k を、進んだ距離の割合で補間（位置は線形、回転は slerp）して
   ループ閉じ込みありの姿勢にする。補正そのものではなく直した姿勢どうしを補間する（原点から遠いところで余計に動かないため）。
5. `BagWriter`：点群は録画のままのバイト列を、2 つの姿勢は最後に、どれも bag の時刻 = 点群の stamp で書く。地図 2 つ・`pose_graph.g2o`・ログも書く。

壊しやすい性質（変えるときは `dev_log.md` に理由と数値を書く）：

- **毎回同じ結果**：同じ入力・設定なら出力（bag の db3 も）がバイト単位で一致する（`dev_log.md` の 1）。`ndt_num_threads` の既定 1 はこのため。
  変えたら同じ入力で 2 回流して `cmp` で確かめる。
- **姿勢の数値の持ち方は写し元と同じ**：NDT の解は float の行列 → `Pose::fromMatrix`（double の位置と四元数）→ 次の初期値は `Pose::matrixf()`。
  部分地図の点群を map に置くときは、新しい部分地図は float の解、古い部分地図は `Pose::isometry()`（double）で変換する（`updateMap` と同じ）。
  補正の計算だけは四元数を正規化した `isometryNormalized()` を使う。
- **graph_based_slam のままの性質**：隣の部分地図との辺は i > `num_adjacent_pose_cnstraints` の部分地図にだけ付ける（部分地図 0 はループの辺でしかつながらない）。
- ndt_omp_ros2 は lidarslam_ros2 のサブモジュールと同じコミット `41bdfba`（upstream のブランチに無いので `Dockerfile` は SHA で fetch する）。
  テンプレートの実体化は `ndt.cpp` だけ（ほかのファイルは `pclomp/ndt_omp.h` だけを読む）。

## 走行中の lidarslam との比較

手順は `dev_log.md` の 2。localization のコンテナ `test` で `localization_tools/eval/replay_outputs.py` を `LAUNCH_ARGS='matcher:=lidarslam use_ekf:=false'` で流し、
`tools/compare_online.py <オフラインの出力> <再生の出力 bag>` で `/slam_pose` と比べる（localization の CLAUDE.md の「再生」）。

- 再生する録画はコンテナから見える `../localization/docker/data/bags/{gazebo,real}/` に置く。`bags/real` は root の持ち物なので、フォルダをコンテナの中で
  作って uid 1000 に chown し、ホストからハードリンクする（同じディスク。`rosbag2_2026_12_01-14_50_53` は置いてある）。
- 実機の点群（約 320 kB）は、ホストの `net.core.rmem_max`・`rmem_default` が 8 MB 未満だと再生で約半分落ちる。流す前に `cat /proc/sys/net/core/rmem_max` で確かめ、
  足りなければユーザーに上げてもらう（`sysctl -w` なので再起動で戻る）。
- graph_based_slam は作業ディレクトリに `map.pcd`・`pose_graph.g2o` を書くので、再生は `/tmp` で実行する。
- オフラインの初期姿勢は走行中の環境（`param/<env>/lidarslam.yaml`）と同じにする。NDT と間引きの格子は絶対座標に固定なので、初期姿勢を平行移動しただけでも
  結果が変わる（この録画では上下の揺らぎが大きい。`dev_log.md` の 2）。

## グラフの作り方（ユーザー指示。localization と同じ）

- 折れ線は、後方（先に描く）の線ほど太く描く。点線・破線はできるだけ使わない。系列の区別は色と太さで。色は dataviz の参照パレットから選び、`validate_palette.js` で検証する。
- 図の枠は 4 辺とも黒。題・軸ラベル・凡例・注記の頭文字は大文字。
