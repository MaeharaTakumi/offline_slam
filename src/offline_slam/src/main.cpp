// offline_slam：点群の rosbag を直接読み、lidarslam_ros2 と同じ処理（scan_matcher の位置合わせと部分地図、
// graph_based_slam のループ閉じ込み）で、姿勢の入った rosbag と点群地図を作る。ROS の通信はしない。
//   offline_slam <入力 bag> <出力フォルダ> <設定の yaml>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include "offline_slam/bag_io.hpp"
#include "offline_slam/config.hpp"
#include "offline_slam/loop_closure.hpp"
#include "offline_slam/pose_correction.hpp"
#include "offline_slam/scan_matcher.hpp"

namespace fs = std::filesystem;
using offline_slam::Cloud;
using offline_slam::Pose;

namespace
{

constexpr int64_t kReorderWindowNs = 1000000000LL;  // 1 秒分先まで読みためて stamp の順に並べ直す

// 画面と log.txt の両方に書く
class Logger
{
public:
  explicit Logger(const fs::path & path)
  : file_(path) {}

  void operator()(const std::string & line)
  {
    std::cout << line << std::endl;
    file_ << line << '\n';
    file_.flush();
  }

private:
  std::ofstream file_;
};

std::string fmt(double v, int precision = 3)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << v;
  return ss.str();
}

double secondsSince(const std::chrono::steady_clock::time_point & t0)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

geometry_msgs::msg::PoseStamped toMsg(const Pose & pose, int64_t stamp_ns, const std::string & frame_id)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  msg.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
  msg.header.frame_id = frame_id;
  msg.pose.position.x = pose.position.x();
  msg.pose.position.y = pose.position.y();
  msg.pose.position.z = pose.position.z();
  const Eigen::Quaterniond q = pose.orientation.normalized();
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
  return msg;
}

// 2 つの姿勢の差（位置 [m]・回転 [rad]）
void poseDiff(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double & dpos, double & drot)
{
  dpos = (a.translation() - b.translation()).norm();
  drot = Eigen::AngleAxisd(Eigen::Quaterniond(a.linear()).normalized().inverse() *
    Eigen::Quaterniond(b.linear()).normalized()).angle();
}

int run(const std::string & bag_uri, const fs::path & out_dir, const std::string & config_path, Logger & log)
{
  const auto t_start = std::chrono::steady_clock::now();
  const offline_slam::Config cfg = offline_slam::loadConfig(config_path);
  {
    std::vector<std::string> names {cfg.output_point_cloud, cfg.output_pose_raw, cfg.output_pose_loop};
    std::sort(names.begin(), names.end());
    if (std::adjacent_find(names.begin(), names.end()) != names.end()) {
      throw std::runtime_error("出力の 3 つのトピック名が重なっている");
    }
  }

  log("入力の bag: " + bag_uri);
  log("点群のトピック: " + cfg.input_point_cloud);
  log("NDT のスレッド数: 位置合わせ " + std::to_string(cfg.scan_matcher.ndt.num_threads) +
    "・ループ閉じ込み " + std::to_string(cfg.loop_closure.ndt.num_threads));

  offline_slam::BagCloudReader reader(bag_uri, cfg.input_point_cloud, kReorderWindowNs);
  offline_slam::BagWriter writer((out_dir / "bag").string());
  writer.createTopic(cfg.output_point_cloud, "sensor_msgs/msg/PointCloud2", reader.offeredQos());
  writer.createTopic(cfg.output_pose_raw, "geometry_msgs/msg/PoseStamped");
  writer.createTopic(cfg.output_pose_loop, "geometry_msgs/msg/PoseStamped");

  offline_slam::ScanMatcher scan_matcher(cfg.scan_matcher, cfg.initial_pose);
  offline_slam::LoopClosure loop_closure(cfg.loop_closure);

  std::vector<Pose> raw_poses;
  std::vector<int64_t> stamps;
  std::size_t num_not_converged = 0;
  std::size_t num_max_iterations = 0;
  std::size_t num_candidates = 0;
  double t_match = 0.0;
  double t_loop = 0.0;

  bool first = true;
  int64_t start_ns = 0;
  int64_t end_ns = std::numeric_limits<int64_t>::max();
  offline_slam::CloudMessage cm;
  while (reader.next(cm)) {
    if (first) {
      start_ns = cm.stamp_ns + static_cast<int64_t>(cfg.time_range_start * 1e9);
      if (cfg.time_range_duration > 0.0) {
        end_ns = start_ns + static_cast<int64_t>(cfg.time_range_duration * 1e9);
      }
      first = false;
    }
    if (cm.stamp_ns < start_ns) {continue;}
    if (cm.stamp_ns > end_ns) {break;}

    Cloud::Ptr cloud(new Cloud);
    pcl::fromROSMsg(*cm.msg, *cloud);
    const std::size_t k = raw_poses.size();

    auto t0 = std::chrono::steady_clock::now();
    const auto result = scan_matcher.process(cloud, k, cm.stamp_ns);
    t_match += secondsSince(t0);
    if (!result.converged) {++num_not_converged;}
    if (result.iterations >= cfg.scan_matcher.ndt.max_iterations) {++num_max_iterations;}
    raw_poses.push_back(result.pose);
    stamps.push_back(cm.stamp_ns);

    if (result.submap_added) {
      t0 = std::chrono::steady_clock::now();
      const auto found = loop_closure.search(scan_matcher.submaps());
      t_loop += secondsSince(t0);
      if (found) {
        ++num_candidates;
        log("ループの候補: 部分地図 " + std::to_string(found->latest) + " → " + std::to_string(found->candidate) +
          "（点群 " + std::to_string(k) + "、移動量の差 " + fmt(found->distance_gap, 1) + " m、距離 " +
          fmt(found->range, 2) + " m）score " + fmt(found->score, 4) + (found->accepted ? " 採用" : " 不採用"));
      }
    }

    writer.writeSerialized(cfg.output_point_cloud, cm.stamp_ns, cm.serialized);

    if ((k + 1) % 500 == 0) {
      log("点群 " + std::to_string(k + 1) + "（録画の " + fmt((cm.stamp_ns - start_ns) * 1e-9, 1) + " s）、部分地図 " +
        std::to_string(scan_matcher.submaps().size()) + "、ループ " + std::to_string(loop_closure.edges().size()) +
        "、経過 " + fmt(secondsSince(t_start), 1) + " s");
    }
  }
  if (raw_poses.empty()) {throw std::runtime_error("使う範囲に点群が 1 つも無い");}

  const auto & submaps = scan_matcher.submaps();

  // 最適化（最後に 1 回）
  auto t0 = std::chrono::steady_clock::now();
  const std::vector<Eigen::Isometry3d> optimized =
    loop_closure.optimize(submaps, (out_dir / "pose_graph.g2o").string());
  const double t_opt = secondsSince(t0);

  // ループ閉じ込みありの姿勢（ループが無ければ S_i' = S_i なので、ループ閉じ込みなしと同じ）
  std::vector<Pose> loop_poses;
  if (loop_closure.edges().empty()) {
    loop_poses = raw_poses;
  } else {
    std::vector<std::size_t> idx;
    std::vector<Eigen::Isometry3d> before;
    for (const auto & s : submaps) {
      idx.push_back(s.cloud_index);
      before.push_back(s.pose.isometryNormalized());
    }
    loop_poses = offline_slam::correctPoses(raw_poses, idx, before, optimized);
  }

  // 姿勢を bag に書く（bag の中の時刻は点群の stamp）
  t0 = std::chrono::steady_clock::now();
  for (std::size_t k = 0; k < raw_poses.size(); ++k) {
    writer.writePose(cfg.output_pose_raw, stamps[k], toMsg(raw_poses[k], stamps[k], cfg.map_frame_id));
    writer.writePose(cfg.output_pose_loop, stamps[k], toMsg(loop_poses[k], stamps[k], cfg.map_frame_id));
  }

  // 地図：全部の部分地図を最適化前 S_i・後 S_i' の姿勢で重ねる（publishMap・savemap と同じ）
  Cloud map_raw;
  Cloud map_loop;
  for (std::size_t i = 0; i < submaps.size(); ++i) {
    Cloud tmp;
    pcl::transformPointCloud(*submaps[i].cloud, tmp, submaps[i].pose.isometry().matrix().cast<float>());
    map_raw += tmp;
    pcl::transformPointCloud(*submaps[i].cloud, tmp, optimized[i].matrix().cast<float>());
    map_loop += tmp;
  }
  pcl::io::savePCDFileBinary((out_dir / "map_raw.pcd").string(), map_raw);
  pcl::io::savePCDFileBinary((out_dir / "map_loop.pcd").string(), map_loop);
  const double t_write = secondsSince(t0);

  // 確かめ：部分地図を作った点群の姿勢と S_i' の差、隣り合う点群の姿勢の差の最大
  double max_sub_pos = 0.0;
  double max_sub_rot = 0.0;
  for (std::size_t i = 1; i < submaps.size(); ++i) {
    double dp = 0.0;
    double dr = 0.0;
    poseDiff(loop_poses[submaps[i].cloud_index].isometryNormalized(), optimized[i], dp, dr);
    max_sub_pos = std::max(max_sub_pos, dp);
    max_sub_rot = std::max(max_sub_rot, dr);
  }
  double max_step_raw = 0.0;
  double max_step_loop = 0.0;
  double max_corr_step = 0.0;  // 隣り合う点群で、ループ閉じ込みあり − なしの差がどれだけ変わるか
  for (std::size_t k = 1; k < raw_poses.size(); ++k) {
    max_step_raw = std::max(max_step_raw, (raw_poses[k].position - raw_poses[k - 1].position).norm());
    max_step_loop = std::max(max_step_loop, (loop_poses[k].position - loop_poses[k - 1].position).norm());
    const Eigen::Vector3d c1 = loop_poses[k].position - raw_poses[k].position;
    const Eigen::Vector3d c0 = loop_poses[k - 1].position - raw_poses[k - 1].position;
    max_corr_step = std::max(max_corr_step, (c1 - c0).norm());
  }
  double max_correction = 0.0;
  for (std::size_t k = 0; k < raw_poses.size(); ++k) {
    max_correction = std::max(max_correction, (loop_poses[k].position - raw_poses[k].position).norm());
  }
  const std::vector<double> d = offline_slam::travelledDistances(raw_poses);

  log("---");
  log("点群: " + std::to_string(raw_poses.size()) + "（bag から読んだ数 " + std::to_string(reader.numRead()) +
    "、録画の " + fmt((stamps.back() - stamps.front()) * 1e-9, 1) + " s、使う範囲 start " +
    fmt(cfg.time_range_start, 1) + " s・duration " + fmt(cfg.time_range_duration, 1) + " s）");
  if (reader.numLate() > 0) {
    log("注意: 1 秒より遅れて届いた（stamp の順に並べ直せなかった）点群 " + std::to_string(reader.numLate()));
  }
  log("NDT が収束しなかった点群: " + std::to_string(num_not_converged) + "、反復が上限に達した点群: " +
    std::to_string(num_max_iterations));
  log("進んだ距離（ループ閉じ込みなし）: " + fmt(d.back(), 1) + " m");
  log("部分地図: " + std::to_string(submaps.size()));
  log("ループの候補: " + std::to_string(num_candidates) + "、採用したループ: " + std::to_string(loop_closure.edges().size()));
  for (const auto & e : loop_closure.edges()) {
    log("  部分地図 " + std::to_string(e.to) + " → " + std::to_string(e.from) + " score " + fmt(e.score, 4));
  }
  log("ループ閉じ込みによる位置の補正の最大: " + fmt(max_correction, 3) + " m");
  log("確かめ: 部分地図を作った点群の姿勢と S_i' の差の最大 " + fmt(max_sub_pos * 1e3, 6) + " mm・" +
    fmt(max_sub_rot * 180.0 / M_PI, 8) + " deg");
  log("確かめ: 隣り合う点群の位置の差の最大 ループ閉じ込みなし " + fmt(max_step_raw, 3) + " m・あり " +
    fmt(max_step_loop, 3) + " m、補正の変わり方の最大 " + fmt(max_corr_step * 1e3, 3) + " mm");
  log("地図の点の数: map_raw " + std::to_string(map_raw.size()) + "・map_loop " + std::to_string(map_loop.size()));
  log("処理時間: 位置合わせ " + fmt(t_match, 1) + " s、ループ探し " + fmt(t_loop, 1) + " s、最適化 " +
    fmt(t_opt, 2) + " s、姿勢と地図の書き出し " + fmt(t_write, 1) + " s、全体 " + fmt(secondsSince(t_start), 1) + " s");
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "使い方: offline_slam <入力 bag> <出力フォルダ> <設定の yaml>" << std::endl;
    return 2;
  }
  const std::string bag_uri = argv[1];
  const fs::path out_dir = argv[2];
  const std::string config_path = argv[3];

  if (fs::exists(out_dir)) {
    std::cerr << "出力先がすでにある（上書きしない）: " << out_dir << std::endl;
    return 1;
  }
  try {
    fs::create_directories(out_dir);
    // 使った設定の写し（同じ結果を出し直せるように）
    fs::copy_file(config_path, out_dir / "offline_slam.yaml");
  } catch (const std::exception & e) {
    std::cerr << "出力先を用意できない: " << e.what() << std::endl;
    return 1;
  }

  Logger log(out_dir / "log.txt");
  try {
    return run(bag_uri, out_dir, config_path, log);
  } catch (const std::exception & e) {
    log(std::string("エラー: ") + e.what());
    return 1;
  }
}
