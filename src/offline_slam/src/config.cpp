#include "offline_slam/config.hpp"

#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace offline_slam
{

namespace
{

YAML::Node child(const YAML::Node & node, const std::string & key, const std::string & path)
{
  if (!node.IsMap() || !node[key]) {
    throw std::runtime_error("設定に " + path + key + " がない");
  }
  return node[key];
}

template<typename T>
T get(const YAML::Node & node, const std::string & key, const std::string & path)
{
  const YAML::Node value = child(node, key, path);
  try {
    return value.as<T>();
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("設定の " + path + key + " の型が違う: " + e.what());
  }
}

NdtParams readNdt(const YAML::Node & node, const std::string & path)
{
  NdtParams p;
  p.resolution = get<double>(node, "ndt_resolution", path);
  p.num_threads = get<int>(node, "ndt_num_threads", path);
  p.transformation_epsilon = get<double>(node, "ndt_transformation_epsilon", path);
  p.max_iterations = get<int>(node, "ndt_max_iterations", path);
  if (p.resolution <= 0.0) {throw std::runtime_error(path + "ndt_resolution は正にする");}
  if (p.num_threads < 1) {throw std::runtime_error(path + "ndt_num_threads は 1 以上にする");}
  if (p.max_iterations < 1) {throw std::runtime_error(path + "ndt_max_iterations は 1 以上にする");}
  return p;
}

}  // namespace

Config loadConfig(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("設定 " + path + " を読めない: " + e.what());
  }

  Config c;
  const YAML::Node topics = child(root, "topics", "");
  const YAML::Node input = child(topics, "input", "topics.");
  const YAML::Node output = child(topics, "output", "topics.");
  c.input_point_cloud = get<std::string>(input, "point_cloud", "topics.input.");
  c.output_point_cloud = get<std::string>(output, "point_cloud", "topics.output.");
  c.output_pose_raw = get<std::string>(output, "pose_raw", "topics.output.");
  c.output_pose_loop = get<std::string>(output, "pose_loop", "topics.output.");
  c.map_frame_id = get<std::string>(root, "map_frame_id", "");

  const YAML::Node ip = child(root, "initial_pose", "");
  c.initial_pose.position = Eigen::Vector3d(
    get<double>(ip, "x", "initial_pose."),
    get<double>(ip, "y", "initial_pose."),
    get<double>(ip, "z", "initial_pose."));
  c.initial_pose.orientation = Eigen::Quaterniond(
    get<double>(ip, "qw", "initial_pose."),
    get<double>(ip, "qx", "initial_pose."),
    get<double>(ip, "qy", "initial_pose."),
    get<double>(ip, "qz", "initial_pose."));
  if (std::abs(c.initial_pose.orientation.norm() - 1.0) > 1e-3) {
    throw std::runtime_error("initial_pose の四元数の大きさが 1 でない");
  }

  const YAML::Node tr = child(root, "time_range", "");
  c.time_range_start = get<double>(tr, "start", "time_range.");
  c.time_range_duration = get<double>(tr, "duration", "time_range.");
  if (c.time_range_start < 0.0 || c.time_range_duration < 0.0) {
    throw std::runtime_error("time_range の start・duration は 0 以上にする");
  }

  const YAML::Node sm = child(root, "scan_matcher", "");
  const std::string smp = "scan_matcher.";
  c.scan_matcher.ndt = readNdt(sm, smp);
  c.scan_matcher.vg_size_for_input = get<double>(sm, "vg_size_for_input", smp);
  c.scan_matcher.vg_size_for_map = get<double>(sm, "vg_size_for_map", smp);
  c.scan_matcher.scan_min_range = get<double>(sm, "scan_min_range", smp);
  c.scan_matcher.scan_max_range = get<double>(sm, "scan_max_range", smp);
  c.scan_matcher.trans_for_mapupdate = get<double>(sm, "trans_for_mapupdate", smp);
  c.scan_matcher.num_targeted_cloud = get<int>(sm, "num_targeted_cloud", smp);
  if (c.scan_matcher.num_targeted_cloud < 1) {
    throw std::runtime_error("scan_matcher.num_targeted_cloud は 1 以上にする");
  }

  const YAML::Node lc = child(root, "loop_closure", "");
  const std::string lcp = "loop_closure.";
  c.loop_closure.ndt = readNdt(lc, lcp);
  c.loop_closure.voxel_leaf_size = get<double>(lc, "voxel_leaf_size", lcp);
  c.loop_closure.threshold_loop_closure_score = get<double>(lc, "threshold_loop_closure_score", lcp);
  c.loop_closure.distance_loop_closure = get<double>(lc, "distance_loop_closure", lcp);
  c.loop_closure.range_of_searching_loop_closure =
    get<double>(lc, "range_of_searching_loop_closure", lcp);
  c.loop_closure.search_submap_num = get<int>(lc, "search_submap_num", lcp);
  c.loop_closure.num_adjacent_pose_cnstraints = get<int>(lc, "num_adjacent_pose_cnstraints", lcp);
  c.loop_closure.optimize_iterations = get<int>(lc, "optimize_iterations", lcp);
  return c;
}

}  // namespace offline_slam
