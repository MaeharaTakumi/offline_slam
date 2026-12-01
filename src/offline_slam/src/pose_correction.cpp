#include "offline_slam/pose_correction.hpp"

#include <algorithm>
#include <stdexcept>

namespace offline_slam
{

std::vector<double> travelledDistances(const std::vector<Pose> & raw)
{
  std::vector<double> d(raw.size(), 0.0);
  for (std::size_t k = 1; k < raw.size(); ++k) {
    d[k] = d[k - 1] + (raw[k].position - raw[k - 1].position).norm();
  }
  return d;
}

Pose interpolatePose(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double s)
{
  const Eigen::Quaterniond qa(a.linear());
  const Eigen::Quaterniond qb(b.linear());
  Pose p;
  p.position = (1.0 - s) * a.translation() + s * b.translation();
  p.orientation = qa.normalized().slerp(s, qb.normalized()).normalized();
  return p;
}

std::vector<Pose> correctPoses(
  const std::vector<Pose> & raw,
  const std::vector<std::size_t> & submap_cloud_index,
  const std::vector<Eigen::Isometry3d> & before,
  const std::vector<Eigen::Isometry3d> & after)
{
  const std::size_t m = submap_cloud_index.size();
  if (m == 0 || before.size() != m || after.size() != m) {
    throw std::invalid_argument("correctPoses: 部分地図の数が合わない");
  }
  for (std::size_t i = 0; i < m; ++i) {
    if (submap_cloud_index[i] >= raw.size() || (i > 0 && submap_cloud_index[i] <= submap_cloud_index[i - 1])) {
      throw std::invalid_argument("correctPoses: 部分地図を作った点群の番号が増える順でない");
    }
  }

  const std::vector<double> d = travelledDistances(raw);
  std::vector<double> big_d(m);
  std::vector<Eigen::Isometry3d> correction(m);  // S_i' S_i^-1
  for (std::size_t i = 0; i < m; ++i) {
    big_d[i] = d[submap_cloud_index[i]];
    correction[i] = after[i] * before[i].inverse();
  }

  std::vector<Pose> out;
  out.reserve(raw.size());
  for (std::size_t k = 0; k < raw.size(); ++k) {
    const Eigen::Isometry3d pk = raw[k].isometryNormalized();
    // D_i <= d_k となる最後の i（d_k < D_0 は無いが、あれば i = 0）
    const auto it = std::upper_bound(big_d.begin(), big_d.end(), d[k]);
    const std::size_t i = it == big_d.begin() ? 0 : static_cast<std::size_t>(it - big_d.begin()) - 1;
    const Eigen::Isometry3d a = correction[i] * pk;
    if (i + 1 >= m) {
      out.push_back(interpolatePose(a, a, 0.0));
      continue;
    }
    const double span = big_d[i + 1] - big_d[i];
    const double s = span > 0.0 ? std::clamp((d[k] - big_d[i]) / span, 0.0, 1.0) : 0.0;
    const Eigen::Isometry3d b = correction[i + 1] * pk;
    out.push_back(interpolatePose(a, b, s));
  }
  return out;
}

}  // namespace offline_slam
