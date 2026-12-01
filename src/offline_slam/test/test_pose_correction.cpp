// ループ閉じ込みありの姿勢（補正を進んだ距離で補間して配る）
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "offline_slam/pose_correction.hpp"

using offline_slam::Pose;

namespace
{

Pose makePose(double x, double y, double yaw)
{
  Pose p;
  p.position = Eigen::Vector3d(x, y, 0.0);
  p.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return p;
}

Eigen::Isometry3d makeIso(double x, double y, double z, double yaw)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translate(Eigen::Vector3d(x, y, z));
  t.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return t;
}

double posDiff(const Pose & a, const Eigen::Isometry3d & b)
{
  return (a.position - b.translation()).norm();
}

double rotDiff(const Pose & a, const Eigen::Isometry3d & b)
{
  return Eigen::AngleAxisd(a.orientation.normalized().inverse() * Eigen::Quaterniond(b.linear())).angle();
}

// x 軸に沿って 0.1 m ずつ進む（原点から遠い場所）。1.5 m ごと（15 点群ごと）に部分地図
struct Track
{
  std::vector<Pose> raw;
  std::vector<std::size_t> idx;
  std::vector<Eigen::Isometry3d> before;
};

Track straightTrack(int n, double x0 = 1000.0)
{
  Track t;
  for (int k = 0; k < n; ++k) {
    t.raw.push_back(makePose(x0 + 0.1 * k, 500.0, 0.3));
    if (k % 15 == 0) {
      t.idx.push_back(k);
      t.before.push_back(t.raw.back().isometryNormalized());
    }
  }
  return t;
}

}  // namespace

TEST(PoseCorrection, TravelledDistances)
{
  const std::vector<Pose> raw {makePose(0, 0, 0), makePose(3, 4, 0), makePose(3, 4, 1.0), makePose(3, 5, 0)};
  const auto d = offline_slam::travelledDistances(raw);
  ASSERT_EQ(d.size(), 4u);
  EXPECT_DOUBLE_EQ(d[0], 0.0);
  EXPECT_DOUBLE_EQ(d[1], 5.0);
  EXPECT_DOUBLE_EQ(d[2], 5.0);  // その場で回転しても進まない
  EXPECT_DOUBLE_EQ(d[3], 6.0);
}

TEST(PoseCorrection, InterpolateEndpoints)
{
  const auto a = makeIso(1, 2, 3, 0.2);
  const auto b = makeIso(4, -2, 1, 1.4);
  const Pose p0 = offline_slam::interpolatePose(a, b, 0.0);
  const Pose p1 = offline_slam::interpolatePose(a, b, 1.0);
  EXPECT_NEAR(posDiff(p0, a), 0.0, 1e-12);
  EXPECT_NEAR(rotDiff(p0, a), 0.0, 1e-9);
  EXPECT_NEAR(posDiff(p1, b), 0.0, 1e-12);
  EXPECT_NEAR(rotDiff(p1, b), 0.0, 1e-9);
  const Pose ph = offline_slam::interpolatePose(a, b, 0.5);
  EXPECT_NEAR((ph.position - Eigen::Vector3d(2.5, 0, 2)).norm(), 0.0, 1e-12);
  EXPECT_NEAR(rotDiff(ph, makeIso(0, 0, 0, 0.8)), 0.0, 1e-9);
}

TEST(PoseCorrection, IdentityCorrectionKeepsRaw)
{
  const Track t = straightTrack(100);
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, t.before);
  ASSERT_EQ(out.size(), t.raw.size());
  for (std::size_t k = 0; k < out.size(); ++k) {
    EXPECT_NEAR(posDiff(out[k], t.raw[k].isometry()), 0.0, 1e-9);
    EXPECT_NEAR(rotDiff(out[k], t.raw[k].isometry()), 0.0, 1e-9);
  }
}

TEST(PoseCorrection, SubmapCloudsMatchOptimizedPose)
{
  // 部分地図を作った点群（s = 0）は S_i' にちょうど一致する
  const Track t = straightTrack(100);
  std::vector<Eigen::Isometry3d> after;
  for (std::size_t i = 0; i < t.before.size(); ++i) {
    after.push_back(makeIso(0.05 * i, -0.02 * i, 0.01 * i, 0.002 * i) * t.before[i]);
  }
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, after);
  for (std::size_t i = 0; i < t.idx.size(); ++i) {
    EXPECT_NEAR(posDiff(out[t.idx[i]], after[i]), 0.0, 1e-9) << "部分地図 " << i;
    EXPECT_NEAR(rotDiff(out[t.idx[i]], after[i]), 0.0, 1e-9) << "部分地図 " << i;
  }
}

TEST(PoseCorrection, ContinuousBetweenSubmaps)
{
  // 隣り合う点群の間に跳びが無い：補正の差は、部分地図の補正の差 × 進んだ割合（0.1 / 1.5）を超えない
  const Track t = straightTrack(121);
  std::vector<Eigen::Isometry3d> after;
  for (std::size_t i = 0; i < t.before.size(); ++i) {
    after.push_back(makeIso(0.3 * i, 0.1 * i * i, 0.0, 0.001 * i) * t.before[i]);
  }
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, after);
  double max_jump = 0.0;
  double max_corr_diff = 0.0;
  for (std::size_t k = 1; k < out.size(); ++k) {
    const Eigen::Vector3d c1 = out[k].position - t.raw[k].position;
    const Eigen::Vector3d c0 = out[k - 1].position - t.raw[k - 1].position;
    max_jump = std::max(max_jump, (c1 - c0).norm());
  }
  for (std::size_t i = 1; i < after.size(); ++i) {
    const Eigen::Vector3d ci = (after[i] * t.before[i].inverse()) * t.raw[t.idx[i]].position;
    const Eigen::Vector3d cj = (after[i - 1] * t.before[i - 1].inverse()) * t.raw[t.idx[i]].position;
    max_corr_diff = std::max(max_corr_diff, (ci - cj).norm());
  }
  // 区間の中でも P_k が進むので、補正の差は区間の端で測った値より少し変わる（5 % の余裕）
  EXPECT_LE(max_jump, 1.05 * max_corr_diff * (0.1 / 1.5));
  // 補間しなければ部分地図のところで max_corr_diff だけ跳ぶ。補間すればその 1 割未満
  EXPECT_LT(max_jump, 0.1 * max_corr_diff);
  EXPECT_GT(max_jump, 0.0);
}

TEST(PoseCorrection, AfterLastSubmapUsesLastCorrection)
{
  const Track t = straightTrack(40);  // 部分地図は 0・15・30。31〜39 は最後の部分地図より後
  std::vector<Eigen::Isometry3d> after;
  for (std::size_t i = 0; i < t.before.size(); ++i) {
    after.push_back(makeIso(0.2 * i, 0.0, 0.0, 0.01 * i) * t.before[i]);
  }
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, after);
  const Eigen::Isometry3d last = after.back() * t.before.back().inverse();
  for (std::size_t k = 30; k < 40; ++k) {
    const Eigen::Isometry3d expected = last * t.raw[k].isometryNormalized();
    EXPECT_NEAR(posDiff(out[k], expected), 0.0, 1e-9) << "点群 " << k;
    EXPECT_NEAR(rotDiff(out[k], expected), 0.0, 1e-9) << "点群 " << k;
  }
}

TEST(PoseCorrection, StoppedOrSpinningDoesNotMove)
{
  // 止まっている間・その場で回転している間は、補正が変わらない（位置が動かない）
  Track t;
  for (int k = 0; k < 30; ++k) {t.raw.push_back(makePose(100.0 + 0.1 * k, 0.0, 0.0));}
  for (int k = 0; k < 20; ++k) {t.raw.push_back(makePose(102.9, 0.0, 0.0));}        // 止まる
  for (int k = 0; k < 20; ++k) {t.raw.push_back(makePose(102.9, 0.0, 0.1 * k));}    // その場で回転
  for (int k = 1; k < 20; ++k) {t.raw.push_back(makePose(102.9 + 0.1 * k, 0.0, 1.9));}
  for (std::size_t k : {0u, 15u, 75u}) {
    t.idx.push_back(k);
    t.before.push_back(t.raw[k].isometryNormalized());
  }
  std::vector<Eigen::Isometry3d> after {
    t.before[0], makeIso(0.5, 0.5, 0.0, 0.01) * t.before[1], makeIso(-1.0, 0.3, 0.0, -0.02) * t.before[2]};
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, after);
  for (std::size_t k = 30; k < 70; ++k) {
    EXPECT_NEAR((out[k].position - out[29].position).norm(), 0.0, 1e-9) << "点群 " << k;
  }
}

TEST(PoseCorrection, SameCorrectionFarFromOrigin)
{
  // 前後の部分地図の補正が同じ（原点まわりの回転を含む）なら、間の点群にもその補正がそのまま掛かる
  // （補正そのものを補間すると、原点から遠い場所で位置が余計に動く。直した姿勢どうしを補間するので動かない）
  const Track t = straightTrack(46, 5000.0);
  const Eigen::Isometry3d corr = makeIso(1.0, -2.0, 0.0, 0.01);
  std::vector<Eigen::Isometry3d> after;
  for (const auto & b : t.before) {after.push_back(corr * b);}
  const auto out = offline_slam::correctPoses(t.raw, t.idx, t.before, after);
  for (std::size_t k = 0; k < out.size(); ++k) {
    const Eigen::Isometry3d expected = corr * t.raw[k].isometryNormalized();
    EXPECT_NEAR(posDiff(out[k], expected), 0.0, 1e-8) << "点群 " << k;
  }
}
