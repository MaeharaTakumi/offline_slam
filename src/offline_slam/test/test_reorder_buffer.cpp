// stamp の順の並べ替え（StampReorderBuffer）
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "offline_slam/reorder_buffer.hpp"

using offline_slam::StampReorderBuffer;

namespace
{
constexpr int64_t kSec = 1000000000LL;

// push してから出せるものを全部出し、最後に flush する
std::vector<int> drain(StampReorderBuffer<int> & buf, const std::vector<std::pair<int64_t, int>> & in)
{
  std::vector<int> out;
  int64_t stamp = 0;
  int item = 0;
  for (const auto & [s, v] : in) {
    buf.push(s, v);
    while (buf.pop(stamp, item)) {out.push_back(item);}
  }
  while (buf.flush(stamp, item)) {out.push_back(item);}
  return out;
}
}  // namespace

TEST(StampReorderBuffer, KeepsOrderedInput)
{
  StampReorderBuffer<int> buf(kSec);
  std::vector<std::pair<int64_t, int>> in;
  for (int i = 0; i < 100; ++i) {in.push_back({i * kSec / 20, i});}
  const auto out = drain(buf, in);
  ASSERT_EQ(out.size(), 100u);
  for (int i = 0; i < 100; ++i) {EXPECT_EQ(out[i], i);}
  EXPECT_EQ(buf.late(), 0u);
}

TEST(StampReorderBuffer, SortsWithinWindow)
{
  // 受け取った順が入れ替わっている（0.5 s 以内）
  StampReorderBuffer<int> buf(kSec);
  const std::vector<std::pair<int64_t, int>> in {
    {0, 0}, {2 * kSec / 10, 2}, {1 * kSec / 10, 1}, {5 * kSec / 10, 5}, {3 * kSec / 10, 3},
    {4 * kSec / 10, 4}, {30 * kSec / 10, 30}, {25 * kSec / 10, 25}};
  const auto out = drain(buf, in);
  EXPECT_EQ(out, (std::vector<int>{0, 1, 2, 3, 4, 5, 25, 30}));
  EXPECT_EQ(buf.late(), 0u);
}

TEST(StampReorderBuffer, HoldsUntilWindowPasses)
{
  StampReorderBuffer<int> buf(kSec);
  int64_t stamp = 0;
  int item = 0;
  buf.push(0, 0);
  buf.push(kSec / 2, 1);
  EXPECT_FALSE(buf.pop(stamp, item));  // まだ 1 秒先まで読んでいない
  buf.push(kSec, 2);
  ASSERT_TRUE(buf.pop(stamp, item));
  EXPECT_EQ(item, 0);
  EXPECT_EQ(stamp, 0);
  EXPECT_FALSE(buf.pop(stamp, item));
  EXPECT_EQ(buf.size(), 2u);
}

TEST(StampReorderBuffer, EqualStampsKeepReadOrder)
{
  StampReorderBuffer<int> buf(kSec);
  const auto out = drain(buf, {{kSec, 0}, {kSec, 1}, {kSec, 2}, {0, 3}});
  EXPECT_EQ(out, (std::vector<int>{3, 0, 1, 2}));
}

TEST(StampReorderBuffer, CountsLateMessages)
{
  // 1 秒より遅れて届いたものは並べ直せない（出してから来る）。数えて、次に出す
  StampReorderBuffer<int> buf(kSec);
  const auto out = drain(buf, {{0, 0}, {2 * kSec, 2}, {3 * kSec, 3}, {kSec, 1}});
  EXPECT_EQ(buf.late(), 1u);
  ASSERT_EQ(out.size(), 4u);
  EXPECT_EQ(out[0], 0);
}
