#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace offline_slam
{

// bag の中の並び（受け取った順）を header.stamp の順に並べ直す。
// それまでに読んだ一番新しい stamp より window_ns 以上古いものを、stamp の順（同じ stamp は読んだ順）に出す。
// すでに出したものより古い stamp が後から来たとき（window_ns より遅れた）は、次に出すときに先頭で出し、数を late() に数える。
template<typename T>
class StampReorderBuffer
{
public:
  explicit StampReorderBuffer(int64_t window_ns)
  : window_ns_(window_ns) {}

  void push(int64_t stamp_ns, T item)
  {
    if (has_popped_ && stamp_ns < last_popped_ns_) {++late_;}
    max_stamp_ns_ = std::max(max_stamp_ns_, stamp_ns);
    heap_.push(Entry{stamp_ns, seq_++, std::move(item)});
  }

  // 出してよいものがあれば 1 つ出す（無ければ false）
  bool pop(int64_t & stamp_ns, T & item) {return popIf(true, stamp_ns, item);}

  // 読み終わったら残りを全部出す
  bool flush(int64_t & stamp_ns, T & item) {return popIf(false, stamp_ns, item);}

  std::size_t size() const {return heap_.size();}
  std::size_t late() const {return late_;}

private:
  struct Entry
  {
    int64_t stamp_ns;
    std::size_t seq;
    T item;
  };
  struct Later
  {
    bool operator()(const Entry & a, const Entry & b) const
    {
      return a.stamp_ns != b.stamp_ns ? a.stamp_ns > b.stamp_ns : a.seq > b.seq;
    }
  };

  bool popIf(bool use_window, int64_t & stamp_ns, T & item)
  {
    if (heap_.empty()) {return false;}
    const Entry & top = heap_.top();
    if (use_window && top.stamp_ns > max_stamp_ns_ - window_ns_) {return false;}
    stamp_ns = top.stamp_ns;
    item = std::move(const_cast<Entry &>(top).item);
    heap_.pop();
    last_popped_ns_ = has_popped_ ? std::max(last_popped_ns_, stamp_ns) : stamp_ns;
    has_popped_ = true;
    return true;
  }

  int64_t window_ns_;
  int64_t max_stamp_ns_ {std::numeric_limits<int64_t>::min()};
  int64_t last_popped_ns_ {0};
  bool has_popped_ {false};
  std::size_t seq_ {0};
  std::size_t late_ {0};
  std::priority_queue<Entry, std::vector<Entry>, Later> heap_;
};

}  // namespace offline_slam
