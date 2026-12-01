#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "offline_slam/reorder_buffer.hpp"

namespace offline_slam
{

// bag から読んだ点群 1 つ。serialized は録画のままのバイト列（出力の bag にそのまま写す）
struct CloudMessage
{
  int64_t stamp_ns {0};
  std::shared_ptr<rosbag2_storage::SerializedBagMessage> serialized;
  std::shared_ptr<sensor_msgs::msg::PointCloud2> msg;
};

// bag から点群のトピックだけを読み、header.stamp の順に返す（reorder_window_ns 先まで読みためて並べ直す）
class BagCloudReader
{
public:
  BagCloudReader(const std::string & uri, const std::string & topic, int64_t reorder_window_ns);

  // 次の点群（stamp の順）。読み終わったら false
  bool next(CloudMessage & out);

  // 入力の点群のトピックの QoS（出力の bag に写す）
  const std::string & offeredQos() const {return offered_qos_;}
  std::size_t numRead() const {return num_read_;}
  std::size_t numLate() const {return buffer_.late();}

private:
  bool readOne();

  rosbag2_cpp::Reader reader_;
  std::string topic_;
  std::string offered_qos_;
  StampReorderBuffer<CloudMessage> buffer_;
  bool eof_ {false};
  std::size_t num_read_ {0};
};

// 出力の bag（sqlite3）。bag の中の時刻は呼ぶ側が渡す（点群の stamp）
class BagWriter
{
public:
  explicit BagWriter(const std::string & uri);

  void createTopic(const std::string & topic, const std::string & type, const std::string & offered_qos = "");
  // 録画のままのバイト列を、トピック名と時刻だけ変えて書く
  void writeSerialized(
    const std::string & topic, int64_t time_ns,
    const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & msg);
  void writePose(const std::string & topic, int64_t time_ns, const geometry_msgs::msg::PoseStamped & pose);

private:
  rosbag2_cpp::Writer writer_;
};

}  // namespace offline_slam
