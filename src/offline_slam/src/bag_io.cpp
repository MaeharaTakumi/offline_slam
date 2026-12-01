#include "offline_slam/bag_io.hpp"

#include <algorithm>
#include <stdexcept>

#include <rcutils/allocator.h>
#include <rcutils/types/uint8_array.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>

namespace offline_slam
{

namespace
{
const char * kPointCloud2 = "sensor_msgs/msg/PointCloud2";
}

BagCloudReader::BagCloudReader(
  const std::string & uri, const std::string & topic, int64_t reorder_window_ns)
: topic_(topic), buffer_(reorder_window_ns)
{
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = uri;
  rosbag2_cpp::ConverterOptions converter_options;
  converter_options.input_serialization_format = "cdr";
  converter_options.output_serialization_format = "cdr";
  reader_.open(storage_options, converter_options);

  bool found = false;
  for (const auto & t : reader_.get_all_topics_and_types()) {
    if (t.name != topic_) {continue;}
    if (t.type != kPointCloud2) {
      throw std::runtime_error("トピック " + topic_ + " の型が " + t.type + "（" + kPointCloud2 + " でない）");
    }
    offered_qos_ = t.offered_qos_profiles;
    found = true;
  }
  if (!found) {throw std::runtime_error("bag にトピック " + topic_ + " がない");}

  rosbag2_storage::StorageFilter filter;
  filter.topics.push_back(topic_);
  reader_.set_filter(filter);
}

bool BagCloudReader::readOne()
{
  if (!reader_.has_next()) {return false;}
  auto bag_msg = reader_.read_next();
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);
  static const rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;
  serialization.deserialize_message(&serialized, msg.get());

  CloudMessage cm;
  cm.stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
  cm.serialized = bag_msg;
  cm.msg = msg;
  buffer_.push(cm.stamp_ns, std::move(cm));
  ++num_read_;
  return true;
}

bool BagCloudReader::next(CloudMessage & out)
{
  int64_t stamp = 0;
  while (true) {
    if (buffer_.pop(stamp, out)) {return true;}
    if (eof_) {break;}
    if (!readOne()) {eof_ = true;}
  }
  return buffer_.flush(stamp, out);
}

BagWriter::BagWriter(const std::string & uri)
{
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = uri;
  storage_options.storage_id = "sqlite3";
  rosbag2_cpp::ConverterOptions converter_options;
  converter_options.input_serialization_format = "cdr";
  converter_options.output_serialization_format = "cdr";
  writer_.open(storage_options, converter_options);
}

void BagWriter::createTopic(
  const std::string & topic, const std::string & type, const std::string & offered_qos)
{
  rosbag2_storage::TopicMetadata meta;
  meta.name = topic;
  meta.type = type;
  meta.serialization_format = "cdr";
  meta.offered_qos_profiles = offered_qos;
  writer_.create_topic(meta);
}

void BagWriter::writeSerialized(
  const std::string & topic, int64_t time_ns,
  const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & msg)
{
  auto out = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  out->serialized_data = msg->serialized_data;
  out->topic_name = topic;
  out->time_stamp = time_ns;
  writer_.write(out);
}

void BagWriter::writePose(
  const std::string & topic, int64_t time_ns, const geometry_msgs::msg::PoseStamped & pose)
{
  static const rclcpp::Serialization<geometry_msgs::msg::PoseStamped> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&pose, &serialized);

  // rclcpp::SerializedMessage の中身を bag の形（rcutils_uint8_array_t）に写す
  const rcl_serialized_message_t & src = serialized.get_rcl_serialized_message();
  auto data = std::shared_ptr<rcutils_uint8_array_t>(
    new rcutils_uint8_array_t,
    [](rcutils_uint8_array_t * p) {
      const rcutils_ret_t ret = rcutils_uint8_array_fini(p);
      (void)ret;
      delete p;
    });
  *data = rcutils_get_zero_initialized_uint8_array();
  auto allocator = rcutils_get_default_allocator();
  if (rcutils_uint8_array_init(data.get(), src.buffer_length, &allocator) != RCUTILS_RET_OK) {
    throw std::runtime_error("姿勢のメッセージの領域を取れない");
  }
  std::copy(src.buffer, src.buffer + src.buffer_length, data->buffer);
  data->buffer_length = src.buffer_length;

  auto out = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  out->serialized_data = data;
  out->topic_name = topic;
  out->time_stamp = time_ns;
  writer_.write(out);
}

}  // namespace offline_slam
