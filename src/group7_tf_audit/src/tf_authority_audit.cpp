// ZH: 从 RMW 消息元数据提取真实 DDS 来源；该节点从不广播 TF。
// EN: Extract genuine DDS provenance from RMW message metadata; never broadcast TF.
#include <array>
#include <cmath>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <cstdlib>
#include <cstring>
#include <dds/dds.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

template<typename T> std::string hex_gid(const T & data) {
  std::ostringstream text;
  for (const auto value : data) text << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned int>(value);
  return text.str();
}

std::string json_string(const std::string & value) {
  std::ostringstream text; text << '"';
  for (const auto ch : value) {
    if (ch == '"' || ch == '\\') text << '\\';
    if (static_cast<unsigned char>(ch) >= 32) text << ch;
  }
  text << '"'; return text.str();
}

std::string frame(std::string value) {
  while (!value.empty() && value[0] == '/') value.erase(0, 1);
  return value;
}

class AuthorityAudit : public rclcpp::Node {
public:
  AuthorityAudit() : Node("eval_tf_authority_audit") {
    auto relay_qos = rclcpp::QoS(100).reliable().transient_local();
    publisher_ = create_publisher<std_msgs::msg::String>("/localisation_eval/tf_authority", relay_qos);
    dynamic_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SensorDataQoS(),
      [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info){receive(msg, info);});
    static_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info){receive(msg, info);});
    // ZH: 使用同一 DDS participant 的公开内建端点表，把接收句柄解析为 GUID。
    // EN: Resolve receive handles using the public built-in endpoint table of this same participant.
    dds_entity_t participants[16];
    auto domain = std::getenv("ROS_DOMAIN_ID");
    auto count = dds_lookup_participant(domain ? std::atoi(domain) : 0, participants, 16);
    if (count != 1) throw std::runtime_error("Expected one Cyclone participant for provenance audit");
    builtin_ = dds_create_reader(participants[0], DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr);
    if (builtin_ < 0) throw std::runtime_error("Cannot open DDS publication discovery reader");
    timer_ = create_wall_timer(std::chrono::seconds(1), [this](){refresh();});
  }
private:
  void refresh() {
    refresh_builtin();
    for (const auto & topic : {"/tf", "/tf_static"}) {
      for (const auto & endpoint : get_publishers_info_by_topic(topic)) {
        names_[hex_gid(endpoint.endpoint_gid())] = endpoint.node_name();
      }
    }
    // ZH: 静态 TF 可能只发一次，保留并重发其原始审计元数据，不重盖 TF 时间戳。
    // EN: Static TF may arrive once; replay original audit metadata without restamping TF.
    for (const auto & item : latest_map_) publish_record(item.second);
  }
  struct Record {
    std::string gid;
    geometry_msgs::msg::TransformStamped transform;
    double received_sim_s;
  };
  void refresh_builtin() {
    void * samples[64] = {};
    dds_sample_info_t info[64];
    int count;
    while ((count = dds_take(builtin_, samples, info, 64, 64)) > 0) {
      for (int i=0; i<count; ++i) {
        if (!info[i].valid_data) continue;
        const auto * endpoint = static_cast<dds_builtintopic_endpoint_t *>(samples[i]);
        if (std::string(endpoint->topic_name) != "rt/tf" && std::string(endpoint->topic_name) != "rt/tf_static") continue;
        handle_guids_[info[i].instance_handle] = hex_gid(endpoint->key.v);
      }
      dds_return_loan(builtin_, samples, count);
    }
  }
  void publish_record(const Record & record) {
      const auto & transform = record.transform;
      const auto parent = frame(transform.header.frame_id);
      const auto child = frame(transform.child_frame_id);
      uint64_t handle=0;
      for (size_t i=0;i<8;++i) handle |= static_cast<uint64_t>(std::stoul(record.gid.substr(i*2,2),nullptr,16)) << (i*8);
      const auto resolved = handle_guids_.find(handle);
      const auto gid = resolved == handle_guids_.end() ? record.gid : resolved->second;
      const auto q = transform.transform.rotation;
      const double yaw = std::atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z));
      const auto found = names_.find(gid);
      const std::string owner = found == names_.end() ? "UNKNOWN" : found->second;
      std::ostringstream text;
      text << std::setprecision(17) << "{\"gid\":" << json_string(gid)
           << ",\"raw_gid\":" << json_string(record.gid) << ",\"resolved\":" << (resolved == handle_guids_.end() ? "false" : "true")
           << ",\"owner\":" << json_string(owner) << ",\"parent\":" << json_string(parent)
           << ",\"child\":" << json_string(child) << ",\"source_stamp\":"
           << transform.header.stamp.sec + transform.header.stamp.nanosec*1e-9
           << ",\"receive_sim_s\":" << record.received_sim_s << ",\"transform\":["
           << transform.transform.translation.x << ',' << transform.transform.translation.y << ',' << yaw << "]}";
      std_msgs::msg::String output; output.data = text.str(); publisher_->publish(output);
  }
  void receive(const tf2_msgs::msg::TFMessage::ConstSharedPtr & msg, const rclcpp::MessageInfo & info) {
    for (const auto & transform : msg->transforms) {
      const auto parent = frame(transform.header.frame_id);
      const auto child = frame(transform.child_frame_id);
      if (!((parent == "map" && child == "odom") || (parent == "odom" && child == "base_link"))) continue;
      const auto & source = info.get_rmw_message_info();
      const std::string gid = hex_gid(source.publisher_gid.data);
      Record record{gid, transform, now().seconds()};
      if (parent == "map") latest_map_[gid] = record;
      // ZH: 图发现由定时器更新，避免每条高频 TF 都查询整个 ROS 图。
      // EN: Refresh graph discovery on the timer rather than querying it on every high-rate TF.
      refresh_builtin();
      publish_record(record);
    }
  }
  std::map<std::string, std::string> names_;
  dds_entity_t builtin_;
  std::map<uint64_t, std::string> handle_guids_;
  std::map<std::string, Record> latest_map_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_, static_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AuthorityAudit>());
  rclcpp::shutdown(); return 0;
}
