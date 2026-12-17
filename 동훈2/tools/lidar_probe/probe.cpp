#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <rmw/rmw.h>
#include <iostream>
#include <iomanip>

using Cloud = sensor_msgs::msg::PointCloud2;
using Mono = std::chrono::steady_clock;
template<class T> int64_t ns(T t) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("porter_lidar_timing");
  int lost = 0;
  rclcpp::SubscriptionOptions opts;
  opts.event_callbacks.message_lost_callback =
    [&](rclcpp::QOSMessageLostInfo & e){ lost = e.total_count; };
  std::cerr << rmw_get_implementation_identifier() << '\n';
  std::cout << "mono,wall,stamp,nsec,source,received,seq,rxseq,gid,bytes,points,lost,pubs\n";
  auto sub = node->create_subscription<Cloud>("/lidar/points",
    rclcpp::SensorDataQoS().keep_last(16),
    [&](Cloud::ConstSharedPtr m, const rclcpp::MessageInfo &info){
      auto now = ns(Mono::now());
      auto wall = ns(std::chrono::system_clock::now());
      const auto &i = info.get_rmw_message_info();
      auto s = m->header.stamp;
      std::cout << now << ',' << wall << ',' << s.sec*1000000000LL+s.nanosec
        << ',' << s.nanosec << ',' << i.source_timestamp << ',' << i.received_timestamp
        << ',' << i.publication_sequence_number << ',' << i.reception_sequence_number << ',';
      for (auto b : i.publisher_gid.data)
        std::cout << std::hex << std::setw(2) << std::setfill('0') << unsigned(b);
      std::cout << std::dec << ',' << m->data.size() << ',' << m->width*m->height
        << ',' << lost << ',' << node->count_publishers("/lidar/points") << '\n';
    }, opts);
  auto timer = node->create_wall_timer(std::chrono::seconds(argc>1?std::stoi(argv[1]):60),
    []{rclcpp::shutdown();});
  rclcpp::spin(node);
}
