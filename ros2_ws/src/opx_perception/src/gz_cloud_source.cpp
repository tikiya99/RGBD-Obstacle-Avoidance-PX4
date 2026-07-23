// opx_perception/gz_cloud_source.cpp  (SITL only)
//
// Subscribes to the Gazebo depth-camera point cloud over *gz-transport*
// (in-process, no DDS) and republishes a decimated sensor_msgs/PointCloud2 on
// /opx/cloud.
//
// Why not ros_gz_bridge? The bridged cloud is ~5 MB per sample; messages that
// size fragment into dozens of UDP datagrams and die on stock kernel buffers /
// multi-interface DDS setups (see WALKTHROUGH "SITL transport war story").
// Decimating *before* the ROS hop keeps the DDS message small enough to be
// boring, and gz-transport itself (TCP) is reliable regardless.
//
// out: /opx/cloud (sensor_msgs/PointCloud2, frame_id + stride from params,
//      stamped with gz sim time — the SITL stack runs on use_sim_time)

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/pointcloud_packed.pb.h>

#include <cstring>
#include <mutex>

class GzCloudSource : public rclcpp::Node
{
public:
  GzCloudSource() : Node("opx_gz_cloud_source")
  {
    gz_topic_ = declare_parameter("gz_topic", "/depth_camera/points");
    frame_id_ = declare_parameter("frame_id", "camera_optical");
    stride_   = declare_parameter("stride", 4);
    max_rate_ = declare_parameter("max_rate", 10.0);   // [Hz] republish cap
    max_range_ = declare_parameter("max_range", 10.5); // drop points beyond this

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/opx/cloud",
                                                           rclcpp::QoS(2).reliable());

    if (!gz_node_.Subscribe(gz_topic_, &GzCloudSource::onGzCloud, this)) {
      RCLCPP_FATAL(get_logger(), "failed to subscribe to gz topic '%s'", gz_topic_.c_str());
      throw std::runtime_error("gz subscribe failed");
    }
    RCLCPP_INFO(get_logger(), "gz_cloud_source: %s -> /opx/cloud (frame '%s', stride %d)",
                gz_topic_.c_str(), frame_id_.c_str(), stride_);
  }

private:
  void onGzCloud(const gz::msgs::PointCloudPacked& msg)
  {
    // Rate cap: the sensor may render faster than the planner needs; extra
    // frames are pure CPU burn all the way down the pipeline.
    const double stamp = msg.header().stamp().sec() + 1e-9 * msg.header().stamp().nsec();
    if (stamp - last_pub_ < 1.0 / max_rate_) return;
    last_pub_ = stamp;

    // Locate x/y/z float32 offsets in the packed layout.
    int ox = -1, oy = -1, oz = -1;
    for (const auto& f : msg.field()) {
      if (f.datatype() != gz::msgs::PointCloudPacked::Field::FLOAT32) continue;
      if (f.name() == "x") ox = f.offset();
      else if (f.name() == "y") oy = f.offset();
      else if (f.name() == "z") oz = f.offset();
    }
    if (ox < 0 || oy < 0 || oz < 0) {
      RCLCPP_WARN_ONCE(get_logger(), "cloud has no float32 x/y/z fields");
      return;
    }

    const size_t n = size_t(msg.width()) * msg.height();
    const size_t step = msg.point_step();
    const char* data = msg.data().data();
    if (msg.data().size() < n * step) return;

    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp.sec = msg.header().stamp().sec();
    out.header.stamp.nanosec = msg.header().stamp().nsec();
    out.header.frame_id = frame_id_;
    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize((n + stride_ - 1) / stride_);
    sensor_msgs::PointCloud2Iterator<float> it_x(out, "x"), it_y(out, "y"), it_z(out, "z");

    // Keep only finite in-range returns: inf/far points bloat the message,
    // confuse RViz, and carry no information the planner uses (it clears
    // free space along real returns; capped-range rays cover the rest).
    const float max_r2 = (float)(max_range_ * max_range_);
    size_t kept = 0;
    for (size_t i = 0; i < n; i += stride_) {
      const char* p = data + i * step;
      float x, y, z;
      std::memcpy(&x, p + ox, 4);
      std::memcpy(&y, p + oy, 4);
      std::memcpy(&z, p + oz, 4);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      if (x*x + y*y + z*z > max_r2) continue;
      *it_x = x; *it_y = y; *it_z = z;
      ++it_x; ++it_y; ++it_z; ++kept;
    }
    mod.resize(kept);
    out.height = 1;
    out.width = kept;
    out.is_dense = false;
    pub_->publish(out);
  }

  std::string gz_topic_, frame_id_;
  int stride_;
  double max_rate_, max_range_;
  double last_pub_ = -1e9;
  gz::transport::Node gz_node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GzCloudSource>());
  rclcpp::shutdown();
  return 0;
}
