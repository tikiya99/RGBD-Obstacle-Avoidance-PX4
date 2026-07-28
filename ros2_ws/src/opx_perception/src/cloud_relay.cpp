// opx_perception/cloud_relay.cpp
//
// Normalizes any incoming PointCloud2 into the stack's contract topic /opx/cloud:
//   - overrides header.frame_id (gz bridges and the depthai driver emit frame names
//     that don't match our TF tree)
//   - optional stride decimation to keep planner ingest cheap on the Jetson
//
// in : ~/input   (remapped: gz-bridged cloud in SITL, /oak/points on hardware)
// out: /opx/cloud

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class CloudRelay : public rclcpp::Node
{
public:
  CloudRelay() : Node("opx_cloud_relay")
  {
    frame_id_ = declare_parameter("frame_id", "camera_optical");
    stride_   = declare_parameter("stride", 1);   // planner has its own stride too

    // RELIABLE on purpose for the output: multi-MB clouds fragment into ~75 UDP
    // datagrams and best-effort loses all of them on default kernel buffers
    // (rmem_max 208K). Reliable retransmits recover the drops with no sysctl
    // tuning needed.
    auto pub_qos = rclcpp::QoS(2).reliable();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/opx/cloud", pub_qos);

    // Input QoS must match whatever upstream actually publishes, not the
    // output's. SITL's gz_cloud_source happens to publish reliable, but
    // depth_image_proc's PointCloudXyzNode (real OAK-D Pro pipeline) publishes
    // best-effort — a reliable subscriber there is simply incompatible in DDS
    // and silently receives nothing.
    auto sub_qos = rclcpp::SensorDataQoS();
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "input", sub_qos,
      std::bind(&CloudRelay::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "cloud_relay: input -> /opx/cloud, frame_id='%s', stride=%d",
                frame_id_.c_str(), stride_);
  }

private:
  void onCloud(sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (stride_ <= 1) {                       // cheap path: just fix the frame
      msg->header.frame_id = frame_id_;
      pub_->publish(*msg);
      return;
    }
    sensor_msgs::msg::PointCloud2 out;
    out.header = msg->header;
    out.header.frame_id = frame_id_;
    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    const size_t n = size_t(msg->width) * msg->height;
    mod.resize((n + stride_ - 1) / stride_);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
    sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"), oz(out, "z");
    size_t kept = 0;
    for (size_t i = 0; i < n; i += stride_, ix += stride_, iy += stride_, iz += stride_) {
      *ox = *ix; *oy = *iy; *oz = *iz;
      ++ox; ++oy; ++oz; ++kept;
    }
    mod.resize(kept);
    out.height = 1;
    out.width = kept;
    out.is_dense = false;
    pub_->publish(out);
  }

  std::string frame_id_;
  int stride_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudRelay>());
  rclcpp::shutdown();
  return 0;
}
