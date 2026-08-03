// opx_control/mission_node.cpp
//
// PX4 offboard mission controller (uXRCE-DDS).
//
//   PX4 out (best-effort): /fmu/out/vehicle_local_position, /fmu/out/vehicle_status,
//                          /fmu/out/vehicle_attitude
//   PX4 in : /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint,
//            /fmu/in/vehicle_command
//   ROS out: /opx/odom (ENU map), TF map->base_link, /opx/goal (current mission leg)
//   ROS in : /opx/path (from opx_planner; empty path == hold position)
//
// FSM: WAIT_FCU -> ARM_OFFBOARD (SITL only) -> TAKEOFF -> MISSION -> LAND -> DONE
//
// The whole mission is flown in OFFBOARD: each GPS waypoint from the mission YAML
// is converted to a local ENU goal; the planner returns a collision-free path; a
// lookahead carrot on that path becomes the PX4 TrajectorySetpoint (converted to
// NED). Yaw always faces the direction of travel so the forward depth camera looks
// where the drone is going.
//
// All NED<->ENU / FRD<->FLU / GPS->local conversions live in this file and nowhere
// else in the stack.

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

using namespace px4_msgs::msg;
using Vec3 = Eigen::Vector3d;

namespace {
constexpr double DEG2RAD = M_PI / 180.0;
constexpr double R_EARTH = 6371000.0;

// NED <-> ENU swap (involutory): [n,e,d] <-> [e,n,-d]
inline Vec3 nedToEnu(const Vec3& v) { return {v.y(), v.x(), -v.z()}; }
inline Vec3 enuToNed(const Vec3& v) { return {v.y(), v.x(), -v.z()}; }
inline double yawNedToEnu(double y) { return M_PI_2 - y; }
inline double yawEnuToNed(double y) { return M_PI_2 - y; }

struct GpsWp { double lat, lon, alt; };
}  // namespace

class MissionNode : public rclcpp::Node
{
  enum class State { WAIT_FCU, ARM_OFFBOARD, TAKEOFF, MISSION, LAND, DONE };

public:
  MissionNode() : Node("opx_mission"), tf_bcast_(this)
  {
    mission_file_    = declare_parameter("mission_file", "");
    auto_arm_        = declare_parameter("auto_arm", false);      // true only in SITL
    takeoff_alt_     = declare_parameter("takeoff_altitude", 3.0);
    accept_radius_   = declare_parameter("acceptance_radius", 1.2);
    accept_alt_      = declare_parameter("acceptance_alt", 1.0);
    lookahead_       = declare_parameter("lookahead", 1.6);       // carrot distance [m]
    path_timeout_    = declare_parameter("path_timeout", 1.5);    // [s] stale path -> hold
    land_at_end_     = declare_parameter("land_at_end", true);

    loadMission();

    // PX4 publishes best-effort; match it on subscriptions.
    auto be = rclcpp::QoS(5).best_effort().durability_volatile();
    // PX4 message-versioning appends "_v1" to the live topic name once a
    // message's wire format is versioned (confirmed on real hardware running
    // PX4 v1.17.0: the plain names exist in the graph but have zero live
    // publishers, only the _v1 variants carry data). Re-check with
    // `ros2 topic info /fmu/out/<name> --verbose` if this stops working
    // against a different firmware version.
    lpos_sub_ = create_subscription<VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", be,
      [this](VehicleLocalPosition::SharedPtr m) { lpos_ = *m; have_lpos_ = true; });
    status_sub_ = create_subscription<VehicleStatus>(
      "/fmu/out/vehicle_status_v1", be,
      [this](VehicleStatus::SharedPtr m) { status_ = *m; have_status_ = true; });
    att_sub_ = create_subscription<VehicleAttitude>(
      "/fmu/out/vehicle_attitude", be,
      [this](VehicleAttitude::SharedPtr m) { att_ = *m; have_att_ = true; });
    angvel_sub_ = create_subscription<VehicleAngularVelocity>(
      "/fmu/out/vehicle_angular_velocity", be,
      [this](VehicleAngularVelocity::SharedPtr m) { angvel_ = *m; });

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/opx/path", 10, [this](nav_msgs::msg::Path::SharedPtr m) {
        path_.clear();
        for (const auto& ps : m->poses)
          path_.push_back({ps.pose.position.x, ps.pose.position.y, ps.pose.position.z});
        path_stamp_ = get_clock()->now().seconds();
      });

    ocm_pub_  = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
    tsp_pub_  = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
    cmd_pub_  = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/opx/odom", 10);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/opx/goal", 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(20),   // 50 Hz
                               std::bind(&MissionNode::tick, this));

    RCLCPP_INFO(get_logger(), "opx_mission up: %zu GPS waypoints, auto_arm=%d, takeoff=%.1fm",
                gps_wps_.size(), (int)auto_arm_, takeoff_alt_);
  }

private:
  // ---------------- mission ----------------

  void loadMission()
  {
    if (mission_file_.empty()) {
      RCLCPP_ERROR(get_logger(), "no mission_file parameter set!");
      return;
    }
    // A QGroundControl .plan is JSON, and JSON is a subset of YAML, so the same
    // yaml-cpp loader parses both. Dispatch on extension.
    const bool is_plan = mission_file_.size() > 5 &&
        mission_file_.compare(mission_file_.size() - 5, 5, ".plan") == 0;
    if (is_plan) loadQgcPlan();
    else         loadYaml();
  }

  void loadYaml()
  {
    const YAML::Node y = YAML::LoadFile(mission_file_);
    if (y["takeoff_altitude"]) takeoff_alt_  = y["takeoff_altitude"].as<double>();
    if (y["acceptance_radius"]) accept_radius_ = y["acceptance_radius"].as<double>();
    if (y["land_at_end"]) land_at_end_ = y["land_at_end"].as<bool>();
    for (const auto& w : y["waypoints"])
      gps_wps_.push_back({w["lat"].as<double>(), w["lon"].as<double>(), w["alt"].as<double>()});
  }

  // Parse a QGroundControl .plan. We honour the mission-item commands we can
  // fly in OFFBOARD: TAKEOFF(22) sets takeoff altitude, WAYPOINT(16) becomes a
  // GPS goal, LAND(21) becomes the final goal (flown at cruise alt) plus a
  // land-at-end. params[4]=lat, params[5]=lon, params[6]=alt (frame 3 =
  // MAV_FRAME_GLOBAL_RELATIVE_ALT, so alt is relative to home — matches us).
  void loadQgcPlan()
  {
    const YAML::Node root = YAML::LoadFile(mission_file_);
    const YAML::Node mission = root["mission"];
    if (!mission || !mission["items"]) {
      RCLCPP_ERROR(get_logger(), "'%s' is not a QGC plan (no mission.items)",
                   mission_file_.c_str());
      return;
    }
    if (mission["plannedHomePosition"]) {
      const auto h = mission["plannedHomePosition"];
      RCLCPP_INFO(get_logger(), "plan home: %.7f, %.7f (world origin must match)",
                  h[0].as<double>(), h[1].as<double>());
    }

    land_at_end_ = false;
    double cruise_alt = takeoff_alt_;
    for (const auto& item : mission["items"]) {
      if (!item["command"] || !item["params"]) continue;
      const int cmd = item["command"].as<int>();
      const auto p = item["params"];
      auto num = [&](int i) { return p[i] && !p[i].IsNull() ? p[i].as<double>() : 0.0; };
      const double lat = num(4), lon = num(5), alt = num(6);

      switch (cmd) {
        case 22:  // NAV_TAKEOFF — sets climb altitude; drone lifts off in place
          if (alt > 0.1) { takeoff_alt_ = alt; cruise_alt = alt; }
          break;
        case 16:  // NAV_WAYPOINT
          cruise_alt = alt > 0.1 ? alt : cruise_alt;
          gps_wps_.push_back({lat, lon, cruise_alt});
          break;
        case 21:  // NAV_LAND — fly to the spot at cruise alt, then land there
          gps_wps_.push_back({lat, lon, cruise_alt});
          land_at_end_ = true;
          break;
        default:
          RCLCPP_WARN(get_logger(), "plan item cmd %d not supported in offboard, skipping", cmd);
      }
    }
    RCLCPP_INFO(get_logger(), "loaded QGC plan: %zu goal(s), takeoff %.1f m, land_at_end=%d",
                gps_wps_.size(), takeoff_alt_, (int)land_at_end_);
  }

  // Equirectangular GPS -> local ENU around the PX4 local-position reference.
  Vec3 gpsToEnu(const GpsWp& w) const
  {
    const double north = (w.lat - lpos_.ref_lat) * DEG2RAD * R_EARTH;
    const double east  = (w.lon - lpos_.ref_lon) * DEG2RAD * R_EARTH *
                         std::cos(lpos_.ref_lat * DEG2RAD);
    return {east, north, w.alt};   // alt is relative to home
  }

  // ---------------- PX4 helpers ----------------

  uint64_t nowUs() { return uint64_t(get_clock()->now().nanoseconds() / 1000); }

  void sendCommand(uint16_t cmd, float p1 = 0.f, float p2 = 0.f)
  {
    VehicleCommand m{};
    m.command = cmd;
    m.param1 = p1;
    m.param2 = p2;
    m.target_system = status_.system_id;
    m.target_component = 1;
    m.source_system = status_.system_id;
    m.source_component = 1;
    m.from_external = true;
    m.timestamp = nowUs();
    cmd_pub_->publish(m);
  }

  // `pos_map` is in the ground-referenced map frame (z=0 at the takeoff
  // surface). PX4's EKF local origin sits wherever the baro initialized —
  // often 1-2 m above the actual ground — so the offset is added back here,
  // at the only place where our frame meets PX4's.
  void publishOffboardSetpoint(const Vec3& pos_map, double yaw_enu)
  {
    OffboardControlMode ocm{};
    ocm.position = true;
    ocm.timestamp = nowUs();
    ocm_pub_->publish(ocm);

    const Vec3 ned = enuToNed(pos_map + Vec3(0, 0, z_off_));
    TrajectorySetpoint sp{};
    sp.position = {(float)ned.x(), (float)ned.y(), (float)ned.z()};
    sp.velocity = {NAN, NAN, NAN};
    sp.acceleration = {NAN, NAN, NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = (float)yawEnuToNed(yaw_enu);
    sp.yawspeed = NAN;
    sp.timestamp = nowUs();
    tsp_pub_->publish(sp);
  }

  Vec3 posEnu() const { return nedToEnu(Vec3(lpos_.x, lpos_.y, lpos_.z)); }
  // Ground-referenced position: the frame everything in /opx uses.
  Vec3 posMap() const { Vec3 p = posEnu(); p.z() -= z_off_; return p; }

  bool armed()    const { return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED; }
  bool offboard() const { return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD; }

  // ---------------- odometry / TF out ----------------

  void publishOdom()
  {
    // Full attitude (roll/pitch matter: the camera cloud is transformed through
    // this TF, and 15 deg of tilt at 5 m range is >1 m of obstacle error).
    const Eigen::Quaterniond q_ned_frd(att_.q[0], att_.q[1], att_.q[2], att_.q[3]);
    Eigen::Matrix3d M;             // NED->ENU axis swap
    M << 0, 1, 0,
         1, 0, 0,
         0, 0, -1;
    Eigen::Matrix3d F = Eigen::Vector3d(1, -1, -1).asDiagonal();  // FRD->FLU
    const Eigen::Quaterniond q_enu_flu(M * q_ned_frd.toRotationMatrix() * F);

    const Vec3 p = posMap();
    const Vec3 v = nedToEnu(Vec3(lpos_.vx, lpos_.vy, lpos_.vz));
    const auto stamp = get_clock()->now();

    nav_msgs::msg::Odometry od;
    od.header.stamp = stamp;
    od.header.frame_id = "map";
    od.child_frame_id = "base_link";
    od.pose.pose.position.x = p.x();
    od.pose.pose.position.y = p.y();
    od.pose.pose.position.z = p.z();
    od.pose.pose.orientation.w = q_enu_flu.w();
    od.pose.pose.orientation.x = q_enu_flu.x();
    od.pose.pose.orientation.y = q_enu_flu.y();
    od.pose.pose.orientation.z = q_enu_flu.z();
    od.twist.twist.linear.x = v.x();
    od.twist.twist.linear.y = v.y();
    od.twist.twist.linear.z = v.z();
    // body rates FRD -> FLU: (p, -q, -r). The planner gates map insertion on
    // angular.z so clouds captured mid-rotation don't smear the map.
    od.twist.twist.angular.x = angvel_.xyz[0];
    od.twist.twist.angular.y = -angvel_.xyz[1];
    od.twist.twist.angular.z = -angvel_.xyz[2];
    odom_pub_->publish(od);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = od.header;
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = p.x();
    tf.transform.translation.y = p.y();
    tf.transform.translation.z = p.z();
    tf.transform.rotation = od.pose.pose.orientation;
    tf_bcast_.sendTransform(tf);
  }

  // ---------------- path tracking ----------------

  // Carrot point `lookahead_` metres ahead of the closest point on the path.
  bool carrot(Vec3& out) const
  {
    if (path_.size() < 2) {
      if (path_.size() == 1) { out = path_[0]; return true; }
      return false;
    }
    const Vec3 p = posMap();
    size_t best_i = 0; double best_t = 0.0, best_d = 1e18;
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
      const Vec3 a = path_[i], b = path_[i+1], ab = b - a;
      const double L2 = ab.squaredNorm();
      const double t = L2 > 1e-9 ? std::clamp((p - a).dot(ab) / L2, 0.0, 1.0) : 0.0;
      const double d = (a + ab * t - p).squaredNorm();
      if (d < best_d) { best_d = d; best_i = i; best_t = t; }
    }
    double remain = lookahead_;
    Vec3 cur = path_[best_i] + (path_[best_i+1] - path_[best_i]) * best_t;
    for (size_t i = best_i; i + 1 < path_.size(); ++i) {
      const Vec3 seg_end = path_[i+1];
      const double seg = (seg_end - cur).norm();
      if (seg >= remain) {
        out = cur + (seg_end - cur).normalized() * remain;
        return true;
      }
      remain -= seg;
      cur = seg_end;
    }
    out = path_.back();
    return true;
  }

  // ---------------- FSM ----------------

  void tick()
  {
    if (!have_lpos_ || !have_status_ || !have_att_) return;
    publishOdom();

    switch (state_) {
      case State::WAIT_FCU: {
        if (!lpos_.xy_valid || !lpos_.xy_global) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "waiting for valid global/local position...");
          break;
        }
        // Convert the GPS mission now that the local-position reference is known.
        // Waypoint z stays alt-relative-to-ground; the map frame is ground-
        // referenced by subtracting the EKF's z offset at the home position.
        wps_enu_.clear();
        for (const auto& w : gps_wps_) wps_enu_.push_back(gpsToEnu(w));
        z_off_ = posEnu().z();
        home_enu_ = posMap();          // z ~= 0 by construction
        hold_ = home_enu_;
        RCLCPP_INFO(get_logger(),
                    "FCU ready. home map (%.1f, %.1f), EKF z-offset %.2f m, ref (%.6f, %.6f)",
                    home_enu_.x(), home_enu_.y(), z_off_, lpos_.ref_lat, lpos_.ref_lon);
        state_ = State::ARM_OFFBOARD;
        state_enter_ = get_clock()->now().seconds();
        break;
      }

      case State::ARM_OFFBOARD: {
        // Keep streaming setpoints — PX4 requires a setpoint stream before OFFBOARD.
        publishOffboardSetpoint(hold_, yawEnu());
        const double t = get_clock()->now().seconds();
        if (armed() && offboard()) {
          takeoff_target_ = home_enu_ + Vec3(0, 0, takeoff_alt_);
          RCLCPP_INFO(get_logger(), "armed + OFFBOARD -> TAKEOFF to %.1f m", takeoff_alt_);
          state_ = State::TAKEOFF;
          break;
        }
        if (auto_arm_ && t - state_enter_ > 1.5 && t - last_cmd_ > 1.0) {
          // SITL convenience: request OFFBOARD then arm, retry each second.
          sendCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.f, 6.f);   // PX4 custom mode 6 = OFFBOARD
          sendCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f);
          last_cmd_ = t;
        } else if (!auto_arm_) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                               "streaming setpoints — pilot: switch to OFFBOARD and arm");
        }
        break;
      }

      case State::TAKEOFF: {
        publishOffboardSetpoint(takeoff_target_, yawEnu());
        if ((posMap() - takeoff_target_).norm() < 0.5) {
          RCLCPP_INFO(get_logger(), "takeoff complete -> MISSION (%zu waypoints)", wps_enu_.size());
          wp_i_ = 0;
          state_ = State::MISSION;
        }
        break;
      }

      case State::MISSION: {
        if (wp_i_ >= wps_enu_.size()) {
          state_ = land_at_end_ ? State::LAND : State::DONE;
          if (state_ == State::LAND)
            RCLCPP_INFO(get_logger(), "mission complete -> LAND");
          break;
        }
        const Vec3& wp = wps_enu_[wp_i_];
        publishGoal(wp);

        const Vec3 p = posMap();
        const double dxy = std::hypot(wp.x() - p.x(), wp.y() - p.y());
        if (dxy < accept_radius_ && std::abs(wp.z() - p.z()) < accept_alt_) {
          RCLCPP_INFO(get_logger(), "waypoint %zu/%zu reached", wp_i_ + 1, wps_enu_.size());
          ++wp_i_;
          break;
        }

        const bool path_fresh =
          get_clock()->now().seconds() - path_stamp_ < path_timeout_;
        Vec3 c;
        if (path_fresh && carrot(c)) {
          // Face the direction of travel so the depth camera sees the way ahead.
          const double dx = c.x() - p.x(), dy = c.y() - p.y();
          if (std::hypot(dx, dy) > 0.3) { target_yaw_ = std::atan2(dy, dx); target_yaw_init_ = true; }

          // TURN BEFORE MOVING: PX4 translates toward the position setpoint
          // regardless of yaw, so on sharp heading changes (e.g. at waypoint
          // switches) the drone would accelerate into space the camera has
          // never seen — that is exactly how it hit a pillar in SITL run 7.
          // Hold position and yaw first; advance only when roughly aligned.
          const double heading_enu = yawNedToEnu(lpos_.heading);
          double yaw_err = target_yaw_ - heading_enu;
          while (yaw_err > M_PI) yaw_err -= 2 * M_PI;
          while (yaw_err < -M_PI) yaw_err += 2 * M_PI;
          if (target_yaw_init_ && std::abs(yaw_err) > 0.6) {
            if (!aligning_) { aligning_ = true; align_pos_ = p; }
            publishOffboardSetpoint(align_pos_, yawEnu());   // slewed rotation in place
            break;
          }
          aligning_ = false;

          hold_ = c;                       // freeze here if the path goes away
          holding_ = false;
          publishOffboardSetpoint(c, yawEnu());
        } else {
          if (!holding_) {
            holding_ = true;
            RCLCPP_WARN(get_logger(), "no valid path — holding position");
          }
          publishOffboardSetpoint(hold_, yawEnu());
        }
        break;
      }

      case State::LAND: {
        if (!land_sent_) {
          sendCommand(VehicleCommand::VEHICLE_CMD_NAV_LAND);
          land_sent_ = true;
        }
        if (!armed()) {
          RCLCPP_INFO(get_logger(), "landed & disarmed — mission DONE");
          state_ = State::DONE;
        }
        break;
      }

      case State::DONE:
        break;
    }
  }

  // Slew-rate-limited yaw command: raw carrot-chasing yaw jitters at every
  // replan, the PX4 yaw controller chases it, and the resulting body rates
  // both starve the planner's map-insertion gate and smear the camera.
  double yawEnu()
  {
    const double tgt = target_yaw_init_ ? target_yaw_ : yawNedToEnu(lpos_.heading);
    if (!cmd_yaw_init_) { cmd_yaw_ = tgt; cmd_yaw_init_ = true; }
    double err = tgt - cmd_yaw_;
    while (err > M_PI) err -= 2 * M_PI;
    while (err < -M_PI) err += 2 * M_PI;
    const double max_step = 0.9 * 0.02;   // 0.9 rad/s at the 50 Hz tick
    cmd_yaw_ += std::clamp(err, -max_step, max_step);
    return cmd_yaw_;
  }

  void publishGoal(const Vec3& g)
  {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "map";
    ps.header.stamp = get_clock()->now();
    ps.pose.position.x = g.x();
    ps.pose.position.y = g.y();
    ps.pose.position.z = g.z();
    ps.pose.orientation.w = 1.0;
    goal_pub_->publish(ps);
  }

  // ---------------- members ----------------
  std::string mission_file_;
  bool auto_arm_, land_at_end_;
  double takeoff_alt_, accept_radius_, accept_alt_, lookahead_, path_timeout_;

  std::vector<GpsWp> gps_wps_;
  std::vector<Vec3> wps_enu_;
  size_t wp_i_ = 0;

  VehicleLocalPosition lpos_;
  VehicleStatus status_;
  VehicleAttitude att_;
  VehicleAngularVelocity angvel_{};
  bool have_lpos_ = false, have_status_ = false, have_att_ = false;

  std::vector<Vec3> path_;
  double path_stamp_ = -1e9;

  State state_ = State::WAIT_FCU;
  double state_enter_ = 0.0, last_cmd_ = 0.0;
  Vec3 home_enu_{0, 0, 0}, takeoff_target_{0, 0, 0}, hold_{0, 0, 0};
  double target_yaw_ = 0.0;
  double cmd_yaw_ = 0.0;
  bool cmd_yaw_init_ = false;
  double z_off_ = 0.0;      // EKF local z at the home position (map frame shift)
  bool target_yaw_init_ = false;
  bool holding_ = false, land_sent_ = false;
  bool aligning_ = false;
  Vec3 align_pos_{0, 0, 0};

  tf2_ros::TransformBroadcaster tf_bcast_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr lpos_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<VehicleAttitude>::SharedPtr att_sub_;
  rclcpp::Subscription<VehicleAngularVelocity>::SharedPtr angvel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<OffboardControlMode>::SharedPtr ocm_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr tsp_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
