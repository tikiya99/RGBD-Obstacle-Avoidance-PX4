// opx_planner/planner_node.cpp
//
// Rolling 3-D voxel occupancy map + A* local planner.
//
//  in : /opx/cloud (sensor_msgs/PointCloud2, any TF-resolvable frame)
//       /opx/odom  (nav_msgs/Odometry, map frame, ENU)
//       /opx/goal  (geometry_msgs/PoseStamped, map frame) — current mission segment goal
//  out: /opx/path      (nav_msgs/Path, map frame) — empty path means "no safe route, hold"
//       /opx/map_cloud (sensor_msgs/PointCloud2)  — occupied voxel centers, for RViz
//
// The map is a sparse voxel hash in world (map-frame) coordinates. Voxels expire
// after `persistence` seconds and are pruned outside a box around the drone, which
// is what makes the map "rolling". Collision checks inflate obstacles by
// `robot_radius` using a precomputed sphere of voxel offsets.
//
// Replanning runs at `replan_rate`. A straight-line shortcut is tried first; A*
// (26-connected) runs only when the direct line is blocked. The A* goal is the
// mission goal projected into the local box, so long GPS legs are consumed
// incrementally as the map rolls forward.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Dense>

#include <unordered_map>
#include <queue>
#include <vector>
#include <cmath>
#include <algorithm>

using Vec3 = Eigen::Vector3d;

namespace {

// Pack signed voxel indices (21 bits each) into one int64 hash key.
inline int64_t vkey(int ix, int iy, int iz)
{
  constexpr int64_t OFF = 1 << 20;                // allow negatives
  return ((int64_t)(ix + OFF) << 42) | ((int64_t)(iy + OFF) << 21) | (int64_t)(iz + OFF);
}

struct Voxel {
  uint8_t hits = 0;
  double last_seen = 0.0;
};

struct AStarNode {
  int64_t key;
  float f;
  bool operator>(const AStarNode& o) const { return f > o.f; }
};

}  // namespace

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode() : Node("opx_planner"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    voxel_          = declare_parameter("voxel_size", 0.20);
    map_half_xy_    = declare_parameter("map_half_xy", 12.0);   // rolling box half-extent [m]
    map_half_z_     = declare_parameter("map_half_z", 5.0);
    robot_radius_   = declare_parameter("robot_radius", 0.6);   // inflation [m]
    min_range_      = declare_parameter("min_range", 0.35);     // depth clip [m]
    max_range_      = declare_parameter("max_range", 8.0);
    persistence_    = declare_parameter("persistence", 10.0);   // voxel lifetime [s]
    // Don't ingest clouds captured while yawing fast: TF-vs-render timing skew
    // smears obstacles by ~0.3 m per 2 deg of error at 8 m range, and those
    // phantom voxels caused runaway detours in SITL.
    max_insert_yawrate_ = declare_parameter("max_insert_yawrate", 1.2);  // [rad/s] (cmd yaw slews at 0.9)
    min_hits_       = declare_parameter("min_hits", 2);         // noise gate
    point_stride_   = declare_parameter("point_stride", 4);     // cloud decimation
    replan_rate_    = declare_parameter("replan_rate", 2.0);    // [Hz]
    min_flight_alt_ = declare_parameter("min_flight_alt", 0.8); // A* floor, map z [m]
    max_flight_alt_ = declare_parameter("max_flight_alt", 12.0);
    max_expansions_ = declare_parameter("max_expansions", 300000);
    // Points below this map-z are terrain, not obstacles — mapping the ground
    // plane floods the voxel grid and starves A*. min_flight_alt keeps the
    // drone off the deck. NOTE: assumes locally flat terrain (fine for SITL and
    // field tests at constant AGL); revisit for mountains.
    ground_filter_z_  = declare_parameter("ground_filter_z", 0.35);
    // ALSO reject anything this far below the drone: the EKF z wanders ~1 m,
    // which lifts the physical ground above any absolute cutoff and paints a
    // phantom obstacle carpet along the flight path (bag analysis: 3.9k voxels
    // within 3 m of the drone). Relative filtering tracks the wander.
    rel_ground_clear_ = declare_parameter("rel_ground_clearance", 1.3);
    // >1 makes A* greedy: hugely fewer expansions, slightly suboptimal paths
    // (fine — we shortcut-smooth afterwards).
    heuristic_weight_ = declare_parameter("heuristic_weight", 1.8);
    // Raycast free-space clearing (NavRL-style dynamic map): voxels a camera
    // ray passes THROUGH are demoted, so moved obstacles vanish within a few
    // frames instead of waiting out `persistence`. clear_stride subsamples the
    // rays to keep it cheap. Limitation: rays with no return at all (inf) have
    // no recoverable direction, so open-sky backgrounds rely on persistence.
    raycast_clear_ = declare_parameter("raycast_clear", true);
    clear_stride_  = declare_parameter("clear_stride", 3);

    buildInflationOffsets();

    // RELIABLE to match cloud_relay: large clouds don't survive best-effort
    // UDP fragmentation on stock kernel buffers (see opx_perception).
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/opx/cloud", rclcpp::QoS(2).reliable(),
      std::bind(&PlannerNode::onCloud, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/opx/odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {
        odom_ = *m;
        have_odom_ = true;
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/opx/goal", 10, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
        goal_ = *m;
        have_goal_ = true;
      });

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/opx/path", 10);
    map_pub_  = create_publisher<sensor_msgs::msg::PointCloud2>("/opx/map_cloud", 1);

    replan_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / replan_rate_),
      std::bind(&PlannerNode::onReplan, this));

    RCLCPP_INFO(get_logger(), "opx_planner up: voxel=%.2fm inflate=%.2fm range=[%.2f,%.1f]m",
                voxel_, robot_radius_, min_range_, max_range_);
  }

private:
  // ---------------- map ----------------

  void buildInflationOffsets()
  {
    const int r = (int)std::ceil(robot_radius_ / voxel_);
    for (int dx = -r; dx <= r; ++dx)
      for (int dy = -r; dy <= r; ++dy)
        for (int dz = -r; dz <= r; ++dz)
          if (std::sqrt(double(dx*dx + dy*dy + dz*dz)) * voxel_ <= robot_radius_)
            infl_.push_back({dx, dy, dz});
  }

  void onCloud(sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!have_odom_) return;
    if (std::abs(odom_.twist.twist.angular.z) > max_insert_yawrate_) return;  // yawing: skip

    Eigen::Isometry3d T;
    try {
      auto tf = tf_buffer_.lookupTransform("map", msg->header.frame_id,
                                           msg->header.stamp,
                                           rclcpp::Duration::from_seconds(0.05));
      T = tf2::transformToEigen(tf);
    } catch (const tf2::TransformException&) {
      try {  // fall back to latest — better slightly-stale than dropped
        auto tf = tf_buffer_.lookupTransform("map", msg->header.frame_id, tf2::TimePointZero);
        T = tf2::transformToEigen(tf);
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF map<-%s failed: %s",
                             msg->header.frame_id.c_str(), e.what());
        return;
      }
    }

    const double now = get_clock()->now().seconds();
    const double drone_z = odom_.pose.pose.position.z;
    const Vec3 cam_origin = T.translation();
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
    const size_t n = size_t(msg->width) * msg->height;
    size_t ray_ctr = 0;
    for (size_t i = 0; i < n; i += point_stride_,
         ix += point_stride_, iy += point_stride_, iz += point_stride_) {
      const float x = *ix, y = *iy, z = *iz;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      const double r2 = double(x)*x + double(y)*y + double(z)*z;
      if (r2 < min_range_*min_range_) continue;
      const double r = std::sqrt(r2);
      const bool hit = r <= max_range_;

      // Free-space carving: the ray reached `r` (capped to max_range), so every
      // voxel before that is currently empty — demote it.
      if (raycast_clear_ && (++ray_ctr % clear_stride_ == 0)) {
        const double reach = std::min(r, max_range_);
        const Vec3 end = T * Vec3(x * reach / r, y * reach / r, z * reach / r);
        clearRay(cam_origin, end);
      }
      if (!hit) continue;

      const Vec3 p = T * Vec3(x, y, z);
      if (p.z() < ground_filter_z_) continue;             // absolute floor
      if (p.z() < drone_z - rel_ground_clear_) continue;  // ground under EKF-z wander
      auto& v = grid_[keyOf(p)];
      v.hits = std::min<int>(v.hits + 1, 10);
      v.last_seen = now;
    }
    last_cloud_time_ = now;
  }

  int64_t keyOf(const Vec3& p) const
  {
    return vkey((int)std::floor(p.x() / voxel_),
                (int)std::floor(p.y() / voxel_),
                (int)std::floor(p.z() / voxel_));
  }

  static void unpack(int64_t k, int& ix, int& iy, int& iz)
  {
    constexpr int64_t OFF = 1 << 20, MASK = (1 << 21) - 1;
    ix = int((k >> 42) & MASK) - OFF;
    iy = int((k >> 21) & MASK) - OFF;
    iz = int(k & MASK) - OFF;
  }

  Vec3 centerOf(int ix, int iy, int iz) const
  { return Vec3((ix + 0.5) * voxel_, (iy + 0.5) * voxel_, (iz + 0.5) * voxel_); }

  bool occupied(int ix, int iy, int iz) const
  {
    auto it = grid_.find(vkey(ix, iy, iz));
    return it != grid_.end() && it->second.hits >= min_hits_;
  }

  // Free = no occupied voxel within robot_radius, and inside altitude band.
  bool isFree(int ix, int iy, int iz) const
  {
    const double z = (iz + 0.5) * voxel_;
    if (z < min_flight_alt_ || z > max_flight_alt_) return false;
    for (const auto& o : infl_)
      if (occupied(ix + o[0], iy + o[1], iz + o[2])) return false;
    return true;
  }

  bool isFree(const Vec3& p) const
  {
    return isFree((int)std::floor(p.x()/voxel_), (int)std::floor(p.y()/voxel_),
                  (int)std::floor(p.z()/voxel_));
  }

  bool lineFree(const Vec3& a, const Vec3& b) const
  {
    const double len = (b - a).norm();
    const int steps = std::max(1, (int)std::ceil(len / (voxel_ * 0.5)));
    for (int i = 0; i <= steps; ++i)
      if (!isFree(a + (b - a) * (double(i) / steps))) return false;
    return true;
  }

  // Demote every voxel strictly between a and b (exclusive of the endpoint
  // voxel and one voxel of margin before it, so surfaces aren't self-erased
  // by grazing rays).
  void clearRay(const Vec3& a, const Vec3& b)
  {
    const Vec3 d = b - a;
    const double len = d.norm();
    if (len < 2 * voxel_) return;
    const int steps = (int)((len - 1.5 * voxel_) / voxel_);
    const Vec3 dir = d / len;
    for (int i = 1; i <= steps; ++i) {
      const Vec3 s = a + dir * (i * voxel_);
      auto it = grid_.find(keyOf(s));
      if (it != grid_.end()) {
        if (it->second.hits <= 1) grid_.erase(it);
        else --it->second.hits;
      }
    }
  }

  void prune(const Vec3& center, double now)
  {
    for (auto it = grid_.begin(); it != grid_.end();) {
      int ix, iy, iz; unpack(it->first, ix, iy, iz);
      const Vec3 c = centerOf(ix, iy, iz);
      const bool stale   = now - it->second.last_seen > persistence_;
      const bool outside = std::abs(c.x() - center.x()) > map_half_xy_ ||
                           std::abs(c.y() - center.y()) > map_half_xy_ ||
                           std::abs(c.z() - center.z()) > map_half_z_;
      it = (stale || outside) ? grid_.erase(it) : std::next(it);
    }
  }

  // ---------------- planning ----------------

  void onReplan()
  {
    if (!have_odom_ || !have_goal_) return;

    const Vec3 pos(odom_.pose.pose.position.x, odom_.pose.pose.position.y,
                   odom_.pose.pose.position.z);
    const Vec3 goal(goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z);
    const double now = get_clock()->now().seconds();

    prune(pos, now);
    publishMapCloud();

    // Project the goal into the rolling box (leave one inflation radius of margin).
    Vec3 local_goal = goal;
    const Vec3 d = goal - pos;
    const double margin = map_half_xy_ - robot_radius_ - voxel_;
    const double zmargin = map_half_z_ - robot_radius_ - voxel_;
    double t = 1.0;
    if (std::abs(d.x()) > 1e-6) t = std::min(t, margin  / std::abs(d.x()));
    if (std::abs(d.y()) > 1e-6) t = std::min(t, margin  / std::abs(d.y()));
    if (std::abs(d.z()) > 1e-6) t = std::min(t, zmargin / std::abs(d.z()));
    local_goal = pos + d * std::max(0.0, t);
    local_goal.z() = std::clamp(local_goal.z(), min_flight_alt_ + voxel_, max_flight_alt_ - voxel_);

    std::vector<Vec3> path;
    const Vec3 start = nudgeFree(pos);
    const Vec3 lg    = nudgeFree(local_goal);

    if (lineFree(start, lg)) {
      path = {start, lg};
    } else if (!aStar(start, lg, path)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "no path to local goal [%.1f %.1f %.1f] — publishing HOLD",
                           lg.x(), lg.y(), lg.z());
      publishPath({});   // empty path == hold
      return;
    }
    shortcut(path);
    publishPath(path);
  }

  // Find the nearest free voxel center around p (spiral outward up to ~2 m).
  Vec3 nudgeFree(const Vec3& p) const
  {
    if (isFree(p)) return p;
    const int R = (int)std::ceil(2.0 / voxel_);
    double best = 1e18; Vec3 bestp = p;
    const int px = (int)std::floor(p.x()/voxel_), py = (int)std::floor(p.y()/voxel_),
              pz = (int)std::floor(p.z()/voxel_);
    for (int r = 1; r <= R; ++r) {
      for (int dx = -r; dx <= r; ++dx)
        for (int dy = -r; dy <= r; ++dy)
          for (int dz = -r; dz <= r; ++dz) {
            if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) continue;  // shell only
            if (!isFree(px+dx, py+dy, pz+dz)) continue;
            const Vec3 c = centerOf(px+dx, py+dy, pz+dz);
            const double dd = (c - p).squaredNorm();
            if (dd < best) { best = dd; bestp = c; }
          }
      if (best < 1e18) return bestp;   // nearest shell that has any free voxel
    }
    return p;  // fully boxed in — A* will fail and we publish HOLD
  }

  bool aStar(const Vec3& start, const Vec3& goal, std::vector<Vec3>& out)
  {
    const int sx = (int)std::floor(start.x()/voxel_), sy = (int)std::floor(start.y()/voxel_),
              sz = (int)std::floor(start.z()/voxel_);
    const int gx = (int)std::floor(goal.x()/voxel_),  gy = (int)std::floor(goal.y()/voxel_),
              gz = (int)std::floor(goal.z()/voxel_);
    const int64_t skey = vkey(sx, sy, sz), gkey = vkey(gx, gy, gz);

    // Search bounds: the FULL rolling map around the drone, expanded to include
    // the goal. A tight corridor box around start->goal cannot represent
    // detours wider than the obstacle (e.g. an 8 m wall dead ahead), which
    // made A* report "no path" even though a lateral route existed.
    const int r_xy = (int)std::floor(map_half_xy_ / voxel_);
    const int lox = std::min(sx - r_xy, gx - 2), hix = std::max(sx + r_xy, gx + 2);
    const int loy = std::min(sy - r_xy, gy - 2), hiy = std::max(sy + r_xy, gy + 2);
    // z-band: around the start/goal altitudes with headroom, not the whole
    // flight envelope — cuts the node count several-fold.
    const int zpad = (int)std::ceil(3.0 / voxel_);
    const int loz = std::max((int)std::floor(min_flight_alt_ / voxel_),
                             std::min(sz, gz) - zpad);
    const int hiz = std::min((int)std::floor(max_flight_alt_ / voxel_),
                             std::max(sz, gz) + zpad);

    auto h = [&](int x, int y, int z) {
      return (float)(std::sqrt(double((x-gx)*(x-gx) + (y-gy)*(y-gy) + (z-gz)*(z-gz))) * voxel_);
    };

    std::unordered_map<int64_t, float> g;
    std::unordered_map<int64_t, int64_t> parent;
    std::unordered_map<int64_t, int8_t> free_cache;
    auto freeCached = [&](int x, int y, int z) {
      const int64_t k = vkey(x, y, z);
      auto it = free_cache.find(k);
      if (it != free_cache.end()) return it->second != 0;
      const bool f = isFree(x, y, z);
      free_cache[k] = f;
      return f;
    };

    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open;
    g[skey] = 0.f;
    open.push({skey, h(sx, sy, sz)});
    int expansions = 0;

    while (!open.empty()) {
      const auto cur = open.top(); open.pop();
      if (cur.key == gkey) break;
      if (++expansions > max_expansions_) return false;
      int cx, cy, cz; unpack(cur.key, cx, cy, cz);
      const float gc = g[cur.key];
      if (cur.f > gc + h(cx, cy, cz) * (float)heuristic_weight_ + 1e-3f) continue;  // stale entry

      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
          for (int dz = -1; dz <= 1; ++dz) {
            if (!dx && !dy && !dz) continue;
            const int nx = cx+dx, ny = cy+dy, nz = cz+dz;
            if (nx < lox || nx > hix || ny < loy || ny > hiy || nz < loz || nz > hiz) continue;
            if (!freeCached(nx, ny, nz)) continue;
            // Vertical motion costs extra (dz weighted 2x): keeps paths at
            // cruise altitude instead of dipping toward min_flight_alt.
            const float step = (float)(voxel_ * std::sqrt(double(dx*dx + dy*dy + 4*dz*dz)));
            const int64_t nk = vkey(nx, ny, nz);
            const float ng = gc + step;
            auto it = g.find(nk);
            if (it == g.end() || ng < it->second) {
              g[nk] = ng;
              parent[nk] = cur.key;
              open.push({nk, ng + h(nx, ny, nz) * (float)heuristic_weight_});
            }
          }
    }

    if (!parent.count(gkey) && skey != gkey) return false;

    out.clear();
    int64_t k = gkey;
    while (true) {
      int x, y, z; unpack(k, x, y, z);
      out.push_back(centerOf(x, y, z));
      if (k == skey) break;
      k = parent[k];
    }
    std::reverse(out.begin(), out.end());
    out.front() = start;
    out.back()  = goal;
    return true;
  }

  // Greedy line-of-sight shortcutting.
  void shortcut(std::vector<Vec3>& path) const
  {
    if (path.size() < 3) return;
    std::vector<Vec3> out{path.front()};
    size_t i = 0;
    while (i + 1 < path.size()) {
      size_t j = path.size() - 1;
      for (; j > i + 1; --j)
        if (lineFree(path[i], path[j])) break;
      out.push_back(path[j]);
      i = j;
    }
    path.swap(out);
  }

  // ---------------- output ----------------

  void publishPath(const std::vector<Vec3>& pts)
  {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = get_clock()->now();
    for (const auto& p : pts) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.x();
      ps.pose.position.y = p.y();
      ps.pose.position.z = p.z();
      ps.pose.orientation.w = 1.0;
      msg.poses.push_back(ps);
    }
    path_pub_->publish(msg);
  }

  void publishMapCloud()
  {
    if (map_pub_->get_subscription_count() == 0) return;   // RViz closed: skip
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = "map";
    msg.header.stamp = get_clock()->now();
    sensor_msgs::PointCloud2Modifier mod(msg);
    mod.setPointCloud2FieldsByString(1, "xyz");
    size_t n = 0;
    for (const auto& [k, v] : grid_) if (v.hits >= min_hits_) ++n;
    mod.resize(n);
    sensor_msgs::PointCloud2Iterator<float> ox(msg, "x"), oy(msg, "y"), oz(msg, "z");
    for (const auto& [k, v] : grid_) {
      if (v.hits < min_hits_) continue;
      int ix, iy, iz; unpack(k, ix, iy, iz);
      const Vec3 c = centerOf(ix, iy, iz);
      *ox = c.x(); *oy = c.y(); *oz = c.z();
      ++ox; ++oy; ++oz;
    }
    map_pub_->publish(msg);
  }

  // ---------------- members ----------------
  double voxel_, map_half_xy_, map_half_z_, robot_radius_, min_range_, max_range_;
  double persistence_, replan_rate_, min_flight_alt_, max_flight_alt_;
  double ground_filter_z_, heuristic_weight_, max_insert_yawrate_, rel_ground_clear_;
  bool raycast_clear_;
  int clear_stride_;
  int min_hits_, point_stride_, max_expansions_;
  double last_cloud_time_ = 0.0;

  std::unordered_map<int64_t, Voxel> grid_;
  std::vector<std::array<int, 3>> infl_;

  nav_msgs::msg::Odometry odom_;
  geometry_msgs::msg::PoseStamped goal_;
  bool have_odom_ = false, have_goal_ = false;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
