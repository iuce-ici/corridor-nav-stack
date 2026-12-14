// Cost grid. SYSTEM UNDER TEST.
// Must never subscribe to Gazebo ground truth.
//
// A bird's eye view grid in base_link, rebuilt from scratch on every scan,
// for the 3d-2 planner to search. No map and no global frame: the grid covers
// only what the vehicle can currently see, and everything in it is placed
// relative to the corridor geometry and the obstacle tracks of this scan.
//
// Two dimensions, not three. The vehicle has no third degree of freedom, so a
// third axis would hold no decision. The height question is settled upstream
// by the extraction z band, which stops at 4.5 m, above the 4.0 m roof.
//
// Geometry:
//   x from 0 to x_max, y from -y_half to +y_half, cell size `resolution`.
//   Cell CENTRES sit at multiples of the resolution, so the vehicle origin
//   (0, 0) is a cell centre. Every replan in 3d-2 starts there.
//   y_half is wider than half the corridor so an offset vehicle still has
//   both walls inside the grid.
//
// Values, as nav_msgs/OccupancyGrid int8:
//   100  lethal: the vehicle centre here would put the body, or a steered
//        wheel, into a wall or an obstacle. Inside tight_radius.
//   99   blocked for NEW paths only: between tight_radius and loose_radius.
//   0    open. Since 3d-3 this grid carries safety only. Where in the open
//        space a path should run (the lateral cost) is the planner's
//        business: its reference line ramps into the gap on the side it has
//        chosen around an obstacle, and only the planner knows that side.
//        Until 3d-3 open cells carried a lateral cost, quadratic in distance
//        from the fitted centreline, up to lateral_cost_max.
//
// The two radii are the hysteresis. The planner treats 99 and above as
// blocked when it plans; the validator treats only 100 as blocked when it
// checks a path it already holds. Centimetre jitter in a measured obstacle
// then cannot flip a held path between valid and invalid every scan.
//
// Radii: tight = 0.9 m half width (outer wheel faces) + 0.1 m steered wheel
// swing at 12 degrees. loose = tight + 0.3 m clearance. The same radii apply
// to the walls and to obstacles: a steered wheel swings out near a wall just
// as near an obstacle.
//
// Drivable space (3d-3). /drivable from free_space says which cells the
// LiDAR has verified as floor with nothing on it. Every other cell, unknown
// or occupied, and everything outside that grid, is treated exactly like an
// obstacle: a cell whose centre lies within tight_radius of a non-drivable
// cell's square is 100, within loose_radius 99. Unseen is not free, and it
// gets the same margin as an obstacle that was seen. Outside the grid ahead
// (beyond x_max) and to the sides (beyond y_half) counts as non-drivable.
// Behind the grid (x < 0, behind the rear axle) does not: the vehicle's own
// body stands there, which is free by definition, and a forward-only planner
// never goes there. Counting it would make the first metre of every grid
// lethal and leave no path out of the start cell. This replaces the fixed
// shadow of 3d-1, where every track extended from its near face to the end
// of the grid: what lies behind an obstacle is now unknown until the LiDAR
// has seen it, and free once it has.
//
// Obstacles. ObstacleTrack.x is the NEAREST FACE, not the centre (unlike
// Obstacle.x from extraction, which is the box centre). A track covers its
// near face to the near face plus its reported length; depth beyond what was
// seen is left to the drivable map. One correction is applied before
// inflation, measured in 3d-1 on the 3c bags:
//
//   Width is short. A true edge falls between beams. Measured per edge: an
//   edge-on corner lost 0.96 to 0.98 of one azimuth step every scan, and an
//   ordinary edge lost up to 1.28 steps between 10 and 20 m of sensor range,
//   mechanism not identified. The worst per-side loss over every scan was
//   0.22 m. In 3d-1 and 3d-2, when tracks were the only source of an
//   obstacle's extent, lateral_pad (0.5 m) was added to each side to cover
//   it. Since 3d-3 the drivable map carries the extent with evidence: the
//   faces the LiDAR hits are occupied, the obstacle's own voxels are never
//   verified, and one voxel of erosion surrounds them. Counting the pad as
//   well left a single row of cells beside a centred box in a 3.7 m gap, and
//   the side flickered on 81 of 400 grids. So lateral_pad now defaults to 0;
//   it remains a parameter. A track still marks its measured width.
//
// Nothing is published when the corridor geometry of THIS scan is missing or
// invalid. An all-free grid would assert the corridor is clear, which is not
// the same statement as not knowing where the walls are.
//
// The grid ticks on /obstacle_tracks, which arrives once per scan whenever
// the tracker has a pose, with an empty array when nothing is tracked.
// Tracks, geometry and drivable space come from the same scan and carry its
// stamp, so they are paired by exact stamp. The topics have no ordering
// guarantee: in 3d-2 the tracks of a scan reached this node before that
// scan's geometry on about 3 % of scans, and the grid was then built from the
// previous scan's geometry, which once published a grid on a scan whose
// geometry was invalid (criterion P8). So tracks are held until both their
// geometry and their drivable grid have arrived; tracks still missing either
// after hold_timeout are dropped, and nothing is published for them.

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <corridor_msgs/msg/corridor_geometry.hpp>
#include <corridor_msgs/msg/obstacle_track_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

class CostGridNode : public rclcpp::Node
{
public:
  CostGridNode() : Node("cost_grid")
  {
    resolution_ = declare_parameter("resolution", 0.25);
    // Matches max_x in obstacle_extraction: the planner cannot look further
    // than detection does.
    x_max_ = declare_parameter("x_max", 30.0);
    y_half_ = declare_parameter("y_half", 6.0);
    tight_radius_ = declare_parameter("tight_radius", 1.0);
    loose_radius_ = declare_parameter("loose_radius", 1.3);
    lateral_pad_ = declare_parameter("lateral_pad", 0.0);   // was 0.5 before /drivable
    lateral_cost_max_ = std::clamp<int64_t>(
      declare_parameter("lateral_cost_max", 98), 0, 98);
    hold_timeout_ = declare_parameter("hold_timeout", 0.5);
    frame_ = declare_parameter("frame", std::string("base_link"));

    nx_ = static_cast<int>(std::lround(x_max_ / resolution_)) + 1;
    ny_ = 2 * static_cast<int>(std::lround(y_half_ / resolution_)) + 1;

    // Inflation kernel for non-drivable cells: the grid offsets (di, dj) whose
    // cell centre lies within loose_radius of the square of the cell at that
    // offset, and the value they get. Offsets are whole cells, so the
    // distances are the same for every cell and are computed once.
    const double h = 0.5 * resolution_;
    reach_ = static_cast<int>(std::ceil((loose_radius_ + h) / resolution_));
    for (int di = -reach_; di <= reach_; ++di) {
      for (int dj = -reach_; dj <= reach_; ++dj) {
        const double dx = std::max(0.0, std::abs(di) * resolution_ - h);
        const double dy = std::max(0.0, std::abs(dj) * resolution_ - h);
        const double d = std::hypot(dx, dy);
        if (d <= tight_radius_) {
          kernel_.push_back({di, dj, 100});
        } else if (d <= loose_radius_) {
          kernel_.push_back({di, dj, 99});
        }
      }
    }

    pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/cost_grid", 10);

    geo_sub_ = create_subscription<corridor_msgs::msg::CorridorGeometry>(
      "/corridor_geometry", rclcpp::SensorDataQoS(),
      std::bind(&CostGridNode::on_geometry, this, std::placeholders::_1));

    drv_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/drivable", rclcpp::SensorDataQoS(),
      std::bind(&CostGridNode::on_drivable, this, std::placeholders::_1));

    // Best effort subscription: compatible with a reliable or a best effort
    // publisher, so it does not depend on how the tracker declared its QoS.
    trk_sub_ = create_subscription<corridor_msgs::msg::ObstacleTrackArray>(
      "/obstacle_tracks", rclcpp::SensorDataQoS(),
      std::bind(&CostGridNode::on_tracks, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "cost_grid up: %d by %d cells at %.2f m, x 0 to %.1f, y +-%.1f, "
      "tight %.2f m, loose %.2f m, lateral pad %.2f m, lateral cost max %ld, "
      "non-drivable cells inflated like obstacles, no shadow, open cells 0 (lateral cost in "
      "the planner)",
      nx_, ny_, resolution_, x_max_, y_half_, tight_radius_, loose_radius_,
      lateral_pad_, lateral_cost_max_);
  }

private:
  static int64_t stamp_ns(const builtin_interfaces::msg::Time & t)
  {
    return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
  }

  void on_geometry(const corridor_msgs::msg::CorridorGeometry::SharedPtr msg)
  {
    const int64_t s = stamp_ns(msg->header.stamp);
    geo_[s] = msg;
    while (geo_.size() > 40) { geo_.erase(geo_.begin()); }   // 2 s at 20 Hz
    try_held(s);
  }

  void on_drivable(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    const int64_t s = stamp_ns(msg->header.stamp);
    drv_[s] = msg;
    while (drv_.size() > 40) { drv_.erase(drv_.begin()); }
    try_held(s);
  }

  // Tracks of scan s that arrived before its geometry or its drivable grid.
  void try_held(int64_t s)
  {
    const auto it = held_.find(s);
    if (it == held_.end()) { return; }
    const auto g = geo_.find(s);
    const auto d = drv_.find(s);
    if (g == geo_.end() || d == drv_.end()) { return; }
    const auto tracks = it->second;
    held_.erase(it);
    build(tracks, *g->second, *d->second);
  }

  void on_tracks(const corridor_msgs::msg::ObstacleTrackArray::SharedPtr msg)
  {
    const int64_t s = stamp_ns(msg->header.stamp);

    // Held tracks whose geometry never came: drop them, publish nothing.
    const int64_t hold_ns = static_cast<int64_t>(hold_timeout_ * 1e9);
    for (auto it = held_.begin(); it != held_.end() && it->first < s - hold_ns;) {
      it = held_.erase(it);
      ++dropped_;
    }

    const auto g = geo_.find(s);
    const auto d = drv_.find(s);
    if (g == geo_.end() || d == drv_.end()) {
      held_[s] = msg;
      ++held_count_;
      return;
    }
    build(msg, *g->second, *d->second);
  }

  void build(const corridor_msgs::msg::ObstacleTrackArray::SharedPtr & msg,
             const corridor_msgs::msg::CorridorGeometry & geo,
             const nav_msgs::msg::OccupancyGrid & drv)
  {
    if (drv.info.width != static_cast<uint32_t>(nx_) ||
        drv.info.height != static_cast<uint32_t>(ny_) ||
        std::abs(drv.info.resolution - resolution_) > 1e-6)
    {
      ++silent_layout_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "drivable grid is %u by %u at %.3f m, not the cost grid layout: not publishing",
        drv.info.width, drv.info.height, drv.info.resolution);
      return;
    }
    if (!geo.valid) {
      ++silent_invalid_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "no valid corridor geometry for this scan: not publishing a cost grid");
      return;
    }

    const auto t0 = std::chrono::steady_clock::now();

    // Centreline in base_link, inverting corridor_geometry exactly as
    // obstacle_extraction does: heading = -atan(m), offset = -c / sqrt(1 + m^2).
    const double m = -std::tan(geo.heading_error);
    const double norm = std::sqrt(1.0 + m * m);
    const double c = -geo.lateral_offset * norm;
    const double half_w = 0.5 * geo.corridor_width;

    // Distances from the centreline beyond which a wall is lethal, and beyond
    // which a new path may not go.
    const double wall_lethal = half_w - tight_radius_;
    const double wall_block = half_w - loose_radius_;
    if (wall_block <= 0.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "corridor width %.2f m leaves no plannable band: not publishing",
        geo.corridor_width);
      return;
    }

    // Each obstacle as a padded region: x from the near face to the near face
    // plus the reported length, y across the measured width plus the pad on
    // each side.
    struct Region { double x0, x1, y_lo, y_hi; };
    std::vector<Region> regions;
    regions.reserve(msg->tracks.size());
    for (const auto & t : msg->tracks) {
      const double half = 0.5 * t.width + lateral_pad_;
      regions.push_back({t.x, t.x + std::max(0.0, t.length), t.y - half, t.y + half});
    }

    // Inflation from non-drivable cells. Sources include a band of `reach_`
    // cells outside the grid ahead and to the sides, all non-drivable: what
    // the drivable grid does not cover is not known to be free. Not behind:
    // see the header.
    std::vector<int8_t> infl(static_cast<size_t>(nx_) * static_cast<size_t>(ny_), 0);
    for (int j = -reach_; j < ny_ + reach_; ++j) {
      for (int i = 0; i < nx_ + reach_; ++i) {
        const bool inside = i >= 0 && i < nx_ && j >= 0 && j < ny_;
        if (inside && drv.data[static_cast<size_t>(j) * static_cast<size_t>(nx_) +
                               static_cast<size_t>(i)] == 0) { continue; }
        for (const Kernel & k : kernel_) {
          const int ii = i + k.di, jj = j + k.dj;
          if (ii < 0 || ii >= nx_ || jj < 0 || jj >= ny_) { continue; }
          int8_t & v = infl[static_cast<size_t>(jj) * static_cast<size_t>(nx_) +
                            static_cast<size_t>(ii)];
          v = std::max(v, k.value);
        }
      }
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = msg->header.stamp;
    grid.header.frame_id = frame_;
    grid.info.map_load_time = msg->header.stamp;
    grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = static_cast<uint32_t>(nx_);
    grid.info.height = static_cast<uint32_t>(ny_);
    // The origin is the CORNER of cell (0, 0), half a cell below its centre.
    grid.info.origin.position.x = -0.5 * resolution_;
    grid.info.origin.position.y = -y_half_ - 0.5 * resolution_;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(static_cast<size_t>(nx_) * static_cast<size_t>(ny_), 0);

    for (int j = 0; j < ny_; ++j) {
      const double y = -y_half_ + j * resolution_;
      for (int i = 0; i < nx_; ++i) {
        const double x = i * resolution_;
        int value;

        // Signed perpendicular distance from the centreline, positive left.
        const double d = (y - (m * x + c)) / norm;
        const double ad = std::abs(d);
        if (ad > wall_lethal) {
          value = 100;
        } else if (ad > wall_block) {
          value = 99;
        } else {
          value = 0;                                      // open
        }

        // Non-drivable space and obstacles only ever raise a cell.
        value = std::max(value, static_cast<int>(
          infl[static_cast<size_t>(j) * static_cast<size_t>(nx_) + static_cast<size_t>(i)]));
        for (const Region & g : regions) {
          if (value == 100) { break; }
          const double dx = std::max({0.0, g.x0 - x, x - g.x1});
          const double dy = std::max({0.0, g.y_lo - y, y - g.y_hi});
          const double dist = std::hypot(dx, dy);
          if (dist <= tight_radius_) {
            value = 100;
          } else if (dist <= loose_radius_) {
            value = std::max(value, 99);
          }
        }

        grid.data[static_cast<size_t>(j) * static_cast<size_t>(nx_) +
                  static_cast<size_t>(i)] = static_cast<int8_t>(value);
      }
    }

    pub_->publish(grid);

    // Build time for C4, from the monotonic clock, never wall clock.
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    build_ms_.push_back(ms);
    if (build_ms_.size() % 200 == 0) {
      std::vector<double> s = build_ms_;
      std::sort(s.begin(), s.end());
      const auto at = [&s](double q) {
        return s[std::min(s.size() - 1, static_cast<size_t>(q * static_cast<double>(s.size())))];
      };
      RCLCPP_INFO(get_logger(),
        "build time over %zu grids: median %.3f ms, p99 %.3f ms, max %.3f ms; "
        "tracks held for their geometry or drivable grid %zu, dropped %zu; "
        "scans silent on invalid geometry %zu, on a wrong drivable layout %zu",
        s.size(), at(0.5), at(0.99), s.back(), held_count_, dropped_, silent_invalid_,
        silent_layout_);
    }
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
  rclcpp::Subscription<corridor_msgs::msg::CorridorGeometry>::SharedPtr geo_sub_;
  rclcpp::Subscription<corridor_msgs::msg::ObstacleTrackArray>::SharedPtr trk_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr drv_sub_;

  std::map<int64_t, corridor_msgs::msg::CorridorGeometry::SharedPtr> geo_;     // by stamp
  std::map<int64_t, corridor_msgs::msg::ObstacleTrackArray::SharedPtr> held_; // by stamp
  std::map<int64_t, nav_msgs::msg::OccupancyGrid::SharedPtr> drv_;            // by stamp
  size_t held_count_ = 0, dropped_ = 0, silent_invalid_ = 0, silent_layout_ = 0;

  struct Kernel { int di, dj; int8_t value; };
  std::vector<Kernel> kernel_;
  int reach_ = 0;

  double resolution_, x_max_, y_half_, tight_radius_, loose_radius_;
  double lateral_pad_, hold_timeout_;
  int64_t lateral_cost_max_;
  std::string frame_;
  int nx_ = 0, ny_ = 0;
  std::vector<double> build_ms_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostGridNode>());
  rclcpp::shutdown();
  return 0;
}
