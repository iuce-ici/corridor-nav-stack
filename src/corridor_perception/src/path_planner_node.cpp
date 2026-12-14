// Path planner. SYSTEM UNDER TEST.
// Must never subscribe to Gazebo ground truth.
//
// A* over the cost grid, rebuilt from scratch on every grid. No map, no goal
// pose and no global frame. The goal is the FRONTIER (3d-3): the furthest
// column a forward path can reach through cells below blocked_from, once the
// side rule below has fixed a side for every obstacle. The path runs from the
// vehicle origin to the cheapest reachable cell of that column. With the cost grid built on /drivable, cells the
// LiDAR has not verified are blocked, so the frontier is where verified free
// space ends; on an open grid it is the last column, as in 3d-2.
//
// Allowed speed, /allowed_speed (geometry_msgs/TwistStamped, linear.x, stamp
// of the grid): the largest v with
//     v^2 / (2 decel) + v * reaction <= L_free - stop_margin,
//     L_free = path length - bumper,
// capped at v_max, and 0 when there is no path. The path is the path of
// base_link at the rear axle and the bumper is `bumper` metres ahead of it, so
// the free length that counts is the path length less the bumper: the vehicle
// can always stop with its bumper stop_margin short of the frontier.
//
// Moves are forward only: from column i to column i + 1, straight or one row
// to either side. The path is therefore a single y for every x. A vehicle
// cannot reverse or slide sideways, and a path with one y per x makes the
// side decision unambiguous: where the path sits as it passes an obstacle.
// The 45 degree steps this allows are not drivable as they stand; smoothing
// and the curvature check are 3d-4's job.
//
// Costs, per step into a cell:
//   step length * (1 + w * c / 98)
// where c is the destination's lateral cost (0 to 98). Cells at 99 (blocked
// for new paths) and 100 (lethal) cannot be entered. The start cell is exempt:
// the vehicle is already there, and refusing to leave it would turn a vehicle
// standing slightly inside a clearance band into "no path".
// With w = 1, staying 1 m off centre for 30 m costs about 4.1 against about
// 0.41 for the four diagonal steps that move back, so the path returns to the
// centreline whenever w > 0.1.
//
// Side rule, for every confirmed track on /obstacle_tracks with the grid's
// stamp whose near face lies before the unconstrained frontier, nearest
// first:
//   "right of track k" closes, in the column of its near face, every cell
//   whose centre is at or left of the track's y; "left" is the mirror image.
//   With the nearer tracks' sides already fixed, each side's reach is the
//   furthest column a path gets to with that side taken. A side is CLOSED
//   only if it cannot get past the near face column: it cannot come
//   alongside the obstacle. Only one side open: that side (counted forced).
//   Both open: the best path on each side to the nearer of the two reaches,
//   a column both get to, gives C_R and C_L, and m = (C_L - C_R) / min.
// 3d-3, first version, compared the sides at the single furthest column and
// called a side closed if it fell short of it. At 26 m the verified space is
// ragged and that column often held one open cell, so a side that passed the
// box by 10 m was "closed" for being 0.25 m short at the horizon: 81 switches
// in 400 grids on a centred box, every one of them of that kind.
//   New track:        right, unless m < -e (left cheaper by more than e).
//   Committed track:  keep its side, unless the other side is cheaper by more
//                     than h (h > e), or the committed side has closed.
// The side is remembered per track id and forgotten when the id disappears.
// A grid that arrives before its own track array is held until that array
// arrives (the two topics have no ordering guarantee); planning it at once
// without the rule let a tie fall to A* queue order. Only a grid whose tracks
// never come within 0.5 s is planned without the rule, and it is counted.
// Why: a symmetric obstacle gives exact ties (the cells hold integers), and
// with plain A* the side then came from queue order, which 3 cm LiDAR noise
// reshuffles: 144 flips in 391 grids on the centre scenario. The right
// preference follows right hand traffic. The two thresholds are hysteresis:
// side margins come in two groups on this grid, under 1 % (both gaps the same
// number of cells) or over 6 % (one gap a whole cell wider), so e = 3 % sits
// in the empty range and h = 10 % allows at most one switch per obstacle.
// The path is the cheapest one under the chosen sides, not the cheapest
// overall: that is the point of the rule.
//
// 3d-2 decided "forced" sides from open cells in the near face column alone,
// without a search. On /drivable that is no longer sound: an open cell there
// can be cut off from the start by unknown space, so a side could be forced
// that cannot reach the frontier. Both sides are now always searched.
//
// Heuristic: columns remaining to the frontier times the cheapest possible
// step (0.25 m at zero cost). It never overestimates, so each search is optimal under its
// constraints. The 3d-2 criterion P2 checks that independently.
//
// Lateral cost and reference line (3d-3). The cost grid carries safety only
// (open 0, 99, 100); the lateral cost is computed here, against a reference
// line, one value per column:
//   - by default the fitted centreline of /corridor_geometry, paired with
//     the grid by stamp;
//   - an obstacle BLOCKS THE CENTRE when the grid cell on the centreline in
//     its near face column is 99 or more. Once a blocking obstacle's near
//     face is within ramp_trigger (15 m) of the bumper, the reference ramps
//     in a straight line from the vehicle (y 0 at the start column) to the
//     middle of the open stretch on the chosen side in the near face column:
//     the middle of the gap. Further out the vehicle holds the centre; the
//     15 m window is kept for telling moving from static obstacles later;
//   - beside the obstacle, while the centreline cell stays closed, the
//     reference is the middle of the open stretch on that side, column by
//     column; then it returns to the centreline at the slope of the
//     approach;
//   - obstacles are taken nearest first; a later one's ramp starts where the
//     earlier one's reference leaves the gap.
// A cell at distance d from the reference, in an open stretch of half width
// w (cells below 99 in its column, cell edges included), has lateral cost
// c = min(98, lround(98 (d / w)^2)). C_R and C_L are each computed with their
// own side's reference, so a dead-centre obstacle gives equal costs and the
// side rule takes the right.
//
// Output, /planned_path (nav_msgs/Path, base_link, stamp of the grid):
//   a pose at the centre of every cell on the path, or
//   NO poses when no path exists or the frontier is the start column itself:
//   an empty path means "blocked", and the allowed speed is then 0.
// Nothing at all is published when no grid arrives. The cost grid publishes
// nothing when the corridor geometry is missing, stale or invalid, and this
// node only ticks on a grid, so "I do not know where the walls are" stays
// silence all the way down instead of turning into a stale path. That is
// criterion P8.

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <corridor_msgs/msg/obstacle_track_array.hpp>
#include <corridor_msgs/msg/corridor_geometry.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

class PathPlannerNode : public rclcpp::Node
{
public:
  PathPlannerNode() : Node("path_planner")
  {
    centre_weight_ = declare_parameter("centre_weight", 1.0);
    blocked_from_ = declare_parameter("blocked_from", 99);
    side_bias_ = declare_parameter("side_bias", 0.03);       // e
    side_switch_ = declare_parameter("side_switch", 0.10);   // h
    bumper_ = declare_parameter("bumper", 4.0);              // ahead of base_link
    decel_ = declare_parameter("decel", 2.0);                // m/s^2
    reaction_ = declare_parameter("reaction", 0.1);          // s
    stop_margin_ = declare_parameter("stop_margin", 0.5);    // m
    v_max_ = declare_parameter("v_max", 2.0);                // m/s
    ramp_trigger_ = declare_parameter("ramp_trigger", 15.0); // near face to bumper, m

    pub_ = create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
    geo_sub_ = create_subscription<corridor_msgs::msg::CorridorGeometry>(
      "/corridor_geometry", rclcpp::SensorDataQoS(),
      std::bind(&PathPlannerNode::on_geometry, this, std::placeholders::_1));
    speed_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/allowed_speed", 10);
    // Best effort subscribers are compatible with reliable and best effort
    // publishers alike.
    track_sub_ = create_subscription<corridor_msgs::msg::ObstacleTrackArray>(
      "/obstacle_tracks", rclcpp::SensorDataQoS(),
      std::bind(&PathPlannerNode::on_tracks, this, std::placeholders::_1));
    sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/cost_grid", rclcpp::SensorDataQoS(),
      std::bind(&PathPlannerNode::on_grid, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "path_planner up: A*, forward only, centre weight %.2f, cells blocked from %ld, "
      "side rule right unless left cheaper by %.1f %%, switch at %.1f %%; goal the frontier; "
      "allowed speed from v^2/(2*%.1f) + %.2f v <= path - %.1f - %.1f m, at most %.1f m/s; "
      "reference ramps into the gap once a blocking obstacle is within %.1f m of the bumper",
      centre_weight_, blocked_from_, 100.0 * side_bias_, 100.0 * side_switch_,
      decel_, reaction_, bumper_, stop_margin_, v_max_, ramp_trigger_);
  }

private:
  struct Entry
  {
    double f;
    double g;
    int idx;
    bool operator>(const Entry & o) const { return f > o.f; }
  };

  struct Grid
  {
    int nx, ny;
    double res, ox, oy;
    const int8_t * data;
    int si, sj;
    int goal_col;      // the frontier
    std::vector<double> centre;   // centreline y per column
    std::vector<int> centre_row;  // the row holding it
    std::vector<double> half;     // per cell: half width of its open stretch
  };

  // The reference line, and where the last obstacle's reference left it.
  struct Ref
  {
    std::vector<double> y;
    int anchor_col;
    double anchor_y;
  };

  static int64_t stamp_ns(const builtin_interfaces::msg::Time & t)
  {
    return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
  }

  void on_geometry(const corridor_msgs::msg::CorridorGeometry::SharedPtr msg)
  {
    const int64_t s = stamp_ns(msg->header.stamp);
    geo_[s] = msg;
    while (geo_.size() > 40) { geo_.erase(geo_.begin()); }
    try_held(s);
  }

  // A held grid is planned once its tracks and its geometry have both come.
  void try_held(int64_t s)
  {
    const auto it = held_.find(s);
    if (it == held_.end()) { return; }
    corridor_msgs::msg::ObstacleTrackArray::SharedPtr tr;
    for (auto t = tracks_.rbegin(); t != tracks_.rend(); ++t) {
      if (stamp_ns((*t)->header.stamp) == s) { tr = *t; break; }
    }
    const auto g = geo_.find(s);
    if (!tr || g == geo_.end()) { return; }
    const auto grid = it->second;
    held_.erase(it);
    plan(grid, tr, *g->second);
  }

  void on_tracks(const corridor_msgs::msg::ObstacleTrackArray::SharedPtr msg)
  {
    tracks_.push_back(msg);
    while (tracks_.size() > 20) { tracks_.pop_front(); }
    // A grid built from these tracks may have arrived first: the topics
    // carry no ordering guarantee between them.
    try_held(stamp_ns(msg->header.stamp));
  }

  // Open for a path: below blocked_from_ and not negative (unknown).
  bool passable(int c) const { return c < blocked_from_ && c >= 0; }

  // The frontier: the furthest column a forward path reaches from the start
  // through passable cells. The start cell itself is exempt.
  int frontier(const Grid & G) const
  {
    std::vector<char> reach(static_cast<size_t>(G.ny), 0), next(static_cast<size_t>(G.ny), 0);
    reach[static_cast<size_t>(G.sj)] = 1;
    int far = G.si;
    for (int i = G.si + 1; i < G.nx; ++i) {
      bool any = false;
      for (int j = 0; j < G.ny; ++j) {
        next[static_cast<size_t>(j)] = 0;
        if (!passable(static_cast<int>(G.data[static_cast<size_t>(j) * G.nx + i]))) { continue; }
        for (int dj = -1; dj <= 1; ++dj) {
          const int pj = j + dj;
          if (pj >= 0 && pj < G.ny && reach[static_cast<size_t>(pj)]) {
            next[static_cast<size_t>(j)] = 1;
            any = true;
            break;
          }
        }
      }
      if (!any) { break; }
      reach.swap(next);
      far = i;
    }
    return far;
  }

  // The furthest column reachable from the start through passable cells not
  // in `shut`. The start cell itself is exempt.
  int reach(const Grid & G, const std::vector<char> & shut) const
  {
    std::vector<char> on(static_cast<size_t>(G.ny), 0), next(static_cast<size_t>(G.ny), 0);
    on[static_cast<size_t>(G.sj)] = 1;
    int far = G.si;
    for (int i = G.si + 1; i < G.nx; ++i) {
      bool any = false;
      for (int j = 0; j < G.ny; ++j) {
        const size_t k = static_cast<size_t>(j) * G.nx + i;
        next[static_cast<size_t>(j)] = 0;
        if (!passable(static_cast<int>(G.data[k])) || shut[k]) { continue; }
        for (int dj = -1; dj <= 1; ++dj) {
          const int pj = j + dj;
          if (pj >= 0 && pj < G.ny && on[static_cast<size_t>(pj)]) {
            next[static_cast<size_t>(j)] = 1;
            any = true;
            break;
          }
        }
      }
      if (!any) { break; }
      on.swap(next);
      far = i;
    }
    return far;
  }

  // Best path cost from the start to any cell of column `goal`, with the
  // cells in `shut` closed in addition to those not passable. Fills `chain`
  // with the cell indices of the path when one exists.
  double search(const Grid & G, const std::vector<char> & shut, std::vector<int> * chain,
                int goal_col, const std::vector<double> & ref) const
  {
    const int n = G.nx * G.ny;
    const double diag = G.res * std::sqrt(2.0);
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<double> g(n, inf);
    std::vector<int> parent(n, -1);
    std::vector<char> closed(n, 0);

    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    const int start = G.sj * G.nx + G.si;
    g[start] = 0.0;
    open.push({heuristic(G.si, goal_col, G.res), 0.0, start});

    int goal = -1;
    while (!open.empty()) {
      const Entry e = open.top();
      open.pop();
      if (closed[e.idx]) { continue; }
      closed[e.idx] = 1;
      const int i = e.idx % G.nx;
      const int j = e.idx / G.nx;
      if (i == goal_col) { goal = e.idx; break; }      // any cell of the goal column

      for (int dj = -1; dj <= 1; ++dj) {
        const int ni = i + 1, nj = j + dj;
        if (nj < 0 || nj >= G.ny) { continue; }
        const int nidx = nj * G.nx + ni;
        if (ni > goal_col) { continue; }
        const int c = static_cast<int>(G.data[nidx]);
        const int lat = passable(c) ? lateral(G, nj, ni, ref[static_cast<size_t>(ni)]) : c;
        if (!passable(c) || shut[nidx]) { continue; }
        const double step = (dj == 0 ? G.res : diag) * (1.0 + centre_weight_ * lat / 98.0);
        const double ng = g[e.idx] + step;
        if (ng < g[nidx]) {
          g[nidx] = ng;
          parent[nidx] = e.idx;
          open.push({ng + heuristic(ni, goal_col, G.res), ng, nidx});
        }
      }
    }
    if (goal < 0) { return inf; }
    if (chain) {
      chain->clear();
      for (int k = goal; k >= 0; k = parent[k]) { chain->push_back(k); }
      std::reverse(chain->begin(), chain->end());
    }
    return g[goal];
  }

  // Close one side of a track in the column of its near face.
  static void close_side(const Grid & G, int col, double y, char side, std::vector<char> & shut)
  {
    for (int j = 0; j < G.ny; ++j) {
      const double yc = G.oy + (j + 0.5) * G.res;
      if ((side == 'R' && yc >= y) || (side == 'L' && yc <= y)) {
        shut[static_cast<size_t>(j) * G.nx + col] = 1;
      }
    }
  }

  void on_grid(const nav_msgs::msg::OccupancyGrid::SharedPtr grid)
  {
    // The tracks this grid was built from: the cost grid ticks on
    // /obstacle_tracks and keeps its stamp, so the match is exact.
    const int64_t gs = stamp_ns(grid->header.stamp);
    corridor_msgs::msg::ObstacleTrackArray::SharedPtr tr;
    for (auto it = tracks_.rbegin(); it != tracks_.rend(); ++it) {
      if (stamp_ns((*it)->header.stamp) == gs) { tr = *it; break; }
    }

    // Grids held longer than 0.5 s: plan them without the side rule if their
    // geometry has come, else drop them; oldest first, and count them.
    for (auto it = held_.begin(); it != held_.end() && it->first < gs - 500000000LL;) {
      const auto old = it->second;
      const auto g = geo_.find(it->first);
      it = held_.erase(it);
      if (g != geo_.end()) {
        ++unmatched_;
        plan(old, nullptr, *g->second);
      } else {
        ++no_geometry_;
      }
    }

    const auto g = geo_.find(gs);
    if (!tr || g == geo_.end()) {
      ++held_count_;
      held_[gs] = grid;
      return;
    }
    plan(grid, tr, *g->second);
  }

  // Lateral cost of cell k (row j, column i) against reference y_ref.
  int lateral(const Grid & G, int j, int i, double y_ref) const
  {
    const double y = G.oy + (j + 0.5) * G.res;
    const double w = G.half[static_cast<size_t>(j) * G.nx + i];
    const double r = std::abs(y - y_ref) / w;
    return static_cast<int>(std::min(98L, std::lround(98.0 * r * r)));
  }

  // The open stretch (rows j0..j1 of cells below blocked_from_, not shut) on
  // `side` of y_obs in column i that is nearest to y_near; false if none.
  bool stretch(const Grid & G, int i, double y_obs, char side, double y_near,
               const std::vector<char> & shut, int & j0, int & j1) const
  {
    double best = std::numeric_limits<double>::infinity();
    int j = 0;
    bool found = false;
    while (j < G.ny) {
      const size_t k = static_cast<size_t>(j) * G.nx + i;
      if (!passable(static_cast<int>(G.data[k])) || shut[k]) { ++j; continue; }
      int e = j;
      while (e + 1 < G.ny) {
        const size_t kk = static_cast<size_t>(e + 1) * G.nx + i;
        if (!passable(static_cast<int>(G.data[kk])) || shut[kk]) { break; }
        ++e;
      }
      const double lo = G.oy + (j + 0.5) * G.res, hi = G.oy + (e + 0.5) * G.res;
      const bool on_side = (side == 'R') ? (hi < y_obs) : (lo > y_obs);
      if (on_side) {
        const double d = (y_near < lo) ? lo - y_near : (y_near > hi ? y_near - hi : 0.0);
        if (d < best) { best = d; j0 = j; j1 = e; found = true; }
      }
      j = e + 1;
    }
    return found;
  }

  // The reference after passing track t (near face column col) on `side`.
  Ref with_obstacle(const Grid & G, const Ref & in, const corridor_msgs::msg::ObstacleTrack & t,
                    int col, char side, const std::vector<char> & shut) const
  {
    Ref out = in;
    const int cr = G.centre_row[static_cast<size_t>(col)];
    const bool blocks = cr < 0 || cr >= G.ny ||
      !passable(static_cast<int>(G.data[static_cast<size_t>(cr) * G.nx + col]));
    if (!blocks || t.x - bumper_ > ramp_trigger_ || col <= in.anchor_col) { return out; }
    int j0 = 0, j1 = 0;
    if (!stretch(G, col, t.y, side, t.y, shut, j0, j1)) { return out; }
    const double gap = G.oy + (0.5 * (j0 + j1) + 0.5) * G.res;

    // Approach: a straight line from the anchor to the middle of the gap.
    const int a0 = in.anchor_col;
    const double y0 = in.anchor_y;
    for (int i = a0; i <= col; ++i) {
      out.y[static_cast<size_t>(i)] = y0 + (gap - y0) * (i - a0) / static_cast<double>(col - a0);
    }
    const double slope = std::abs(gap - y0) / static_cast<double>(col - a0);   // per column

    // Beside: the middle of the open stretch on that side, while the
    // centreline cell stays closed.
    int e = col;
    for (int i = col + 1; i < G.nx; ++i) {
      const int r = G.centre_row[static_cast<size_t>(i)];
      const bool closed = r < 0 || r >= G.ny ||
        !passable(static_cast<int>(G.data[static_cast<size_t>(r) * G.nx + i]));
      if (!closed) { break; }
      if (!stretch(G, i, t.y, side, out.y[static_cast<size_t>(i - 1)], shut, j0, j1)) { break; }
      out.y[static_cast<size_t>(i)] = G.oy + (0.5 * (j0 + j1) + 0.5) * G.res;
      e = i;
    }

    // Return to the centreline at the slope of the approach.
    double off = out.y[static_cast<size_t>(e)] - G.centre[static_cast<size_t>(e)];
    for (int i = e + 1; i < G.nx; ++i) {
      const double mag = std::max(0.0, std::abs(off) - slope);
      off = (off < 0.0) ? -mag : mag;
      out.y[static_cast<size_t>(i)] = G.centre[static_cast<size_t>(i)] + off;
    }
    out.anchor_col = e;
    out.anchor_y = out.y[static_cast<size_t>(e)];
    return out;
  }

  void plan(const nav_msgs::msg::OccupancyGrid::SharedPtr & grid,
            const corridor_msgs::msg::ObstacleTrackArray::SharedPtr & tr,
            const corridor_msgs::msg::CorridorGeometry & geo)
  {
    const auto t0 = std::chrono::steady_clock::now();

    Grid G;
    G.nx = static_cast<int>(grid->info.width);
    G.ny = static_cast<int>(grid->info.height);
    G.res = grid->info.resolution;
    G.ox = grid->info.origin.position.x;
    G.oy = grid->info.origin.position.y;
    G.data = grid->data.data();
    if (G.nx < 2 || G.ny < 1 || grid->data.size() != static_cast<size_t>(G.nx) * G.ny) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "malformed grid: not planning");
      return;
    }

    // The start is the cell whose centre is the vehicle origin (0, 0).
    G.si = static_cast<int>(std::lround((0.0 - G.ox) / G.res - 0.5));
    G.sj = static_cast<int>(std::lround((0.0 - G.oy) / G.res - 0.5));
    if (G.si < 0 || G.si >= G.nx || G.sj < 0 || G.sj >= G.ny) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "vehicle origin outside the grid: not planning");
      return;
    }

    G.goal_col = frontier(G);      // unconstrained; the side rule may shorten it

    // Centreline per column, as the cost grid computes it, and the half
    // width of every cell's open stretch.
    {
      const double m = -std::tan(geo.heading_error);
      const double norm = std::sqrt(1.0 + m * m);
      const double c = -geo.lateral_offset * norm;
      G.centre.resize(static_cast<size_t>(G.nx));
      G.centre_row.resize(static_cast<size_t>(G.nx));
      for (int i = 0; i < G.nx; ++i) {
        const double x = G.ox + (i + 0.5) * G.res;
        G.centre[static_cast<size_t>(i)] = m * x + c;
        G.centre_row[static_cast<size_t>(i)] =
          static_cast<int>(std::lround((m * x + c - G.oy) / G.res - 0.5));
      }
      G.half.assign(static_cast<size_t>(G.nx) * G.ny, G.res * 0.5);
      for (int i = 0; i < G.nx; ++i) {
        int j = 0;
        while (j < G.ny) {
          if (!passable(static_cast<int>(G.data[static_cast<size_t>(j) * G.nx + i]))) { ++j; continue; }
          int e = j;
          while (e + 1 < G.ny && passable(static_cast<int>(G.data[static_cast<size_t>(e + 1) * G.nx + i]))) { ++e; }
          const double w = 0.5 * (e - j) * G.res + 0.5 * G.res;
          for (int q = j; q <= e; ++q) { G.half[static_cast<size_t>(q) * G.nx + i] = w; }
          j = e + 1;
        }
      }
    }
    Ref ref{G.centre, G.si, 0.0};

    std::vector<char> shut(static_cast<size_t>(G.nx) * G.ny, 0);
    if (tr && G.goal_col > G.si) {      // without tracks: no side rule, the memory is kept
      std::vector<const corridor_msgs::msg::ObstacleTrack *> order;
      std::unordered_set<uint32_t> present;
      for (const auto & t : tr->tracks) { order.push_back(&t); present.insert(t.id); }
      std::sort(order.begin(), order.end(),
        [](const auto * a, const auto * b) { return a->x < b->x; });

      for (const auto * t : order) {
        const int col = static_cast<int>(std::lround((t->x - G.ox) / G.res - 0.5));
        // Behind the start, or at or beyond the frontier: nothing to pass.
        if (col <= G.si || col >= G.goal_col) { continue; }

        const auto it = committed_.find(t->id);
        char side;
        std::vector<char> shut_r = shut, shut_l = shut;
        close_side(G, col, t->y, 'R', shut_r);
        close_side(G, col, t->y, 'L', shut_l);
        const int reach_r = reach(G, shut_r), reach_l = reach(G, shut_l);
        const bool fr = reach_r > col, fl = reach_l > col;   // gets past the near face
        if (!fr && !fl) { continue; }     // nothing passes it: the final search says so
        const Ref ref_r = with_obstacle(G, ref, *t, col, 'R', shut_r);
        const Ref ref_l = with_obstacle(G, ref, *t, col, 'L', shut_l);
        double cr = 0.0, cl = 0.0;
        if (fr && fl) {
          const int common = std::min(reach_r, reach_l);
          cr = search(G, shut_r, nullptr, common, ref_r.y);
          cl = search(G, shut_l, nullptr, common, ref_l.y);
        }
        if (fr && !fl) {
          side = 'R';
          ++forced_;
        } else if (fl && !fr) {
          side = 'L';
          ++forced_;
        } else {
          const double m = (cl - cr) / std::min(cl, cr);
          if (it == committed_.end()) {
            side = (m < -side_bias_) ? 'L' : 'R';
          } else if (it->second == 'R') {
            side = (m < -side_switch_) ? 'L' : 'R';
          } else {
            side = (m > side_switch_) ? 'R' : 'L';
          }
          ++searched_;
        }
        if (it != committed_.end() && it->second != side) { ++switches_; }
        committed_[t->id] = side;
        ++(side == 'R' ? decided_r_ : decided_l_);
        close_side(G, col, t->y, side, shut);
        ref = (side == 'R') ? ref_r : ref_l;
      }

      for (auto it = committed_.begin(); it != committed_.end();) {
        it = present.count(it->first) ? std::next(it) : committed_.erase(it);
      }
    }

    // The frontier under the sides taken, and the best path to it.
    const int goal = reach(G, shut);
    frontier_m_.push_back((goal - G.si) * G.res);
    std::vector<int> chain;
    const double best = (goal > G.si) ? search(G, shut, &chain, goal, ref.y)
                                      : std::numeric_limits<double>::infinity();

    nav_msgs::msg::Path path;
    path.header.stamp = grid->header.stamp;
    path.header.frame_id = grid->header.frame_id;
    double length = 0.0;
    if (std::isfinite(best)) {
      for (size_t q = 1; q < chain.size(); ++q) {
        const bool straight = (chain[q] / G.nx) == (chain[q - 1] / G.nx);
        length += straight ? G.res : G.res * std::sqrt(2.0);
      }
      for (const int k : chain) {
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        p.pose.position.x = G.ox + (k % G.nx + 0.5) * G.res;
        p.pose.position.y = G.oy + (k / G.nx + 0.5) * G.res;
        p.pose.orientation.w = 1.0;
        path.poses.push_back(p);
      }
    } else {
      ++no_path_;
    }
    pub_->publish(path);

    geometry_msgs::msg::TwistStamped speed;
    speed.header = path.header;
    speed.twist.linear.x = path.poses.empty() ? 0.0 : allowed_speed(length);
    speed_pub_->publish(speed);
    speeds_.push_back(speed.twist.linear.x);

    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    plan_ms_.push_back(ms);
    if (plan_ms_.size() % 200 == 0) {
      std::vector<double> s = plan_ms_;
      std::sort(s.begin(), s.end());
      const auto at = [&s](double q) {
        return s[std::min(s.size() - 1, static_cast<size_t>(q * static_cast<double>(s.size())))];
      };
      RCLCPP_INFO(get_logger(),
        "plan time over %zu grids: median %.3f ms, p99 %.3f ms, max %.3f ms; no path on %zu",
        s.size(), at(0.5), at(0.99), s.back(), no_path_);
      std::vector<double> fr = frontier_m_, sp = speeds_;
      std::sort(fr.begin(), fr.end());
      std::sort(sp.begin(), sp.end());
      RCLCPP_INFO(get_logger(),
        "frontier ahead of base_link over %zu grids: min %.2f m, median %.2f m; "
        "allowed speed min %.2f m/s, median %.2f m/s",
        fr.size(), fr.front(), fr[fr.size() / 2], sp.front(), sp[sp.size() / 2]);
      RCLCPP_INFO(get_logger(),
        "side rule over %zu grids: decisions R %zu, L %zu (forced %zu, searched %zu); "
        "switches %zu; grids held for their tracks or geometry %zu; planned without tracks %zu; "
        "dropped without geometry %zu",
        s.size(), decided_r_, decided_l_, forced_, searched_, switches_, held_count_,
        unmatched_, no_geometry_);
    }
  }

  // Columns remaining to the frontier times the cheapest possible step: never
  // overestimates.
  static double heuristic(int i, int goal_col, double res) { return (goal_col - i) * res; }

  // The largest v with v^2/(2 decel) + v reaction <= length - bumper - margin,
  // at most v_max, never below 0.
  double allowed_speed(double length) const
  {
    const double room = length - bumper_ - stop_margin_;
    if (room <= 0.0) { return 0.0; }
    const double v = decel_ * (-reaction_ + std::sqrt(reaction_ * reaction_ + 2.0 * room / decel_));
    return std::min(v_max_, std::max(0.0, v));
  }

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr speed_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Subscription<corridor_msgs::msg::ObstacleTrackArray>::SharedPtr track_sub_;
  double centre_weight_ = 1.0;
  int64_t blocked_from_ = 99;
  double side_bias_ = 0.03;
  double side_switch_ = 0.10;
  double bumper_ = 4.0, decel_ = 2.0, reaction_ = 0.1, stop_margin_ = 0.5, v_max_ = 2.0;
  std::vector<double> frontier_m_, speeds_;
  std::deque<corridor_msgs::msg::ObstacleTrackArray::SharedPtr> tracks_;
  std::unordered_map<uint32_t, char> committed_;
  std::map<int64_t, nav_msgs::msg::OccupancyGrid::SharedPtr> held_;   // by stamp
  size_t held_count_ = 0;
  std::vector<double> plan_ms_;
  size_t no_path_ = 0;
  size_t decided_r_ = 0, decided_l_ = 0, switches_ = 0, unmatched_ = 0, no_geometry_ = 0;
  std::map<int64_t, corridor_msgs::msg::CorridorGeometry::SharedPtr> geo_;   // by stamp
  rclcpp::Subscription<corridor_msgs::msg::CorridorGeometry>::SharedPtr geo_sub_;
  double ramp_trigger_ = 15.0;
  size_t forced_ = 0, searched_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
