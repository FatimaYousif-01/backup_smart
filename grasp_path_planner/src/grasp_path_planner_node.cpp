#include <memory>
#include <vector>
#include <cmath>
#include <limits>
#include <random>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include <std_msgs/msg/header.hpp>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "grasp_path_planner/msg/waypoint.hpp"
#include "grasp_path_planner/msg/waypoint_array.hpp"

using grasp_path_planner::msg::Waypoint;
using grasp_path_planner::msg::WaypointArray;

static constexpr double EPS = 1e-10;

struct Point2D
{
  double x;
  double y;
};

double euclidean(const Point2D & a, const Point2D & b)
{
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

double path_length(const std::vector<Point2D> & path)
{
  double sum = 0.0;
  if (path.size() < 2) {
    return 0.0;
  }
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    sum += euclidean(path[i], path[i + 1]);
  }
  return sum;
}

Point2D closest_point_on_segment(const Point2D & A, const Point2D & B, const Point2D & P)
{
  Point2D result;
  double ABx = B.x - A.x;
  double ABy = B.y - A.y;
  double denom = ABx * ABx + ABy * ABy;
  if (denom == 0.0) {
    return A;
  }
  double APx = P.x - A.x;
  double APy = P.y - A.y;
  double t = (APx * ABx + APy * ABy) / denom;
  if (t < 0.0) {t = 0.0;}
  if (t > 1.0) {t = 1.0;}
  result.x = A.x + t * ABx;
  result.y = A.y + t * ABy;
  return result;
}

Point2D best_waypoint_on_edge(
  const Point2D & A, const Point2D & B,
  const Point2D & center, double r)
{
  Point2D proj = closest_point_on_segment(A, B, center);
  double vx = proj.x - center.x;
  double vy = proj.y - center.y;
  double d = std::sqrt(vx * vx + vy * vy);
  if (d <= r || d == 0.0) {
    return proj;
  }
  double scale = r / d;
  Point2D result;
  result.x = center.x + scale * vx;
  result.y = center.y + scale * vy;
  return result;
}

// Path + labels container
struct PathCEOP
{
  std::vector<Point2D> pts;
  std::vector<int> labels;

  PathCEOP() = default;

  PathCEOP(const std::vector<Point2D> & p, const std::vector<int> & lab)
  : pts(p), labels(lab) {}

  size_t size() const {return pts.size();}

  double length() const {return path_length(pts);}

  double reward(const std::vector<double> & weights) const
  {
    double s = 0.0;
    std::vector<bool> seen(weights.size(), false);
    for (int lab : labels) {
      if (lab >= 0 && lab < static_cast<int>(weights.size()) && !seen[lab]) {
        s += weights[lab];
        seen[lab] = true;
      }
    }
    return s;
  }

  bool contains_label(int lab) const
  {
    for (int L : labels) {
      if (L == lab) {return true;}
    }
    return false;
  }

  PathCEOP copy() const
  {
    return PathCEOP(pts, labels);
  }
};

PathCEOP two_opt_with_labels(const PathCEOP & path_in, double & best_len_out)
{
  std::vector<Point2D> pts = path_in.pts;
  std::vector<int> labels = path_in.labels;
  bool improved = true;
  double best_len = path_length(pts);
  size_t n = pts.size();
  if (n < 4) {
    best_len_out = best_len;
    return path_in;
  }

  while (improved) {
    improved = false;
    for (size_t i = 1; i + 2 < n; ++i) {
      for (size_t j = i + 1; j + 1 < n; ++j) {
        const Point2D & a = pts[i - 1];
        const Point2D & b = pts[i];
        const Point2D & c = pts[j];
        const Point2D & d = pts[j + 1];
        double old_cost = euclidean(a, b) + euclidean(c, d);
        double new_cost = euclidean(a, c) + euclidean(b, d);
        if (new_cost + 1e-12 < old_cost) {
          std::reverse(pts.begin() + static_cast<long>(i), pts.begin() + static_cast<long>(j + 1));
          std::reverse(
            labels.begin() + static_cast<long>(i),
            labels.begin() + static_cast<long>(j + 1));
          best_len = best_len - old_cost + new_cost;
          improved = true;
          break;
        }
      }
      if (improved) {break;}
    }
  }

  best_len_out = best_len;
  return PathCEOP(pts, labels);
}

bool is_feasible(
  const PathCEOP & path,
  const std::vector<Point2D> & points,
  const std::vector<double> & radius,
  double budget)
{
  if (path.length() > budget) {
    return false;
  }
  std::vector<bool> used(points.size(), false);
  for (size_t i = 0; i < path.pts.size() && i < path.labels.size(); ++i) {
    int lab = path.labels[i];
    if (lab >= 0) {
      if (lab >= static_cast<int>(points.size())) {return false;}
      if (used[lab]) {return false;}
      used[lab] = true;
      if (euclidean(points[lab], path.pts[i]) > radius[lab] + 1e-9) {
        return false;
      }
    }
  }
  return true;
}

// Candidate structure
struct Candidate
{
  std::string kind;   // "insert" or "insert_remove"
  int w;              // waypoint index
  int i;              // insertion index
  Point2D q;          // new point
  int a, b;           // window [a,b] to remove (for insert_remove)
  double new_len;
  double new_rew;
};

static std::mt19937_64 rng_engine{std::random_device{}()};

std::vector<Candidate> build_candidate_list(
  const PathCEOP & path,
  const std::vector<Point2D> & points,
  const std::vector<double> & radius,
  const std::vector<double> & weights,
  double budget,
  int blocked_label,
  double cl_restrict)
{
  size_t M = path.size();
  size_t n = points.size();
  double length0 = path.length();
  double reward0 = path.reward(weights);

  std::vector<Candidate> CL;
  double best_rew_seen = reward0;

  for (int w = 0; w < static_cast<int>(n); ++w) {
    if (w == blocked_label) {continue;}
    if (path.contains_label(w)) {continue;}

    int best_i = -1;
    Point2D best_q{};
    double best_delta = std::numeric_limits<double>::infinity();

    for (size_t i = 1; i < M; ++i) {
      const Point2D & A = path.pts[i - 1];
      const Point2D & B = path.pts[i];
      const Point2D & c = points[w];
      double r = radius[w];

      double lb = -euclidean(A, B) + euclidean(A, c) + euclidean(c, B) - 2.0 * r;
      if (lb > best_delta + EPS) {
        continue;
      }
      Point2D q = best_waypoint_on_edge(A, B, c, r);
      double dlen = -euclidean(A, B) + euclidean(A, q) + euclidean(q, B);

      if (dlen + EPS < best_delta) {
        best_delta = dlen;
        best_i = static_cast<int>(i);
        best_q = q;
      }
    }

    if (best_i < 0) {continue;}

    double new_len = length0 + best_delta;
    double new_rew = reward0 + weights[w];

    if (new_len <= budget + EPS) {
      if (new_rew > reward0 + EPS ||
        (std::fabs(new_rew - reward0) <= EPS && new_len + EPS < length0))
      {
        Candidate c;
        c.kind = "insert";
        c.w = w;
        c.i = best_i;
        c.q = best_q;
        c.new_len = new_len;
        c.new_rew = new_rew;
        c.a = c.b = -1;
        CL.push_back(c);
        best_rew_seen = std::max(best_rew_seen, new_rew);
      }
    } else {
      Candidate best_fix;
      bool have_fix = false;

      for (int win = 1; win < static_cast<int>(std::min<size_t>(4, M - 2)); ++win) {
        for (int a = 1; a <= static_cast<int>(M - 1 - win); ++a) {
          int b = a + win - 1;

          // left_pts = path.pts[:a] + path.pts[b+1:]
          std::vector<Point2D> left_pts;
          left_pts.reserve(M - (b - a + 1));
          for (int k = 0; k < a; ++k) {
            left_pts.push_back(path.pts[k]);
          }
          for (size_t k = b + 1; k < M; ++k) {
            left_pts.push_back(path.pts[k]);
          }

          int eff_i;
          if (best_i <= a) {
            eff_i = best_i;
          } else if (best_i > b + 1) {
            eff_i = best_i - (b - a + 1);
          } else {
            eff_i = a;
          }

          const Point2D & A = left_pts[eff_i - 1];
          const Point2D & B = left_pts[eff_i];
          Point2D q2 = best_waypoint_on_edge(A, B, points[w], radius[w]);

          std::vector<Point2D> tmp_pts;
          tmp_pts.reserve(left_pts.size() + 1);
          for (int k = 0; k < eff_i; ++k) {
            tmp_pts.push_back(left_pts[k]);
          }
          tmp_pts.push_back(q2);
          for (size_t k = eff_i; k < left_pts.size(); ++k) {
            tmp_pts.push_back(left_pts[k]);
          }

          double new_len2 = path_length(tmp_pts);

          double removed_weight = 0.0;
          for (int k = a; k <= b; ++k) {
            int lab = path.labels[k];
            if (lab >= 0 && lab < static_cast<int>(weights.size())) {
              removed_weight += weights[lab];
            }
          }
          double new_rew2 = reward0 + weights[w] - removed_weight;

          if (new_len2 <= budget + EPS) {
            Candidate cand;
            cand.kind = "insert_remove";
            cand.w = w;
            cand.i = eff_i;
            cand.q = q2;
            cand.a = a;
            cand.b = b;
            cand.new_len = new_len2;
            cand.new_rew = new_rew2;

            if (!have_fix ||
              cand.new_rew > best_fix.new_rew + EPS ||
              (std::fabs(cand.new_rew - best_fix.new_rew) <= EPS &&
              cand.new_len + EPS < best_fix.new_len))
            {
              best_fix = cand;
              have_fix = true;
            }
          }
        }
      }

      if (have_fix) {
        if (best_fix.new_rew > reward0 + EPS ||
          (std::fabs(best_fix.new_rew - reward0) <= EPS &&
          best_fix.new_len + EPS < length0))
        {
          CL.push_back(best_fix);
          best_rew_seen = std::max(best_rew_seen, best_fix.new_rew);
        }
      }
    }
  }

  if (!CL.empty()) {
    double thr = cl_restrict * best_rew_seen;
    std::vector<Candidate> filtered;
    filtered.reserve(CL.size());
    for (const auto & c : CL) {
      if (c.new_rew + EPS >= thr) {
        filtered.push_back(c);
      }
    }
    CL.swap(filtered);
  }

  return CL;
}

PathCEOP apply_candidate(const PathCEOP & path, const Candidate & cand)
{
  if (cand.kind == "insert") {
    std::vector<Point2D> new_pts;
    std::vector<int> new_labs;
    new_pts.reserve(path.pts.size() + 1);
    new_labs.reserve(path.labels.size() + 1);

    for (int k = 0; k < cand.i; ++k) {
      new_pts.push_back(path.pts[k]);
      new_labs.push_back(path.labels[k]);
    }
    new_pts.push_back(cand.q);
    new_labs.push_back(cand.w);
    for (size_t k = cand.i; k < path.pts.size(); ++k) {
      new_pts.push_back(path.pts[k]);
      new_labs.push_back(path.labels[k]);
    }
    return PathCEOP(new_pts, new_labs);
  } else {
    // insert_remove
    int a = cand.a;
    int b = cand.b;
    std::vector<Point2D> pts;
    std::vector<int> labs;

    for (int k = 0; k < a; ++k) {
      pts.push_back(path.pts[k]);
      labs.push_back(path.labels[k]);
    }
    for (size_t k = b + 1; k < path.pts.size(); ++k) {
      pts.push_back(path.pts[k]);
      labs.push_back(path.labels[k]);
    }

    std::vector<Point2D> new_pts;
    std::vector<int> new_labs;
    new_pts.reserve(pts.size() + 1);
    new_labs.reserve(labs.size() + 1);
    for (int k = 0; k < cand.i; ++k) {
      new_pts.push_back(pts[k]);
      new_labs.push_back(labs[k]);
    }
    new_pts.push_back(cand.q);
    new_labs.push_back(cand.w);
    for (size_t k = cand.i; k < pts.size(); ++k) {
      new_pts.push_back(pts[k]);
      new_labs.push_back(labs[k]);
    }
    return PathCEOP(new_pts, new_labs);
  }
}

PathCEOP add_location(
  const PathCEOP & path,
  const std::vector<Point2D> & points,
  const std::vector<double> & radius,
  const std::vector<double> & weights,
  double budget,
  double cl_restrict,
  bool & changed,
  int blocked_label = -1)
{
  std::vector<Candidate> CL = build_candidate_list(
    path, points, radius, weights, budget, blocked_label, cl_restrict);
  if (CL.empty()) {
    changed = false;
    return path;
  }

  // softmax over reward - 0.001*length
  double tau = 0.2;
  std::vector<double> scores(CL.size());
  double max_score = -std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < CL.size(); ++i) {
    scores[i] = CL[i].new_rew - 0.001 * CL[i].new_len;
    if (scores[i] > max_score) {max_score = scores[i];}
  }
  std::vector<double> probs(CL.size());
  double sum_p = 0.0;
  for (size_t i = 0; i < CL.size(); ++i) {
    double logit = (scores[i] - max_score) / tau;
    double p = std::exp(logit);
    probs[i] = p;
    sum_p += p;
  }
  for (double & p : probs) {
    p /= sum_p;
  }

  std::uniform_real_distribution<double> uni(0.0, 1.0);
  double r = uni(rng_engine);
  size_t idx = 0;
  double cdf = 0.0;
  for (size_t i = 0; i < probs.size(); ++i) {
    cdf += probs[i];
    if (r <= cdf) {
      idx = i;
      break;
    }
  }

  changed = true;
  return apply_candidate(path, CL[idx]);
}

PathCEOP local_search(
  PathCEOP best,
  const std::vector<Point2D> & points,
  const std::vector<double> & radius,
  const std::vector<double> & weights,
  double budget,
  double cl_restrict,
  bool waypoint_opt)
{
  (void) waypoint_opt;  // reproject_waypoints can be added later if needed

  bool improved = true;
  while (improved) {
    improved = false;
    PathCEOP base = best.copy();
    size_t L = base.size();
    if (L <= 2) {break;}

    for (size_t i = 1; i + 1 < L; ++i) {
      // remove point i
      std::vector<Point2D> pts;
      std::vector<int> labs;
      pts.reserve(base.pts.size() - 1);
      labs.reserve(base.labels.size() - 1);
      for (size_t k = 0; k < base.pts.size(); ++k) {
        if (k == i) {continue;}
        pts.push_back(base.pts[k]);
        labs.push_back(base.labels[k]);
      }
      PathCEOP cur(pts, labs);
      double dummy_len = 0.0;
      cur = two_opt_with_labels(cur, dummy_len);

      int removed_label = base.labels[i];
      bool changed = true;
      while (changed) {
        cur = add_location(
          cur, points, radius, weights, budget,
          cl_restrict, changed, removed_label);
      }

      double cur_rew = cur.reward(weights);
      double best_rew = best.reward(weights);
      if (cur_rew > best_rew + EPS ||
        (std::fabs(cur_rew - best_rew) <= EPS && cur.length() + EPS < best.length()))
      {
        best = cur;
        improved = true;
        break;
      }
    }
  }
  return best;
}

std::tuple<PathCEOP, double, double> grasp_ceop(
  const std::vector<Point2D> & points,
  const Point2D & start,
  const Point2D & end,
  const std::vector<double> & radius,
  const std::vector<double> & weights,
  double budget,
  int max_iter,
  double cl_restrict,
  bool waypoint_opt,
  int rng_seed)
{
  if (rng_seed >= 0) {
    rng_engine.seed(static_cast<uint64_t>(rng_seed));
  } else {
    rng_engine.seed(std::random_device{}());
  }

  double base_len = euclidean(start, end);
  if (base_len > budget + EPS) {
    return std::make_tuple(
      PathCEOP(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity());
  }

  PathCEOP best_global;
  double best_rew = -std::numeric_limits<double>::infinity();
  double best_len = std::numeric_limits<double>::infinity();
  bool have_best = false;

  for (int iter = 0; iter < max_iter; ++iter) {
    PathCEOP cur(
      std::vector<Point2D>{start, end},
      std::vector<int>{-1, -2}
    );

    bool changed = true;
    while (changed) {
      cur = add_location(
        cur, points, radius, weights, budget,
        cl_restrict, changed, -1);
    }

    cur = local_search(cur, points, radius, weights, budget, cl_restrict, waypoint_opt);

    double dummy_len = 0.0;
    cur = two_opt_with_labels(cur, dummy_len);

    if (!is_feasible(cur, points, radius, budget)) {
      continue;
    }

    double cur_rew = cur.reward(weights);
    double cur_len = cur.length();
    if (!have_best ||
      cur_rew > best_rew + EPS ||
      (std::fabs(cur_rew - best_rew) <= EPS && cur_len + EPS < best_len))
    {
      best_global = cur;
      best_rew = cur_rew;
      best_len = cur_len;
      have_best = true;
    }
  }

  if (!have_best) {
    return std::make_tuple(
      PathCEOP(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity());
  }
  return std::make_tuple(best_global, best_len, best_rew);
}

// ===================== ROS 2 NODE =====================

class GraspPlannerNode : public rclcpp::Node
{
public:
  GraspPlannerNode()
  : Node("grasp_planner")
  {
    this->declare_parameter<std::string>("frame_id", "map");
    this->declare_parameter<double>("start_x", 0.0);
    this->declare_parameter<double>("start_y", 0.0);
    this->declare_parameter<double>("end_x", 0.0);
    this->declare_parameter<double>("end_y", 0.0);
    this->declare_parameter<double>("budget", 300.0);
    this->declare_parameter<int>("max_iter", 50);
    this->declare_parameter<double>("cl_restrict", 0.9);
    this->declare_parameter<bool>("waypoint_opt", false);
    this->declare_parameter<int>("rng_seed", 80);

    this->declare_parameter<double>("mission_height", 2.0);

    this->declare_parameter<std::string>("topic_name", "grasp_path");

    frame_id_ = this->get_parameter("frame_id").as_string();
    topic_name_ = this->get_parameter("topic_name").as_string();

    rclcpp::QoS qos(1);
    qos.transient_local();
    qos.reliable();
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(topic_name_, qos);
    
    wp_sub_ = this->create_subscription<WaypointArray>(
      "waypoints", 10,
      std::bind(&GraspPlannerNode::waypointsCallback, this, std::placeholders::_1));
    drone_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "vehicle_pose", 10, std::bind(
        &GraspPlannerNode::dronePoseCallback, this,
        std::placeholders::_1));
    plan_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "plan",
      std::bind(
        &GraspPlannerNode::planService, this,
        std::placeholders::_1, std::placeholders::_2));
    visited_waypoints_pub_ = this->create_publisher<WaypointArray>(
      "visited_waypoints", 10);

    start_ = Point2D{
      this->get_parameter("start_x").as_double(),
      this->get_parameter("start_y").as_double()
    };
    end_ = Point2D{
      this->get_parameter("end_x").as_double(),
      this->get_parameter("end_y").as_double()
    };

    RCLCPP_INFO(
      this->get_logger(),
      "GraspPlannerNode started. Call /plan (std_srvs/Trigger) to run GRASP.");
  }

  // Call this from main()’s input thread
  void run_planner()
  {
    if (!have_waypoints_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Cannot run GRASP: no waypoints yet.");
      return;
    }

    const size_t n = points_.size();
    if (n == 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "Cannot run GRASP: waypoints vector is empty.");
      return;
    }

    double budget = this->get_parameter("budget").as_double();
    int max_iter = this->get_parameter("max_iter").as_int();
    double cl_restrict = this->get_parameter("cl_restrict").as_double();
    bool waypoint_opt = this->get_parameter("waypoint_opt").as_bool();
    int rng_seed = this->get_parameter("rng_seed").as_int();
    
    double mission_height = this->get_parameter("mission_height").as_double();




    RCLCPP_INFO(
      this->get_logger(),
      "Running GRASP on %zu waypoints, budget=%.3f, rng_seed=%d, mission_height=%.2f",
      n, budget, rng_seed, mission_height);

    PathCEOP best_path;
    double best_cost = 0.0;
    double best_score = 0.0;
    std::tie(best_path, best_cost, best_score) =
      grasp_ceop(
      points_, start_, end_, radius_, weights_,
      budget, max_iter, cl_restrict, waypoint_opt, rng_seed);

    if (std::isinf(best_cost)) {
      RCLCPP_WARN(
        this->get_logger(),
        "GRASP could not find a feasible path for current waypoints.");
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "GRASP result: cost=%.3f, score=%.3f, points=%zu",
      best_cost, best_score, best_path.size());


    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = this->get_clock()->now();
    path_msg.header.frame_id = frame_id_;

    for (const auto & p : best_path.pts) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      // pose.pose.position.z = 5.0;     // Hardcoded for now
      pose.pose.position.z = mission_height;
      pose.pose.orientation.w = 1.0;
      path_msg.poses.push_back(pose);
    }
    start_ = Point2D{best_path.pts.back().x, best_path.pts.back().y};
    RCLCPP_INFO(
      this->get_logger(),
      "Updated start position to (%.3f, %.3f) for next planning.",
      start_.x, start_.y);
    path_pub_->publish(path_msg);
    publish_visited_waypoints(best_path.labels);
  }

private:
  void waypointsCallback(const WaypointArray::SharedPtr msg)
  {
    if (msg->waypoints.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty WaypointArray");
      have_waypoints_ = false;
      return;
    }

    size_t n = msg->waypoints.size();
    points_.clear();
    radius_.clear();
    weights_.clear();
    points_.reserve(n);
    radius_.reserve(n);
    weights_.reserve(n);

    for (const auto & wp : msg->waypoints) {
      points_.push_back(Point2D{wp.x, wp.y});
      radius_.push_back(wp.radius);
      weights_.push_back(wp.reward);
    }

    // normalize weights
    double sum_w = 0.0;
    for (double w : weights_) {sum_w += w;}
    if (sum_w > 0.0) {
      for (double & w : weights_) {w /= sum_w;}
    }

    // Make the node with the highest reward to be the end point
    size_t best_idx = 0;
    double best_reward = -1.0;
    for (size_t i = 0; i < n; ++i) {
      if (weights_[i] > best_reward) {
        best_reward = weights_[i];
        best_idx = i;
      }
    }
    end_ = points_[best_idx];
    RCLCPP_INFO(
      this->get_logger(),
      "Set end point to waypoint %zu at (%.3f, %.3f) with reward %.3f",
      best_idx, end_.x, end_.y, weights_[best_idx]);

    have_waypoints_ = true;
    if(!logged_info){
          RCLCPP_INFO(
      this->get_logger(),
      "%zu waypoints. Ready to plan on /plan.", n);
      logged_info = true;
    }
  }

  void planService(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    if (!have_waypoints_) {
      res->success = false;
      res->message = "No waypoints yet; cannot plan.";
      RCLCPP_WARN(this->get_logger(), "%s", res->message.c_str());
      return;
    }

    run_planner();
    res->success = true;
    res->message = "Planning completed and publishing path on: /" + topic_name_;
    logged_info = false;
  }

  void publish_visited_waypoints(const std::vector<int> & visited)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Publishing %zu visited waypoints.", visited.size());
    WaypointArray msg;
    msg.waypoints.resize(visited.size());
    for (size_t i = 0; i < visited.size(); ++i) {
      msg.waypoints[i].id = visited[i];
    }
    visited_waypoints_pub_->publish(msg);
  }

  void dronePoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    //start_ = Point2D{msg->pose.position.x, msg->pose.position.y};
  }

  std::string frame_id_;
  std::string topic_name_;
  bool logged_info = false;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<WaypointArray>::SharedPtr wp_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_srv_;
  rclcpp::Publisher<WaypointArray>::SharedPtr visited_waypoints_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr drone_pose_sub_;

  std::vector<Point2D> points_;
  std::vector<double> radius_;
  std::vector<double> weights_;
  Point2D start_;
  Point2D end_;
  bool have_waypoints_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GraspPlannerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
