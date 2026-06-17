// CSV logging patch: no behavior change (best-effort; failure does not stop motion)
// (patch) add COARSE retry + FINE orientation mode + eef_step fallback
// (patch) add FINE orientation blend mode (fixed <-> lookat)
// (patch) add planning_mode: hybrid / ompl_two_stage / ompl_direct
// NOTE: FINE is changed to Cartesian straight approach using computeCartesianPath.
// coarse_to_fine_go_to_leaf5.cpp
//
// Minimal Coarse->Fine->View for noise impact experiments.
// (patch) add timing + reach error + joint-travel metrics to CSV detail (best-effort)
// (patch) fix hybrid Cartesian frame mismatch by transforming poses into MoveIt ref frame.
// Policy: Option B -> COARSE goal is a PoseTarget (position + orientation).
//
// - No segmented motion
// - No runtime obstacle monitor / stop()
// - No path constraints
// - No RTAB-Map param switching
//
// Keep node split (app_node + moveit_node) to avoid executor conflicts.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <functional>
#include <cmath>
#include <array>
#include <limits>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <moveit/move_group_interface/move_group_interface.h>

#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit/robot_state/robot_state.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <rclcpp/parameter_client.hpp>
#include <set>
#include <vector>
#include <future>
#include <thread>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <memory>
#include <string>

// -------------------------
// CSV Logger (best-effort)
// -------------------------
static std::string iso8601_utc_now()
{
  using namespace std::chrono;
  const auto now = system_clock::now();
  const std::time_t t = system_clock::to_time_t(now);
  std::tm tm{};
#if defined(_WIN32)
  gmtime_s(&tm, &t);
#else
  gmtime_r(&t, &tm);
#endif
  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return oss.str();
}

static int64_t unix_ms_now()
{
  using namespace std::chrono;
  return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

// -------------------------
// CSV field escape helper (best-effort, no throw)
// - Replace CR/LF with spaces to keep 1 row = 1 record (robust for tooling).
// - Escape double quotes by doubling them (" -> "") per RFC4180-style CSV.
// -------------------------
static std::string csv_escape_field(std::string s)
{
  // normalize newlines
  for (char &c : s)
  {
    if (c == '\r' || c == '\n') c = ' ';
  }

  // escape double quotes
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s)
  {
    if (c == '"') out += "\"\"";
    else out += c;
  }
  return out;
}

struct CsvLogger
{
  std::mutex mu;
  std::ofstream ofs;
  bool enabled{false};
  bool flush_each{false};
  bool header_written{false};
  std::string path;
  std::string run_id;

  void open_best_effort(const rclcpp::Logger& logger,
                        const std::string& csv_path,
                        const std::string& run)
  {
    std::lock_guard<std::mutex> lk(mu);
    path = csv_path;
    run_id = run;

    try
    {
      // header decision: if file doesn't exist or empty -> write header once
      bool need_header = true;
      {
        std::ifstream ifs(path, std::ios::in | std::ios::binary);
        if (ifs.good())
        {
          ifs.seekg(0, std::ios::end);
          const auto sz = ifs.tellg();
          need_header = (sz <= 0);
        }
      }

      ofs.open(path, std::ios::out | std::ios::app);
      if (!ofs.is_open())
      {
        RCLCPP_WARN(logger, "CSV logger: failed to open '%s' (logging disabled).", path.c_str());
        enabled = false;
        return;
      }
      enabled = true;

      if (need_header)
      {
        ofs << "iso8601_utc,unix_ms,ros_time_sec,run_id,phase,event,status,"
               "eef_step,fraction,points,last_t_sec,"
               "sample,plan_t,exec_t,joint_travel,max_joint_step,"
               "clearance_min,clearance_mean,jerk_rms,jerk_max,ee_jerk_rms,ee_jerk_max,pos_err_m,ang_err_deg,detail\n";
        header_written = true;
        if (flush_each) ofs.flush();
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN(logger, "CSV logger: exception on open (%s). Logging disabled.", e.what());
      enabled = false;
    }
  }

  void row(const rclcpp::Time& ros_now,
           const std::string& phase,
           const std::string& event,
           const std::string& status,
           double eef_step,
           double fraction,
           int points,
           double last_t_sec,
           const std::string& detail)
  {
    std::lock_guard<std::mutex> lk(mu);
    if (!enabled || !ofs.is_open()) return;
    // CSV is best-effort; never throw to affect motion
    try
    {
      const std::string safe_detail = csv_escape_field(detail);

      // Promote known "key=value" tokens from `detail` into dedicated columns for
      // readability / easy pandas parsing. Token must start at string-start or after
      // a space (so "selected_sample=" / "max_joint_step=" don't false-match "sample="
      // / "joint_step="). Value runs to the next space.
      auto field = [&](const char* key) -> std::string {
        const std::string pat = std::string(key) + "=";
        size_t pos = detail.find(pat);
        while (pos != std::string::npos && pos != 0 && detail[pos - 1] != ' ')
          pos = detail.find(pat, pos + 1);
        if (pos == std::string::npos) return "";
        size_t b = pos + pat.size(), e = b;
        while (e < detail.size() && detail[e] != ' ') ++e;
        return detail.substr(b, e - b);
      };

      ofs << iso8601_utc_now() << ","
          << unix_ms_now() << ","
          << std::fixed << std::setprecision(6) << ros_now.seconds() << ","
          << run_id << ","
          << phase << ","
          << event << ","
          << status << ","
          << std::fixed << std::setprecision(6) << eef_step << ","
          << std::fixed << std::setprecision(6) << fraction << ","
          << points << ","
          << std::fixed << std::setprecision(6) << last_t_sec << ","
          << field("sample") << ","
          << field("plan_t") << ","
          << field("exec_t") << ","
          << field("joint_travel") << ","
          << field("max_joint_step") << ","
          << field("clearance_min") << ","
          << field("clearance_mean") << ","
          << field("jerk_rms") << ","
          << field("jerk_max") << ","
          << field("ee_jerk_rms") << ","
          << field("ee_jerk_max") << ","
          << field("pos_err_m") << ","
          << field("ang_err_deg") << ","
          << "\"" << safe_detail << "\""
          << "\n";
      if (flush_each) ofs.flush();
    }
    catch (...) { /* swallow */ }
  }
};

static std::shared_ptr<CsvLogger> g_csv;

static geometry_msgs::msg::Vector3 v3(double x, double y, double z)
{
  geometry_msgs::msg::Vector3 v;
  v.x = x; v.y = y; v.z = z;
  return v;
}

static geometry_msgs::msg::Vector3 v3_sub(const geometry_msgs::msg::Vector3 &a, const geometry_msgs::msg::Vector3 &b)
{
  return v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static geometry_msgs::msg::Vector3 v3_scale(const geometry_msgs::msg::Vector3 &a, double s)
{
  return v3(a.x * s, a.y * s, a.z * s);
}

static double v3_norm(const geometry_msgs::msg::Vector3 &a)
{
  return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}

static geometry_msgs::msg::Vector3 v3_unit(const geometry_msgs::msg::Vector3 &a)
{
  const double n = v3_norm(a);
  if (n < 1e-12) return v3(0, 0, 0);
  return v3_scale(a, 1.0 / n);
}

static geometry_msgs::msg::Vector3 v3_cross(const geometry_msgs::msg::Vector3 &a, const geometry_msgs::msg::Vector3 &b)
{
  return v3(a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x);
}

static bool lookup_tf_blocking(
    tf2_ros::Buffer &tf_buffer,
    const rclcpp::Node::SharedPtr &node,
    const std::string &target,
    const std::string &source,
    geometry_msgs::msg::TransformStamped &out,
    double timeout_sec)
{
  const auto logger = node->get_logger();
  const auto clock = node->get_clock();
  const auto start = clock->now();
  rclcpp::Rate rate(50);

  while (rclcpp::ok())
  {
    try
    {
      out = tf_buffer.lookupTransform(target, source, tf2::TimePointZero);
      return true;
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN_THROTTLE(logger, *clock, 2000,
                           "Waiting TF %s -> %s: %s",
                           target.c_str(), source.c_str(), ex.what());
    }

    if ((clock->now() - start).seconds() > timeout_sec)
      return false;

    rate.sleep();
  }
  return false;
}

static geometry_msgs::msg::Vector3 pos_from_tf(const geometry_msgs::msg::TransformStamped &T)
{
  return v3(T.transform.translation.x, T.transform.translation.y, T.transform.translation.z);
}

// -------------------------
// Lightweight metrics helpers (best-effort)
// -------------------------
static double quat_angle_deg(const geometry_msgs::msg::Quaternion& a_msg,
                             const geometry_msgs::msg::Quaternion& b_msg)
{
  tf2::Quaternion a, b;
  tf2::fromMsg(a_msg, a);
  tf2::fromMsg(b_msg, b);
  a.normalize();
  b.normalize();
  // shortest angle between orientations: 2*acos(|dot|)
  const double dot = std::abs(a.dot(b));
  const double d = std::min(1.0, std::max(-1.0, dot));
  const double ang = 2.0 * std::acos(d);
  return ang * 180.0 / M_PI;
}

static double pos_err_m(const geometry_msgs::msg::Point& p,
                        const geometry_msgs::msg::Point& q)
{
  const double dx = p.x - q.x;
  const double dy = p.y - q.y;
  const double dz = p.z - q.z;
  return std::sqrt(dx*dx + dy*dy + dz*dz);
}

// -------------------------
// TF pose transform helper (best-effort)
// - Transform PoseStamped into target_frame using tf_buffer
// - Returns false on TF failure (caller decides fallback)
// -------------------------
static bool transform_pose_stamped(
    tf2_ros::Buffer &tf_buffer,
    const rclcpp::Logger &logger,
    const geometry_msgs::msg::PoseStamped &in,
    const std::string &target_frame,
    geometry_msgs::msg::PoseStamped &out,
    double timeout_sec)
{
  if (target_frame.empty() || in.header.frame_id.empty() || in.header.frame_id == target_frame)
  {
    out = in;
    if (!target_frame.empty()) out.header.frame_id = target_frame;
    return true;
  }

  try
  {
    // Use latest available transform.
    const auto tf = tf_buffer.lookupTransform(
        target_frame, in.header.frame_id, tf2::TimePointZero,
        tf2::durationFromSec(timeout_sec));
    tf2::doTransform(in, out, tf);
    out.header.frame_id = target_frame;
    return true;
  }
  catch (const std::exception &e)
  {
    RCLCPP_WARN(logger, "Failed to transform pose %s -> %s: %s",
                in.header.frame_id.c_str(), target_frame.c_str(), e.what());
    return false;
  }
}

static void traj_joint_travel_metrics(const trajectory_msgs::msg::JointTrajectory& jt,
                                      double& travel_sum_rad,
                                      double& max_step_rad)
{
  travel_sum_rad = 0.0;
  max_step_rad = 0.0;
  if (jt.points.size() < 2) return;

  const size_t nj = jt.joint_names.size();
  if (nj == 0) return;

  for (size_t k = 1; k < jt.points.size(); ++k)
  {
    const auto& p0 = jt.points[k - 1].positions;
    const auto& p1 = jt.points[k].positions;
    if (p0.size() != nj || p1.size() != nj) continue;

    for (size_t j = 0; j < nj; ++j)
    {
      const double d = std::abs(p1[j] - p0[j]);
      travel_sum_rad += d;
      if (d > max_step_rad) max_step_rad = d;
    }
  }
}

static std::string fmt_kv_metrics(double plan_t_sec,
                                  double exec_t_sec,
                                  double travel_sum_rad,
                                  double max_step_rad,
                                  double pos_err,
                                  double ang_err_deg,
                                  const std::string& extra = std::string())
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6)
      << "plan_t=" << plan_t_sec
      << " exec_t=" << exec_t_sec
      << " joint_travel=" << travel_sum_rad
      << " max_joint_step=" << max_step_rad
      << " pos_err_m=" << pos_err
      << " ang_err_deg=" << ang_err_deg;
  if (!extra.empty())
    oss << " " << extra;
  return oss.str();
}

// Smoothness (jerk) metrics over a (time-parameterized) trajectory.
//  - joint-space jerk = d(accel)/dt (from accelerations; fallback 3rd diff of positions)
//  - EE-space jerk    = |d^3(EE_pos)/dt^3| via FK + successive finite differences
// Reports RMS and max for both. Best-effort; 0 if not computable.
static void compute_jerk_metrics(const trajectory_msgs::msg::JointTrajectory& jt,
                                 const moveit::core::RobotModelConstPtr& model,
                                 const std::string& ee_link,
                                 double& jerk_rms, double& jerk_max,
                                 double& ee_jerk_rms, double& ee_jerk_max)
{
  jerk_rms = jerk_max = ee_jerk_rms = ee_jerk_max = 0.0;
  const auto& pts = jt.points;
  const size_t N = pts.size();
  const size_t nj = jt.joint_names.size();
  if (N < 4 || nj == 0) return;
  auto tsec = [&](size_t k){ return rclcpp::Duration(pts[k].time_from_start).seconds(); };

  // ---- joint-space ----
  bool have_acc = true;
  for (size_t k = 0; k < N; ++k) if (pts[k].accelerations.size() != nj) { have_acc = false; break; }
  {
    double sumsq = 0.0; long cnt = 0;
    if (have_acc)
    {
      for (size_t k = 1; k < N; ++k)
      {
        const double dt = tsec(k) - tsec(k - 1); if (dt <= 1e-9) continue;
        for (size_t j = 0; j < nj; ++j)
        {
          const double jk = (pts[k].accelerations[j] - pts[k - 1].accelerations[j]) / dt;
          sumsq += jk * jk; jerk_max = std::max(jerk_max, std::fabs(jk)); ++cnt;
        }
      }
    }
    else
    {
      for (size_t k = 2; k + 1 < N; ++k)
      {
        const double dt = (tsec(k + 1) - tsec(k - 2)) / 3.0; if (dt <= 1e-9) continue;
        for (size_t j = 0; j < nj && j < pts[k].positions.size(); ++j)
        {
          const double jk = (pts[k + 1].positions[j] - 3.0 * pts[k].positions[j]
                             + 3.0 * pts[k - 1].positions[j] - pts[k - 2].positions[j]) / (dt * dt * dt);
          sumsq += jk * jk; jerk_max = std::max(jerk_max, std::fabs(jk)); ++cnt;
        }
      }
    }
    if (cnt > 0) jerk_rms = std::sqrt(sumsq / cnt);
  }

  // ---- EE-space ----
  if (model && !ee_link.empty() && model->hasLinkModel(ee_link))
  {
    moveit::core::RobotState rs(model);
    rs.setToDefaultValues();
    std::vector<std::array<double, 3>> p(N);
    for (size_t k = 0; k < N; ++k)
    {
      for (size_t j = 0; j < nj && j < pts[k].positions.size(); ++j)
        rs.setVariablePosition(jt.joint_names[j], pts[k].positions[j]);
      rs.update();
      const auto& T = rs.getGlobalLinkTransform(ee_link);
      p[k] = { T.translation().x(), T.translation().y(), T.translation().z() };
    }
    auto deriv = [&](const std::vector<std::array<double, 3>>& f){
      std::vector<std::array<double, 3>> d(f.size(), {0, 0, 0});
      for (size_t k = 1; k < f.size(); ++k)
      {
        double dt = tsec(k) - tsec(k - 1); if (dt <= 1e-9) dt = 1e-9;
        for (int c = 0; c < 3; ++c) d[k][c] = (f[k][c] - f[k - 1][c]) / dt;
      }
      return d;
    };
    const auto vel = deriv(p), acc = deriv(vel), jrk = deriv(acc);
    double sumsq = 0.0; long cnt = 0;
    for (size_t k = 3; k < N; ++k)  // skip first samples (finite-diff warm-up)
    {
      const double m = std::sqrt(jrk[k][0] * jrk[k][0] + jrk[k][1] * jrk[k][1] + jrk[k][2] * jrk[k][2]);
      sumsq += m * m; ee_jerk_max = std::max(ee_jerk_max, m); ++cnt;
    }
    if (cnt > 0) ee_jerk_rms = std::sqrt(sumsq / cnt);
  }
}

// Append jerk metrics as "key=value" tokens (auto-promoted to CSV columns).
static std::string fmt_jerk(double jr, double jm, double er, double em)
{
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << "jerk_rms=" << jr << " jerk_max=" << jm
    << " ee_jerk_rms=" << er << " ee_jerk_max=" << em;
  return o.str();
}

// Given a prebuilt planning scene (octomap + floor + ACM snapshot), compute the
// robot<->obstacle distance at each trajectory waypoint and return min & mean.
// distanceToCollision() is ACM-aware (base<->floor allowed) and excludes self.
// Best-effort: leaves cmin/cmean = -1 on failure.
static void compute_clearance(const planning_scene::PlanningScenePtr& scene,
                              const trajectory_msgs::msg::JointTrajectory& jt,
                              double& cmin, double& cmean)
{
  cmin = cmean = std::nan("");   // NaN = "not computed" (distinct from a real negative clearance)
  if (!scene || jt.points.empty()) return;
  try
  {
    moveit::core::RobotState& st = scene->getCurrentStateNonConst();
    const size_t nj = jt.joint_names.size();
    double mn = std::numeric_limits<double>::max(), sum = 0.0; long cnt = 0;
    for (const auto& pt : jt.points)
    {
      for (size_t j = 0; j < nj && j < pt.positions.size(); ++j)
        st.setVariablePosition(jt.joint_names[j], pt.positions[j]);
      st.update();
      // Unpadded geometric distance robot<->world (m), ACM-aware (base<->floor allowed).
      // Negative = penetration in the collision model = the "most dangerous" signal -> keep it.
      double d = scene->distanceToCollisionUnpadded(st);
      if (!std::isfinite(d) || d > 1e3) d = 1e3;           // "no nearby obstacle" cap
      mn = std::min(mn, d); sum += d; ++cnt;
    }
    if (cnt > 0) { cmin = mn; cmean = sum / cnt; }
  }
  catch (...) { cmin = cmean = std::nan(""); }
}

// Clearance evaluator injected into the motion helpers: (trajectory) -> (min, mean).
using ClearanceFn = std::function<void(const trajectory_msgs::msg::JointTrajectory&, double&, double&)>;

// Build "clearance_min=.. clearance_mean=.." (empty if evaluator absent/failed).
static std::string eval_clearance_kv(const ClearanceFn& fn,
                                     const trajectory_msgs::msg::JointTrajectory& jt)
{
  if (!fn) return "";
  double cmn = std::nan(""), cme = std::nan("");
  fn(jt, cmn, cme);
  if (std::isnan(cmn)) return "";   // only suppress "not computed"; negative is a real (danger) value
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << " clearance_min=" << cmn << " clearance_mean=" << cme;
  return o.str();
}

// Look-at pose builder: +Z points to target
static geometry_msgs::msg::Quaternion quat_from_R(
    const geometry_msgs::msg::Vector3 &x_axis,
    const geometry_msgs::msg::Vector3 &y_axis,
    const geometry_msgs::msg::Vector3 &z_axis)
{
  const double r00 = x_axis.x, r01 = y_axis.x, r02 = z_axis.x;
  const double r10 = x_axis.y, r11 = y_axis.y, r12 = z_axis.y;
  const double r20 = x_axis.z, r21 = y_axis.z, r22 = z_axis.z;

  geometry_msgs::msg::Quaternion q;
  const double tr = r00 + r11 + r22;

  if (tr > 0.0)
  {
    const double S = std::sqrt(tr + 1.0) * 2.0;
    q.w = 0.25 * S;
    q.x = (r21 - r12) / S;
    q.y = (r02 - r20) / S;
    q.z = (r10 - r01) / S;
  }
  else if ((r00 > r11) && (r00 > r22))
  {
    const double S = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
    q.w = (r21 - r12) / S;
    q.x = 0.25 * S;
    q.y = (r01 + r10) / S;
    q.z = (r02 + r20) / S;
  }
  else if (r11 > r22)
  {
    const double S = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
    q.w = (r02 - r20) / S;
    q.x = (r01 + r10) / S;
    q.y = 0.25 * S;
    q.z = (r12 + r21) / S;
  }
  else
  {
    const double S = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
    q.w = (r10 - r01) / S;
    q.x = (r02 + r20) / S;
    q.y = (r12 + r21) / S;
    q.z = 0.25 * S;
  }
  return q;
}

static geometry_msgs::msg::PoseStamped make_lookat_pose(
    const std::string &frame_id,
    const geometry_msgs::msg::Vector3 &target_pos_world,
    const geometry_msgs::msg::Vector3 &world_up,
    const geometry_msgs::msg::Vector3 &desired_pos_world)
{
  geometry_msgs::msg::Vector3 z = v3_sub(target_pos_world, desired_pos_world);
  z = v3_unit(z);
  if (v3_norm(z) < 1e-9) z = v3(0, 0, 1);

  geometry_msgs::msg::Vector3 x = v3_cross(world_up, z);
  if (v3_norm(x) < 1e-9) x = v3_cross(v3(0, 1, 0), z);
  x = v3_unit(x);

  geometry_msgs::msg::Vector3 y = v3_cross(z, x);
  y = v3_unit(y);

  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame_id;
  p.pose.position.x = desired_pos_world.x;
  p.pose.position.y = desired_pos_world.y;
  p.pose.position.z = desired_pos_world.z;
  p.pose.orientation = quat_from_R(x, y, z);
  return p;
}

// Convert goal pose expressed for camera_frame into ee_link pose (world_frame basis).
// If camera_frame == ee_link, returns unchanged.
static bool convert_goal_pose_for_ee(
    tf2_ros::Buffer &tf_buffer,
    const rclcpp::Logger &logger,
    const std::string &camera_frame,
    const std::string &ee_link,
    const geometry_msgs::msg::PoseStamped &goal_in_camera,
    geometry_msgs::msg::PoseStamped &out_goal,
    double tf_timeout_sec = 5.0)
{
  if (camera_frame.empty() || camera_frame == ee_link)
  {
    out_goal = goal_in_camera;
    return true;
  }

  // Wait for the (static) camera->ee transform. On startup the node's TF buffer
  // may not be populated yet (the background listener thread fills it shortly
  // after), so retry the lookup until available or timeout instead of failing
  // on the very first attempt.
  geometry_msgs::msg::TransformStamped cam_T_ee_msg;
  {
    const auto t_start = std::chrono::steady_clock::now();
    bool got = false;
    while (rclcpp::ok())
    {
      try
      {
        cam_T_ee_msg = tf_buffer.lookupTransform(camera_frame, ee_link, tf2::TimePointZero);
        got = true;
        break;
      }
      catch (const tf2::TransformException &) { /* not ready yet; retry */ }
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count() > tf_timeout_sec)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (!got)
    {
      RCLCPP_WARN(logger, "Failed to convert goal pose from %s to %s: transform unavailable after %.1fs",
                  camera_frame.c_str(), ee_link.c_str(), tf_timeout_sec);
      out_goal = goal_in_camera;
      return false;
    }
  }

  try
  {
    tf2::Transform cam_T_ee;
    tf2::fromMsg(cam_T_ee_msg.transform, cam_T_ee);

    tf2::Transform world_T_cam;
    tf2::fromMsg(goal_in_camera.pose, world_T_cam);
    const tf2::Transform world_T_ee = world_T_cam * cam_T_ee;

    out_goal = goal_in_camera;
    out_goal.pose.position.x = world_T_ee.getOrigin().x();
    out_goal.pose.position.y = world_T_ee.getOrigin().y();
    out_goal.pose.position.z = world_T_ee.getOrigin().z();
    out_goal.pose.orientation = tf2::toMsg(world_T_ee.getRotation());
    return true;
  }
  catch (const std::exception &e)
  {
    RCLCPP_WARN(logger, "Failed to convert goal pose from %s to %s: %s",
                camera_frame.c_str(), ee_link.c_str(), e.what());
    out_goal = goal_in_camera;
    return false;
  }
}

// ---- Diagnostics helpers ----
static std::vector<double> get_current_joint_positions(
    const moveit::core::RobotStatePtr& state,
    const std::vector<std::string>& joint_names)
{
  std::vector<double> q;
  q.resize(joint_names.size(), 0.0);
  for (size_t i = 0; i < joint_names.size(); ++i)
  {
    q[i] = state->getVariablePosition(joint_names[i]);
  }
  return q;
}

static double max_abs_diff(const std::vector<double>& a, const std::vector<double>& b)
{
  const size_t n = std::min(a.size(), b.size());
  double m = 0.0;
  for (size_t i = 0; i < n; ++i)
  {
    m = std::max(m, std::abs(a[i] - b[i]));
  }
  return m;
}

static void log_joint_diff_if_large(
    const rclcpp::Logger& logger,
    const std::vector<std::string>& names,
    const std::vector<double>& a,
    const std::vector<double>& b,
    double warn_thr_rad,
    const char* label_a,
    const char* label_b)
{
  const double m = max_abs_diff(a, b);
  if (m < warn_thr_rad) return;

  RCLCPP_WARN(logger,
              "Start-state mismatch detected (max |%s-%s| = %.6f rad, thr=%.6f rad). "
              "This can cause an initial 'jump' before the Cartesian segment.",
              label_a, label_b, m, warn_thr_rad);
  for (size_t i = 0; i < names.size() && i < a.size() && i < b.size(); ++i)
  {
    const double d = a[i] - b[i];
    if (std::abs(d) >= warn_thr_rad)
    {
      RCLCPP_WARN(logger, "  joint=%s  %s=%.6f  %s=%.6f  diff=%.6f",
                  names[i].c_str(), label_a, a[i], label_b, b[i], d);
    }
  }
}

static void copy_moveit_description_params(
    const rclcpp::Node::SharedPtr& app_node,
    const rclcpp::Node::SharedPtr& moveit_node)
{
  (void)app_node;
  const auto logger = moveit_node->get_logger();

  auto params_client = std::make_shared<rclcpp::AsyncParametersClient>(moveit_node, "move_group");

  if (!params_client->wait_for_service(std::chrono::seconds(5)))
  {
    RCLCPP_WARN(logger, "Parameter service for /move_group not available; MoveIt params not copied.");
    return;
  }

  std::set<std::string> names;

  auto add_prefix = [&](const std::string &prefix)
  {
    auto list_fut = params_client->list_parameters({prefix}, 50);
    if (list_fut.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
      RCLCPP_WARN(logger, "list_parameters timeout for prefix: %s", prefix.c_str());
      return;
    }
    const auto list = list_fut.get();
    names.insert(list.names.begin(), list.names.end());
  };

  add_prefix("robot_description");
  add_prefix("robot_description_semantic");
  add_prefix("robot_description_kinematics");
  add_prefix("robot_description_planning");

  if (names.empty())
  {
    RCLCPP_WARN(logger, "list_parameters returned empty; fallback to direct get.");

    std::vector<std::string> fallback = {
      "robot_description",
      "robot_description_semantic",
      "robot_description_kinematics",
      "robot_description_planning"
    };

    auto get_fut = params_client->get_parameters(fallback);
    if (get_fut.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
      RCLCPP_WARN(logger, "get_parameters timeout for fallback keys.");
      return;
    }

    const auto params = get_fut.get();
    (void)moveit_node->set_parameters(params);
    RCLCPP_INFO(logger, "Copied %zu MoveIt description parameters from /move_group (fallback).", params.size());
    return;
  }

  std::vector<std::string> name_vec(names.begin(), names.end());
  auto get_fut = params_client->get_parameters(name_vec);
  if (get_fut.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    RCLCPP_WARN(logger, "get_parameters timeout for MoveIt description parameters.");
    return;
  }

  const auto params = get_fut.get();
  (void)moveit_node->set_parameters(params);
  RCLCPP_INFO(logger, "Copied %zu MoveIt description parameters from /move_group.", params.size());
}

static geometry_msgs::msg::Vector3 compute_leaf_pre_position(
    const geometry_msgs::msg::Vector3 &cam_pos_world,
    const geometry_msgs::msg::Vector3 &leaf_pos_world,
    double pre_back_m,
    double pre_down_m,
    double min_xy_norm_eps = 1e-6)
{
  geometry_msgs::msg::Vector3 v = v3_sub(leaf_pos_world, cam_pos_world);

  geometry_msgs::msg::Vector3 vxy = v3(v.x, v.y, 0.0);
  const double nxy = v3_norm(vxy);

  geometry_msgs::msg::Vector3 dir_xy = v3(1, 0, 0);
  if (nxy > min_xy_norm_eps)
    dir_xy = v3_scale(vxy, 1.0 / nxy);

  geometry_msgs::msg::Vector3 pre = leaf_pos_world;
  pre = v3_sub(pre, v3_scale(dir_xy, pre_back_m));
  pre = v3_sub(pre, v3(0, 0, pre_down_m));
  return pre;
}

static geometry_msgs::msg::Quaternion slerp_quat_msg(
    const geometry_msgs::msg::Quaternion& qa_msg,
    const geometry_msgs::msg::Quaternion& qb_msg,
    double t)
{
  if (t < 0.0) t = 0.0;
  if (t > 1.0) t = 1.0;

  tf2::Quaternion qa, qb;
  tf2::fromMsg(qa_msg, qa);
  tf2::fromMsg(qb_msg, qb);

  qa.normalize();
  qb.normalize();

  tf2::Quaternion q = qa.slerp(qb, t);
  q.normalize();

  return tf2::toMsg(q);
}

// Format the goal joint configuration (last trajectory point) for CSV logging.
// Used to classify which IK branch (wrist posture) a candidate landed in.
static std::string fmt_qend(const trajectory_msgs::msg::JointTrajectory& jt)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4) << "qend=[";
  if (!jt.points.empty())
  {
    const auto& q = jt.points.back().positions;
    for (size_t j = 0; j < q.size(); ++j)
    {
      if (j) oss << "|";
      oss << q[j];
    }
  }
  oss << "]";
  return oss.str();
}

// Per-candidate evaluation result for best-of-K selection. Lower `cost` = better.
struct CandEval { double cost; std::string detail; };

// Plan up to `plan_samples` candidates from the current state, log each candidate,
// then EXECUTE ONLY the best one (lowest cost).
//   - cand_eval == nullptr : cost = joint_travel (legacy: shortest COARSE/FINE).
//   - cand_eval != nullptr : caller scores each candidate by the *downstream FINE
//       outcome* given the candidate's COARSE-goal joint state. Used to drive the
//       COARSE IK-branch choice:
//         hybrid       -> cost encodes "max FINE Cartesian fraction, then min travel"
//         ompl_two_stage -> cost = coarse_travel + predicted FINE-OMPL travel (全体最短)
// plan_samples=1 reproduces the old first-success behavior.
static bool plan_and_execute_pose_with_retry(
    const rclcpp::Logger &logger,
    moveit::planning_interface::MoveGroupInterface &move_group,
    const geometry_msgs::msg::PoseStamped &goal_ee,
    const std::string &ee_link_for_target,
    const std::string &phase,
    int max_tries,
    double sleep_sec,
    const rclcpp::Time& stamp,
    int plan_samples = 1,
    std::function<CandEval(double, const moveit::core::RobotState&)> cand_eval = nullptr,
    ClearanceFn clearance_fn = nullptr)
{
  if (max_tries < 1) max_tries = 1;
  if (sleep_sec < 0.0) sleep_sec = 0.0;
  if (plan_samples < 1) plan_samples = 1;

  for (int i = 1; i <= max_tries; ++i)
  {
    if (i > 1)
    {
      RCLCPP_WARN(logger, "%s retry %d/%d ...", phase.c_str(), i, max_tries);
      if (sleep_sec > 0.0)
        std::this_thread::sleep_for(std::chrono::duration<double>(sleep_sec));
    }

    if (g_csv)
      g_csv->row(stamp, phase, "TRY", "BEGIN",
                 0.0, 0.0, 0, 0.0, "try=" + std::to_string(i));

    // --- best-of-K candidate generation (plan only, no execution yet) ---
    moveit::planning_interface::MoveGroupInterface::Plan best_plan;
    bool have_best = false;
    double best_travel = 0.0, best_max_step = 0.0, best_plan_t = 0.0;
    double best_cost = 0.0;
    std::string best_detail;
    int best_sample = -1;

    for (int s = 1; s <= plan_samples; ++s)
    {
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      move_group.clearPoseTargets();
      move_group.setStartStateToCurrentState();
      move_group.setPoseTarget(goal_ee, ee_link_for_target);

      const auto t_plan0 = std::chrono::steady_clock::now();
      auto pret = move_group.plan(plan);
      const auto t_plan1 = std::chrono::steady_clock::now();
      const double plan_t_sec =
          std::chrono::duration_cast<std::chrono::duration<double>>(t_plan1 - t_plan0).count();

      if (pret != moveit::core::MoveItErrorCode::SUCCESS)
      {
        RCLCPP_WARN(logger, "%s sample %d/%d PLAN failed (MoveItErrorCode=%d).",
                    phase.c_str(), s, plan_samples, pret.val);
        if (g_csv)
          g_csv->row(stamp, phase, "CAND", "PLAN_FAIL",
                     0.0, 0.0, 0, 0.0,
                     "try=" + std::to_string(i) + " sample=" + std::to_string(s) +
                     " code=" + std::to_string(pret.val));
        continue;
      }

      double travel_sum_rad = 0.0, max_step_rad = 0.0;
      traj_joint_travel_metrics(plan.trajectory_.joint_trajectory, travel_sum_rad, max_step_rad);
      const int n_pts = static_cast<int>(plan.trajectory_.joint_trajectory.points.size());

      // Evaluate this candidate by the downstream FINE outcome (dry-run, no execution):
      // set a virtual start state at the candidate's COARSE-goal joint config and ask
      // the caller-provided scorer. Default cost = joint_travel (lower is better).
      CandEval ev{travel_sum_rad, ""};
      if (cand_eval)
      {
        const auto& cjt = plan.trajectory_.joint_trajectory;
        if (!cjt.points.empty())
        {
          moveit::core::RobotState cand_state(move_group.getRobotModel());
          cand_state.setToDefaultValues();
          const auto& endp = cjt.points.back().positions;
          for (size_t k = 0; k < cjt.joint_names.size() && k < endp.size(); ++k)
            cand_state.setVariablePosition(cjt.joint_names[k], endp[k]);
          cand_state.update();
          ev = cand_eval(travel_sum_rad, cand_state);
        }
      }

      // Log every candidate so a post-hoc tool can see what was attempted.
      if (g_csv)
        g_csv->row(stamp, phase, "CAND", "PLANNED",
                   0.0, 0.0, n_pts, 0.0,
                   "try=" + std::to_string(i) + " sample=" + std::to_string(s) +
                   " cost=" + std::to_string(ev.cost) +
                   (ev.detail.empty() ? "" : (" " + ev.detail)) + " " +
                   fmt_kv_metrics(plan_t_sec, 0.0, travel_sum_rad, max_step_rad, 0.0, 0.0,
                                  fmt_qend(plan.trajectory_.joint_trajectory)));

      if (!have_best || ev.cost < best_cost)
      {
        have_best = true;
        best_plan = plan;
        best_travel = travel_sum_rad;
        best_max_step = max_step_rad;
        best_plan_t = plan_t_sec;
        best_cost = ev.cost;
        best_detail = ev.detail;
        best_sample = s;
      }
    }

    if (!have_best)
    {
      RCLCPP_WARN(logger, "%s try %d: no valid candidate among %d samples.",
                  phase.c_str(), i, plan_samples);
      continue;  // outer retry
    }

    // --- select & execute the best (lowest-cost) candidate ---
    if (g_csv)
      g_csv->row(stamp, phase, "SELECT", "OK",
                 0.0, 0.0, 0, 0.0,
                 "try=" + std::to_string(i) + " selected_sample=" + std::to_string(best_sample) +
                 " n_samples=" + std::to_string(plan_samples) +
                 " select_by=" + std::string(cand_eval ? "fine_outcome" : "joint_travel") +
                 " cost=" + std::to_string(best_cost) +
                 (best_detail.empty() ? "" : (" " + best_detail)) + " " +
                 fmt_kv_metrics(best_plan_t, 0.0, best_travel, best_max_step, 0.0, 0.0));

    RCLCPP_INFO(logger, "%s: executing best-of-%d sample=%d (cost=%.4f joint_travel=%.4f).",
                phase.c_str(), plan_samples, best_sample, best_cost, best_travel);

    move_group.setStartStateToCurrentState();  // undo any dry-run start-state changes

    const auto t_exec0 = std::chrono::steady_clock::now();
    auto eret = move_group.execute(best_plan);
    const auto t_exec1 = std::chrono::steady_clock::now();
    const double exec_t_sec =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_exec1 - t_exec0).count();
    if (eret != moveit::core::MoveItErrorCode::SUCCESS)
    {
      RCLCPP_WARN(logger, "%s EXEC failed (MoveItErrorCode=%d).", phase.c_str(), eret.val);
      if (g_csv)
        g_csv->row(stamp, phase, "TRY", "EXEC_FAIL",
                   0.0, 0.0, 0, 0.0,
                   "try=" + std::to_string(i) + " selected_sample=" + std::to_string(best_sample) +
                   " code=" + std::to_string(eret.val) +
                   " " + fmt_kv_metrics(best_plan_t, exec_t_sec, best_travel, best_max_step, 0.0, 0.0));
      continue;  // arm may have moved; outer retry re-plans from current state
    }

    // Reach error (best-effort; one pose query)
    double perr = 0.0, aerr = 0.0;
    try
    {
      const auto now_ps = move_group.getCurrentPose(ee_link_for_target);
      perr = pos_err_m(now_ps.pose.position, goal_ee.pose.position);
      aerr = quat_angle_deg(now_ps.pose.orientation, goal_ee.pose.orientation);
    }
    catch (...) { /* swallow */ }

    double jr = 0, jm = 0, er = 0, em = 0;
    compute_jerk_metrics(best_plan.trajectory_.joint_trajectory, move_group.getRobotModel(),
                         ee_link_for_target, jr, jm, er, em);
    const std::string extra = fmt_jerk(jr, jm, er, em) +
                              eval_clearance_kv(clearance_fn, best_plan.trajectory_.joint_trajectory);
    if (g_csv)
      g_csv->row(stamp, phase, "TRY", "SUCCESS",
                 0.0, 0.0, 0, 0.0,
                 "try=" + std::to_string(i) + " selected_sample=" + std::to_string(best_sample) + " " +
                 fmt_kv_metrics(best_plan_t, exec_t_sec, best_travel, best_max_step, perr, aerr, extra));
    return true;
  }
  return false;
}

// Cartesian straight-line motion (EEF) from current pose to goal pose.
static bool execute_cartesian_to_pose(
    const rclcpp::Logger &logger,
    tf2_ros::Buffer &tf_buffer,
    moveit::planning_interface::MoveGroupInterface &move_group,
    const geometry_msgs::msg::PoseStamped &goal_ee,
    const std::string &ee_link,
    double tf_timeout_sec,
    double eef_step,
    double jump_threshold,
    double min_fraction,
    bool avoid_collisions,
    double vel_scale,
    double acc_scale,
    double p0_warn_rad,
    const rclcpp::Time& stamp,
    ClearanceFn clearance_fn = nullptr)
{
  move_group.setStartStateToCurrentState();
  move_group.clearPoseTargets();

  const auto ref = move_group.getPoseReferenceFrame();
  const auto start_ps_raw = move_group.getCurrentPose(ee_link);

  // Transform start/goal into MoveIt reference frame (ref) for Cartesian planning.
  geometry_msgs::msg::PoseStamped start_ps;
  geometry_msgs::msg::PoseStamped goal_ps;

  // start pose: best-effort (used for logging only)
  if (!transform_pose_stamped(tf_buffer, logger, start_ps_raw, ref, start_ps, tf_timeout_sec))
  {
    start_ps = start_ps_raw;  // fallback
  }

  // goal pose: must be in ref frame for computeCartesianPath waypoints
  if (!transform_pose_stamped(tf_buffer, logger, goal_ee, ref, goal_ps, tf_timeout_sec))
  {
    RCLCPP_ERROR(logger, "Goal pose TF transform failed: goal=%s -> ref=%s",
                 goal_ee.header.frame_id.c_str(), ref.c_str());
    return false;
  }

  RCLCPP_INFO(logger, "EEF frames: ref=%s start=%s goal=%s",
              ref.c_str(),
              start_ps.header.frame_id.c_str(),
              goal_ps.header.frame_id.c_str());

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.reserve(1);
  waypoints.push_back(goal_ps.pose);

  moveit_msgs::msg::RobotTrajectory traj_msg;
  const auto t_cart0 = std::chrono::steady_clock::now();
  const double fraction =
      move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, traj_msg, avoid_collisions);
  const auto t_cart1 = std::chrono::steady_clock::now();
  const double cart_t_sec =
      std::chrono::duration_cast<std::chrono::duration<double>>(t_cart1 - t_cart0).count();

  if (g_csv)
    g_csv->row(stamp, "FINE", "CARTESIAN", "COMPUTED",
               eef_step, fraction,
               static_cast<int>(traj_msg.joint_trajectory.points.size()),
               0.0, "jump=" + std::to_string(jump_threshold) + " cart_t=" + std::to_string(cart_t_sec));

  auto &jt = traj_msg.joint_trajectory;

  if (jt.joint_names.empty())
  {
    auto robot_model_for_names = move_group.getRobotModel();
    auto jmg = robot_model_for_names
                 ? robot_model_for_names->getJointModelGroup(move_group.getName())
                 : nullptr;

    if (!jmg)
    {
      RCLCPP_ERROR(logger, "JointModelGroup is null; cannot fill joint_names.");
      return false;
    }

    jt.joint_names = jmg->getVariableNames();
    RCLCPP_WARN(logger, "traj joint_names was empty -> filled from JointModelGroup (%zu joints).",
                jt.joint_names.size());
  }

  if (jt.points.empty())
  {
    RCLCPP_ERROR(logger, "Cartesian trajectory has 0 points.");
    return false;
  }

  const std::vector<double> traj_first_pos = jt.points.front().positions;

  RCLCPP_INFO(logger, "CartesianPath fraction=%.3f (min=%.3f) eef_step=%.4f jump=%.3f",
              fraction, min_fraction, eef_step, jump_threshold);

  const double last_t_before =
      jt.points.empty() ? -1.0 : rclcpp::Duration(jt.points.back().time_from_start).seconds();
  RCLCPP_INFO(logger, "traj(before retime): joints=%zu points=%zu last_t=%.6f",
              jt.joint_names.size(), jt.points.size(), last_t_before);

  if (g_csv)
    g_csv->row(stamp, "FINE", "TRAJ", "BEFORE_RETIME",
               eef_step, fraction, static_cast<int>(jt.points.size()),
               last_t_before, "joints=" + std::to_string(jt.joint_names.size()));

  if (fraction < min_fraction)
  {
    RCLCPP_ERROR(logger, "Cartesian path fraction too low: %.3f < %.3f", fraction, min_fraction);
    if (g_csv)
      g_csv->row(stamp, "FINE", "CARTESIAN", "FRACTION_LOW",
                 eef_step, fraction, static_cast<int>(jt.points.size()), last_t_before,
                 "min_fraction=" + std::to_string(min_fraction));
    return false;
  }

  const size_t nj = jt.joint_names.size();
  const size_t np = jt.points.front().positions.size();
  if (nj == 0 || np == 0 || nj != np)
  {
    RCLCPP_ERROR(logger, "Trajectory dimension mismatch: joint_names=%zu point.positions=%zu", nj, np);
    return false;
  }

  auto robot_model = move_group.getRobotModel();
  if (!robot_model)
  {
    RCLCPP_ERROR(logger, "RobotModel is null; abort.");
    return false;
  }

  auto current_state = move_group.getCurrentState(5.0);
  if (!current_state)
  {
    RCLCPP_ERROR(logger, "CurrentState is null; abort.");
    return false;
  }

  {
    const auto q_now = get_current_joint_positions(current_state, jt.joint_names);
    if (traj_first_pos.size() == q_now.size())
    {
      log_joint_diff_if_large(logger, jt.joint_names, q_now, traj_first_pos,
                              p0_warn_rad, "q_now", "traj_p0");
    }
  }

  trajectory_msgs::msg::JointTrajectoryPoint p0;
  p0.positions.resize(jt.joint_names.size());
  for (size_t i = 0; i < jt.joint_names.size(); ++i)
  {
    const auto *jm = current_state->getJointModel(jt.joint_names[i]);
    if (!jm)
    {
      RCLCPP_ERROR(logger, "CurrentState has no joint model for '%s'", jt.joint_names[i].c_str());
      return false;
    }
    p0.positions[i] = current_state->getVariablePosition(jt.joint_names[i]);
  }
  p0.velocities.assign(jt.joint_names.size(), 0.0);
  p0.accelerations.assign(jt.joint_names.size(), 0.0);
  p0.time_from_start = rclcpp::Duration(0, 0);

  jt.points.insert(jt.points.begin(), p0);

  for (auto &pt : jt.points)
  {
    if (pt.velocities.size() != nj)     pt.velocities.assign(nj, 0.0);
    if (pt.accelerations.size() != nj) pt.accelerations.assign(nj, 0.0);
  }

  robot_trajectory::RobotTrajectory rt(robot_model, move_group.getName());
  rt.setRobotTrajectoryMsg(*current_state, traj_msg);

  trajectory_processing::IterativeParabolicTimeParameterization iptp;
  if (!iptp.computeTimeStamps(rt, vel_scale, acc_scale))
  {
    RCLCPP_ERROR(logger, "Time parameterization failed; abort.");
    return false;
  }
  rt.getRobotTrajectoryMsg(traj_msg);

  auto &jt_after = traj_msg.joint_trajectory;
  const double last_t_after =
      jt_after.points.empty() ? -1.0 : rclcpp::Duration(jt_after.points.back().time_from_start).seconds();
  RCLCPP_INFO(logger, "traj(after retime): joints=%zu points=%zu last_t=%.6f",
              jt_after.joint_names.size(), jt_after.points.size(), last_t_after);

  if (g_csv)
    g_csv->row(stamp, "FINE", "TRAJ", "AFTER_RETIME",
               eef_step, fraction, static_cast<int>(jt_after.points.size()),
               last_t_after, "vel_scale=" + std::to_string(vel_scale) + " acc_scale=" + std::to_string(acc_scale));

  if (last_t_after <= 1e-3)
  {
    RCLCPP_ERROR(logger, "Trajectory duration too small after retime (%.6f).", last_t_after);
    if (g_csv)
      g_csv->row(stamp, "FINE", "TRAJ", "DURATION_TOO_SMALL",
                 eef_step, fraction, static_cast<int>(jt_after.points.size()), last_t_after, "");
    return false;
  }

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = traj_msg;

  double travel_sum_rad = 0.0, max_step_rad = 0.0;
  traj_joint_travel_metrics(plan.trajectory_.joint_trajectory, travel_sum_rad, max_step_rad);

  const auto t_exec0 = std::chrono::steady_clock::now();
  auto ret = move_group.execute(plan);
  const auto t_exec1 = std::chrono::steady_clock::now();
  const double exec_t_sec =
      std::chrono::duration_cast<std::chrono::duration<double>>(t_exec1 - t_exec0).count();
  if (ret != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Cartesian EXEC failed (MoveItErrorCode=%d).", ret.val);
    if (g_csv)
      g_csv->row(stamp, "FINE", "EXECUTE", "FAIL",
                 eef_step, fraction, static_cast<int>(jt_after.points.size()), last_t_after,
                 "code=" + std::to_string(ret.val) + " " +
                 fmt_kv_metrics(cart_t_sec, exec_t_sec, travel_sum_rad, max_step_rad, 0.0, 0.0));
    return false;
  }
  // Reach error (best-effort)
  double perr = 0.0, aerr = 0.0;
  try
  {
    const auto now_ps = move_group.getCurrentPose(ee_link);
    perr = pos_err_m(now_ps.pose.position, goal_ee.pose.position);
    aerr = quat_angle_deg(now_ps.pose.orientation, goal_ee.pose.orientation);
  }
  catch (...) { /* swallow */ }
  double jr = 0, jm = 0, er = 0, em = 0;
  compute_jerk_metrics(jt_after, move_group.getRobotModel(), ee_link, jr, jm, er, em);
  const std::string extra = fmt_jerk(jr, jm, er, em) + eval_clearance_kv(clearance_fn, jt_after);
  if (g_csv)
    g_csv->row(stamp, "FINE", "EXECUTE", "SUCCESS",
               eef_step, fraction, static_cast<int>(jt_after.points.size()), last_t_after,
               fmt_kv_metrics(cart_t_sec, exec_t_sec, travel_sum_rad, max_step_rad, perr, aerr, extra));
  return true;
}

static bool execute_cartesian_waypoints(
    const rclcpp::Logger &logger,
    moveit::planning_interface::MoveGroupInterface &move_group,
    const std::string &ee_link,
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double eef_step,
    double jump_threshold,
    double min_fraction,
    bool avoid_collisions,
    double vel_scale,
    double acc_scale,
    double p0_warn_rad)
{
  (void)ee_link;
  move_group.setStartStateToCurrentState();
  move_group.clearPoseTargets();

  moveit_msgs::msg::RobotTrajectory traj_msg;
  const double fraction =
      move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, traj_msg, avoid_collisions);

  auto &jt = traj_msg.joint_trajectory;
  if (jt.joint_names.empty())
  {
    auto robot_model_for_names = move_group.getRobotModel();
    auto jmg = robot_model_for_names
                 ? robot_model_for_names->getJointModelGroup(move_group.getName())
                 : nullptr;

    if (!jmg)
    {
      RCLCPP_ERROR(logger, "JointModelGroup is null; cannot fill joint_names.");
      return false;
    }

    jt.joint_names = jmg->getVariableNames();
    RCLCPP_WARN(logger, "traj joint_names was empty -> filled from JointModelGroup (%zu joints).",
                jt.joint_names.size());
  }
  if (jt.points.empty())
  {
    RCLCPP_ERROR(logger, "Cartesian trajectory has 0 points.");
    return false;
  }

  const std::vector<double> traj_first_pos = jt.points.front().positions;

  const size_t nj = jt.joint_names.size();
  const size_t np = jt.points.front().positions.size();
  if (nj == 0 || np == 0 || nj != np)
  {
    RCLCPP_ERROR(logger, "Trajectory dimension mismatch: joint_names=%zu point.positions=%zu", nj, np);
    return false;
  }
  if (fraction < min_fraction)
  {
    RCLCPP_ERROR(logger, "Cartesian path fraction too low: %.3f < %.3f", fraction, min_fraction);
    return false;
  }

  auto current_state = move_group.getCurrentState(5.0);
  if (!current_state) return false;

  {
    const auto q_now = get_current_joint_positions(current_state, jt.joint_names);
    if (traj_first_pos.size() == q_now.size())
      log_joint_diff_if_large(logger, jt.joint_names, q_now, traj_first_pos,
                              p0_warn_rad, "q_now", "traj_p0");
  }

  trajectory_msgs::msg::JointTrajectoryPoint p0;
  p0.positions.resize(jt.joint_names.size());
  for (size_t i = 0; i < jt.joint_names.size(); ++i)
    p0.positions[i] = current_state->getVariablePosition(jt.joint_names[i]);
  p0.velocities.assign(jt.joint_names.size(), 0.0);
  p0.accelerations.assign(jt.joint_names.size(), 0.0);
  p0.time_from_start = rclcpp::Duration(0, 0);
  jt.points.insert(jt.points.begin(), p0);

  for (auto &pt : jt.points)
  {
    if (pt.velocities.size() != nj)     pt.velocities.assign(nj, 0.0);
    if (pt.accelerations.size() != nj) pt.accelerations.assign(nj, 0.0);
  }

  auto robot_model = move_group.getRobotModel();
  if (!robot_model) return false;
  robot_trajectory::RobotTrajectory rt(robot_model, move_group.getName());
  rt.setRobotTrajectoryMsg(*current_state, traj_msg);
  trajectory_processing::IterativeParabolicTimeParameterization iptp;
  if (!iptp.computeTimeStamps(rt, vel_scale, acc_scale)) return false;
  rt.getRobotTrajectoryMsg(traj_msg);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = traj_msg;
  auto ret = move_group.execute(plan);
  if (ret != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Cartesian EXEC failed (MoveItErrorCode=%d).", ret.val);
    return false;
  }
  return true;
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto app_node = rclcpp::Node::make_shared("coarse_to_fine_go_to_leaf5");
  const auto logger = app_node->get_logger();

  auto moveit_node = rclcpp::Node::make_shared(
      "coarse_to_fine_go_to_leaf5_moveit",
      rclcpp::NodeOptions().allow_undeclared_parameters(true)
                          .automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(app_node);
  exec.add_node(moveit_node);
  std::thread spin_thread([&]() { exec.spin(); });

  auto cleanup_and_exit = [&](int code) -> int
  {
    // best-effort final row (do not block motion; called after exec.cancel anyway)
    if (g_csv && app_node)
    {
      const auto t = app_node->get_clock()->now();
      g_csv->row(t, "END", "EXIT", (code == 0) ? "SUCCESS" : "FAIL",
                 0.0, 0.0, 0, 0.0, "code=" + std::to_string(code));
    }
    exec.cancel();
    if (spin_thread.joinable()) spin_thread.join();
    rclcpp::shutdown();
    return code;
  };

  if (!app_node->has_parameter("use_sim_time"))
    app_node->declare_parameter<bool>("use_sim_time", true);

  bool use_sim_time = true;
  app_node->get_parameter("use_sim_time", use_sim_time);
  if (!moveit_node->has_parameter("use_sim_time"))
    moveit_node->declare_parameter<bool>("use_sim_time", use_sim_time);
  moveit_node->set_parameter(rclcpp::Parameter("use_sim_time", use_sim_time));

  copy_moveit_description_params(app_node, moveit_node);

  std::string kin_solver;
  if (moveit_node->get_parameter("robot_description_kinematics.ur_manipulator.kinematics_solver", kin_solver))
  {
    RCLCPP_INFO(logger, "kinematics_solver=%s", kin_solver.c_str());
  }
  else
  {
    RCLCPP_ERROR(logger, "kinematics parameters not set on moveit_node. Abort.");
    return cleanup_and_exit(1);
  }

  const std::string world_frame      = app_node->declare_parameter<std::string>("world_frame", "world");
  const std::string camera_frame     = app_node->declare_parameter<std::string>("camera_frame", "camera_color_optical_frame");
  const std::string ee_link          = app_node->declare_parameter<std::string>("ee_link", "tool0");

  const std::string leaf_center_frame = app_node->declare_parameter<std::string>("leaf_center_frame", "leaf_target");
  const std::string fine_goal_frame   = app_node->declare_parameter<std::string>("fine_goal_frame", "leaf_target_shot");
  const std::string view_goal_frame   = app_node->declare_parameter<std::string>("view_goal_frame", "leaf_target_view");

  // planning_mode:
  //  - hybrid        : COARSE=OMPL, FINE=Cartesian (current behavior)
  //  - ompl_two_stage: COARSE=OMPL, FINE=OMPL
  //  - ompl_direct   : DIRECT(OMPL) to fine_goal_frame (skip COARSE)
  const std::string planning_mode =
      app_node->declare_parameter<std::string>("planning_mode", "hybrid");

  const bool exit_after_coarse = app_node->declare_parameter<bool>("exit_after_coarse", false);

  const double tf_timeout_sec   = app_node->declare_parameter<double>("tf_timeout_sec", 10.0);

  const double pre_back_m = app_node->declare_parameter<double>("pre_back_m", 0.30);
  const double pre_down_m = app_node->declare_parameter<double>("pre_down_m", 0.15);

  const double coarse_planning_time = app_node->declare_parameter<double>("coarse_planning_time", 15.0);
  const double fine_planning_time   = app_node->declare_parameter<double>("fine_planning_time", 10.0);
  const double view_planning_time   = app_node->declare_parameter<double>("view_planning_time", 5.0);

  const int coarse_max_tries = app_node->declare_parameter<int>("coarse_max_tries", 5);
  const double coarse_retry_sleep_sec =
      app_node->declare_parameter<double>("coarse_retry_sleep_sec", 0.2);
  // best-of-K: plan COARSE this many times and execute the smallest joint_travel candidate
  // (1 = legacy first-success behavior). Pins COARSE to the low-travel IK branch.
  const int coarse_plan_samples =
      app_node->declare_parameter<int>("coarse_plan_samples", 5);
  // true: COARSE候補を「下流FINEのCartesian fraction」で選ぶ(手首上分岐を選択)。
  // false: joint_travel最小で選ぶ(旧挙動)。candidates>1 のときのみ有効。
  const bool coarse_select_by_fine =
      app_node->declare_parameter<bool>("coarse_select_by_fine_fraction", true);
  // two_stage(FINE=OMPL)用: 各COARSE候補からFINE-OMPLを下見する回数(最短travelを採用)。
  // coarse_plan_samples × これ = 全下見プラン数(例 5×5=25)。OMPLは確率的なので複数回引いて最短を取る。
  const int coarse_fine_eval_samples =
      app_node->declare_parameter<int>("coarse_fine_eval_samples", 3);

  const std::string fine_orient_mode =
      app_node->declare_parameter<std::string>("fine_orient_mode", "lookat");
  const double fine_orient_blend_alpha =
      app_node->declare_parameter<double>("fine_orient_blend_alpha", 0.3);

  const double coarse_vel = app_node->declare_parameter<double>("coarse_vel_scale", 0.05);
  const double coarse_acc = app_node->declare_parameter<double>("coarse_acc_scale", 0.05);
  const double fine_vel   = app_node->declare_parameter<double>("fine_vel_scale", 0.03);
  const double fine_acc   = app_node->declare_parameter<double>("fine_acc_scale", 0.03);
  const double view_vel   = app_node->declare_parameter<double>("view_vel_scale", 0.01);
  const double view_acc   = app_node->declare_parameter<double>("view_acc_scale", 0.01);

  const double fine_cart_eef_step     = app_node->declare_parameter<double>("fine_cartesian_eef_step", 0.005);
  const double fine_cart_jump_thresh  = app_node->declare_parameter<double>("fine_cartesian_jump_threshold", 0.0);
  const double fine_cart_min_fraction = app_node->declare_parameter<double>("fine_cartesian_min_fraction", 0.95);
  const bool   fine_cart_avoid_coll   = app_node->declare_parameter<bool>("fine_cartesian_avoid_collisions", true);
  // OMPL-FINE/DIRECT 用 best-of-K（FINEがOMPLのとき有効）。選択基準=joint_travel最小(=最短化)。
  // 既定1で従来の single-shot 挙動。Cartesian FINE(hybrid)には影響しない。
  const int    fine_plan_samples      = app_node->declare_parameter<int>("fine_plan_samples", 1);

  const double view_cart_eef_step     = app_node->declare_parameter<double>("view_cartesian_eef_step", 0.001);
  const double view_cart_min_fraction = app_node->declare_parameter<double>("view_cartesian_min_fraction", 0.30);
  const bool   view_cart_avoid_coll   = app_node->declare_parameter<bool>("view_cartesian_avoid_collisions", false);

  const int    state_sync_sleep_ms = app_node->declare_parameter<int>("state_sync_sleep_ms", 200);
  const double p0_warn_rad         = app_node->declare_parameter<double>("p0_warn_rad", 0.02);
  const std::vector<double> fine_cart_eef_step_candidates =
      app_node->declare_parameter<std::vector<double>>(
          "fine_cartesian_eef_step_candidates",
          std::vector<double>{});

  // CSV params (best-effort)
  const bool csv_enable = app_node->declare_parameter<bool>("csv_enable", true);
  const std::string csv_path = app_node->declare_parameter<std::string>("csv_path", "results/leaf5_log.csv");
  const bool csv_flush_each = app_node->declare_parameter<bool>("csv_flush_each_row", false);
  const std::string csv_run_id = app_node->declare_parameter<std::string>("csv_run_id", "");

  if (csv_enable)
  {
    g_csv = std::make_shared<CsvLogger>();
    g_csv->flush_each = csv_flush_each;
    const std::string run_id = csv_run_id.empty() ? iso8601_utc_now() : csv_run_id;
    g_csv->open_best_effort(logger, csv_path, run_id);
    if (g_csv->enabled)
    {
      g_csv->row(app_node->get_clock()->now(), "START", "BOOT", "OK", 0.0, 0.0, 0, 0.0,
                 "planning_mode=" + planning_mode +
                 " world_frame=" + world_frame + " ee_link=" + ee_link + " camera_frame=" + camera_frame);
    }
  }

  RCLCPP_INFO(logger, "use_sim_time=%s world_frame=%s ee_link=%s camera_frame=%s",
              use_sim_time ? "true" : "false",
              world_frame.c_str(), ee_link.c_str(), camera_frame.c_str());

  tf2_ros::Buffer tf_buffer(app_node->get_clock());
  tf2_ros::TransformListener tf_listener(tf_buffer, app_node, /*spin_thread=*/false);

  static const std::string PLANNING_GROUP = "ur_manipulator";
  moveit::planning_interface::MoveGroupInterface move_group(moveit_node, PLANNING_GROUP);
  move_group.setPoseReferenceFrame(world_frame);
  move_group.setEndEffectorLink(ee_link);

  RCLCPP_INFO(logger, "Planning group: %s", PLANNING_GROUP.c_str());
  RCLCPP_INFO(logger, "Planning frame: %s", move_group.getPlanningFrame().c_str());
  RCLCPP_INFO(logger, "Pose reference frame: %s", move_group.getPoseReferenceFrame().c_str());
  RCLCPP_INFO(logger, "End effector link: %s", move_group.getEndEffectorLink().c_str());
  RCLCPP_INFO(logger, "planning_mode=%s", planning_mode.c_str());

  const geometry_msgs::msg::Vector3 world_up = v3(0, 0, 1);

  // Always lookup leaf center (used for lookat)
  geometry_msgs::msg::TransformStamped Tw_leaf;
  if (!lookup_tf_blocking(tf_buffer, app_node, world_frame, leaf_center_frame, Tw_leaf, tf_timeout_sec))
  {
    RCLCPP_ERROR(logger, "TF timeout: %s <- %s", world_frame.c_str(), leaf_center_frame.c_str());
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "COARSE", "TF", "FAIL", 0.0, 0.0, 0, 0.0, "frame=" + leaf_center_frame);
    return cleanup_and_exit(1);
  }
  const auto leaf_pos_world = pos_from_tf(Tw_leaf);

  // One-shot clearance evaluator: snapshot the planning scene (octomap + floor + ACM)
  // now — the octomap is frozen during leaf5 (cloud_gate off) — and measure the
  // robot<->obstacle distance per trajectory waypoint at COARSE/FINE success.
  ClearanceFn clearance_fn = nullptr;
  {
    auto scene_cli = app_node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    planning_scene::PlanningScenePtr clr_scene;
    if (scene_cli->wait_for_service(std::chrono::seconds(3)))
    {
      auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      req->components.components =
          moveit_msgs::msg::PlanningSceneComponents::SCENE_SETTINGS |
          moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE |
          moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
          moveit_msgs::msg::PlanningSceneComponents::OCTOMAP |
          moveit_msgs::msg::PlanningSceneComponents::TRANSFORMS |
          moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
      auto far = scene_cli->async_send_request(req);
      if (far.future.wait_for(std::chrono::seconds(5)) == std::future_status::ready)
      {
        try
        {
          clr_scene = std::make_shared<planning_scene::PlanningScene>(move_group.getRobotModel());
          clr_scene->setPlanningSceneMsg(far.future.get()->scene);
        }
        catch (const std::exception& e)
        {
          RCLCPP_WARN(logger, "clearance: scene build failed (%s).", e.what());
          clr_scene.reset();
        }
      }
    }
    if (clr_scene)
      clearance_fn = [clr_scene](const trajectory_msgs::msg::JointTrajectory& jt, double& a, double& b)
                     { compute_clearance(clr_scene, jt, a, b); };
    else
      RCLCPP_WARN(logger, "clearance: planning scene unavailable -> clearance disabled.");
  }

  const bool do_coarse = (planning_mode != "ompl_direct");
  const bool fine_use_ompl = (planning_mode == "ompl_two_stage" || planning_mode == "ompl_direct");

  if (planning_mode != "hybrid" && planning_mode != "ompl_two_stage" && planning_mode != "ompl_direct")
  {
    RCLCPP_WARN(logger, "Unknown planning_mode='%s' -> fallback to 'hybrid'.", planning_mode.c_str());
  }

  const auto cur_cam_ps = move_group.getCurrentPose(camera_frame.empty() ? ee_link : camera_frame);
  const auto cam_pos_world = v3(cur_cam_ps.pose.position.x, cur_cam_ps.pose.position.y, cur_cam_ps.pose.position.z);

  if (do_coarse)
  {
    RCLCPP_INFO(logger, "=== COARSE (PoseTarget): pre approach ===");
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "COARSE", "BEGIN", "OK", 0.0, 0.0, 0, 0.0, "");
    move_group.setPlanningTime(coarse_planning_time);
    move_group.setMaxVelocityScalingFactor(coarse_vel);
    move_group.setMaxAccelerationScalingFactor(coarse_acc);

    const auto pre_pos_world = compute_leaf_pre_position(cam_pos_world, leaf_pos_world, pre_back_m, pre_down_m);
    const auto coarse_goal_cam = make_lookat_pose(world_frame, leaf_pos_world, world_up, pre_pos_world);

    geometry_msgs::msg::PoseStamped coarse_goal_ee;
    if (!convert_goal_pose_for_ee(tf_buffer, logger, camera_frame, ee_link, coarse_goal_cam, coarse_goal_ee))
    {
      RCLCPP_ERROR(logger, "COARSE: convert_goal_pose_for_ee failed (camera_frame=%s ee_link=%s).",
                  camera_frame.c_str(), ee_link.c_str());
      return cleanup_and_exit(1);
    }

    // best-of-K candidate evaluation for COARSE, driven by the downstream FINE.
    // 下見ゴールは純look-at(候補非依存)を ee 表現で1回だけ用意。
    //  - hybrid       : FINE=Cartesian -> cost = (fraction~1 ? coarse_travel : 大)。Cartesian下見は hybrid 専用。
    //  - ompl_two_stage: FINE=OMPL(障害物回避) -> cost = coarse_travel + min FINE-OMPL travel(K回下見)。全体最短。
    std::function<CandEval(double, const moveit::core::RobotState&)> coarse_cand_eval = nullptr;
    if (coarse_plan_samples > 1)
    {
      geometry_msgs::msg::TransformStamped Tw_shot_pre;
      if (lookup_tf_blocking(tf_buffer, app_node, world_frame, fine_goal_frame, Tw_shot_pre, tf_timeout_sec))
      {
        const auto shot_pos_world_pre = pos_from_tf(Tw_shot_pre);
        const auto fine_dry_cam = make_lookat_pose(world_frame, leaf_pos_world, world_up, shot_pos_world_pre);
        geometry_msgs::msg::PoseStamped fine_dry_ee;
        if (convert_goal_pose_for_ee(tf_buffer, logger, camera_frame, ee_link, fine_dry_cam, fine_dry_ee))
        {
          if (planning_mode == "hybrid" && coarse_select_by_fine)
          {
            coarse_cand_eval =
                [&move_group, &tf_buffer, &logger, fine_dry_ee, tf_timeout_sec,
                 fine_cart_eef_step, fine_cart_jump_thresh, fine_cart_avoid_coll]
                (double coarse_travel, const moveit::core::RobotState& cand) -> CandEval
            {
              move_group.setStartState(cand);
              geometry_msgs::msg::PoseStamped goal_ref;
              if (!transform_pose_stamped(tf_buffer, logger, fine_dry_ee,
                                          move_group.getPoseReferenceFrame(), goal_ref, tf_timeout_sec))
                return {1e9, "fine_frac=ERR"};
              std::vector<geometry_msgs::msg::Pose> wps{goal_ref.pose};
              moveit_msgs::msg::RobotTrajectory tmp;
              const double frac = move_group.computeCartesianPath(wps, fine_cart_eef_step,
                                                                  fine_cart_jump_thresh, tmp, fine_cart_avoid_coll);
              const double cost = (frac >= 0.999) ? coarse_travel : (1e6 + (1.0 - frac) * 1e3);
              return {cost, "fine_frac=" + std::to_string(frac)};
            };
          }
          else if (planning_mode == "ompl_two_stage")
          {
            const double dry_plan_time = (fine_planning_time < 3.0) ? fine_planning_time : 3.0;
            coarse_cand_eval =
                [&move_group, fine_dry_ee, ee_link, coarse_planning_time, dry_plan_time, coarse_fine_eval_samples]
                (double coarse_travel, const moveit::core::RobotState& cand) -> CandEval
            {
              move_group.setPlanningTime(dry_plan_time);
              double best_ft = -1.0;
              for (int e = 0; e < coarse_fine_eval_samples; ++e)
              {
                move_group.setStartState(cand);
                move_group.clearPoseTargets();
                move_group.setPoseTarget(fine_dry_ee, ee_link);
                moveit::planning_interface::MoveGroupInterface::Plan p;
                if (move_group.plan(p) == moveit::core::MoveItErrorCode::SUCCESS)
                {
                  double tr = 0.0, ms = 0.0;
                  traj_joint_travel_metrics(p.trajectory_.joint_trajectory, tr, ms);
                  if (best_ft < 0.0 || tr < best_ft) best_ft = tr;
                }
              }
              move_group.setPlanningTime(coarse_planning_time);  // restore for COARSE planning
              if (best_ft < 0.0) return {1e9, "fine_ompl=FAIL"};
              return {coarse_travel + best_ft,
                      "fine_ompl_travel=" + std::to_string(best_ft) +
                      " total=" + std::to_string(coarse_travel + best_ft)};
            };
          }
        }
      }
      const bool wanted = (planning_mode == "hybrid") ? coarse_select_by_fine
                                                      : (planning_mode == "ompl_two_stage");
      if (!coarse_cand_eval && wanted)
        RCLCPP_WARN(logger, "COARSE: FINE-aware scorer unavailable -> fall back to joint_travel.");
    }

    if (!plan_and_execute_pose_with_retry(logger, move_group, coarse_goal_ee, ee_link,
                                          "COARSE",
                                          coarse_max_tries, coarse_retry_sleep_sec,
                                          app_node->get_clock()->now(),
                                          coarse_plan_samples, coarse_cand_eval, clearance_fn))
    {
      RCLCPP_ERROR(logger, "COARSE failed.");
      if (g_csv && g_csv->enabled)
        g_csv->row(app_node->get_clock()->now(), "COARSE", "END", "FAIL", 0.0, 0.0, 0, 0.0, "");
      return cleanup_and_exit(1);
    }

    RCLCPP_INFO(logger, "COARSE success.");
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "COARSE", "END", "SUCCESS", 0.0, 0.0, 0, 0.0, "");

    if (state_sync_sleep_ms > 0)
      rclcpp::sleep_for(std::chrono::milliseconds(state_sync_sleep_ms));
    move_group.setStartStateToCurrentState();

    if (exit_after_coarse)
    {
      RCLCPP_INFO(logger, "exit_after_coarse=true -> stop after COARSE.");
      return cleanup_and_exit(0);
    }
  }
  else
  {
    RCLCPP_INFO(logger, "=== DIRECT (OMPL): start -> %s ===", fine_goal_frame.c_str());
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "DIRECT", "BEGIN", "OK", 0.0, 0.0, 0, 0.0, "");
  }

  RCLCPP_INFO(logger, "=== FINE (Cartesian): go to %s ===", fine_goal_frame.c_str());
  if (g_csv && g_csv->enabled)
    g_csv->row(app_node->get_clock()->now(), fine_use_ompl ? (do_coarse ? "FINE" : "DIRECT") : "FINE",
               "BEGIN", "OK", fine_cart_eef_step, 0.0, 0, 0.0, "mode=" + fine_orient_mode);
  move_group.setPlanningTime(fine_planning_time);
  move_group.setMaxVelocityScalingFactor(fine_vel);
  move_group.setMaxAccelerationScalingFactor(fine_acc);

  geometry_msgs::msg::TransformStamped Tw_shot;
  if (!lookup_tf_blocking(tf_buffer, app_node, world_frame, fine_goal_frame, Tw_shot, tf_timeout_sec))
  {
    RCLCPP_ERROR(logger, "TF timeout: %s <- %s", world_frame.c_str(), fine_goal_frame.c_str());
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "FINE", "TF", "FAIL", fine_cart_eef_step, 0.0, 0, 0.0, "frame=" + fine_goal_frame);
    return cleanup_and_exit(1);
  }
  const auto shot_pos_world = pos_from_tf(Tw_shot);

  auto fine_goal_cam = make_lookat_pose(world_frame, leaf_pos_world, world_up, shot_pos_world);

  // Orientation mode should be applied in CAMERA pose space,
  // then converted to EE pose to keep camera-at-shot consistency.
  const auto cur_cam_ps_for_mode =
      move_group.getCurrentPose(camera_frame.empty() ? ee_link : camera_frame);
  const auto q_cam_cur   = cur_cam_ps_for_mode.pose.orientation;
  const auto q_cam_look  = fine_goal_cam.pose.orientation;

  if (fine_orient_mode == "fixed")
  {
    fine_goal_cam.pose.orientation = q_cam_cur;
    RCLCPP_INFO(logger, "FINE orient_mode=fixed: camera orientation copied from current camera.");
  }
  else if (fine_orient_mode == "blend")
  {
    double a = fine_orient_blend_alpha;
    if (a < 0.0) a = 0.0;
    if (a > 1.0) a = 1.0;
    fine_goal_cam.pose.orientation = slerp_quat_msg(q_cam_cur, q_cam_look, a);
    RCLCPP_INFO(logger, "FINE orient_mode=blend: camera slerp(current->lookat, alpha=%.3f).", a);
  }

  geometry_msgs::msg::PoseStamped fine_goal_ee;
  if (!convert_goal_pose_for_ee(tf_buffer, logger, camera_frame, ee_link, fine_goal_cam, fine_goal_ee))
  {
    RCLCPP_ERROR(logger, "FINE: convert_goal_pose_for_ee failed (camera_frame=%s ee_link=%s).",
                camera_frame.c_str(), ee_link.c_str());
    return cleanup_and_exit(1);
  }
  // NOTE: Do NOT overwrite fine_goal_ee orientation here.

  bool fine_ok = false;
  if (fine_use_ompl)
  {
    const std::string phase = do_coarse ? "FINE" : "DIRECT";
    // FINE=OMPL: best-of-K（fine_plan_samples）で joint_travel 最小を選ぶ（最短化・安定化）。
    fine_ok = plan_and_execute_pose_with_retry(logger, move_group, fine_goal_ee, ee_link,
                                               phase,
                                               1, 0.0,
                                               app_node->get_clock()->now(),
                                               fine_plan_samples, nullptr, clearance_fn);
  }
  else
  {
    std::vector<double> steps;
    if (!fine_cart_eef_step_candidates.empty())
      steps = fine_cart_eef_step_candidates;
    else
      steps = {fine_cart_eef_step};

    for (size_t i = 0; i < steps.size(); ++i)
    {
      const double step = steps[i];
      if (step <= 0.0)
      {
        RCLCPP_WARN(logger, "Skip invalid eef_step=%.6f", step);
        continue;
      }

      if (steps.size() > 1)
      {
        RCLCPP_INFO(logger, "FINE attempt with eef_step=%.6f (%zu/%zu)",
                    step, i + 1, steps.size());
      }

      if (execute_cartesian_to_pose(logger, tf_buffer, move_group, fine_goal_ee, ee_link,
                                    tf_timeout_sec,
                                    step,
                                    fine_cart_jump_thresh,
                                    fine_cart_min_fraction,
                                    fine_cart_avoid_coll,
                                    fine_vel,
                                    fine_acc,
                                    p0_warn_rad,
                                    app_node->get_clock()->now(),
                                    clearance_fn))
      {
        fine_ok = true;
        break;
      }
    }
  }

  if (!fine_ok)
  {
    RCLCPP_ERROR(logger, "FINE/DIRECT failed.\n");
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), fine_use_ompl ? (do_coarse ? "FINE" : "DIRECT") : "FINE",
                 "END", "FAIL", 0.0, 0.0, 0, 0.0, "");
    return cleanup_and_exit(1);
  }

  RCLCPP_INFO(logger, "FINE/DIRECT success.");
  if (g_csv && g_csv->enabled)
    g_csv->row(app_node->get_clock()->now(), fine_use_ompl ? (do_coarse ? "FINE" : "DIRECT") : "FINE",
               "END", "SUCCESS", 0.0, 0.0, 0, 0.0, "");

  RCLCPP_INFO(logger, "=== VIEW: orientation-only align to %s ===", view_goal_frame.c_str());
  if (g_csv && g_csv->enabled)
    g_csv->row(app_node->get_clock()->now(), "VIEW", "BEGIN", "OK", view_cart_eef_step, 0.0, 0, 0.0, "");
  move_group.setPlanningTime(view_planning_time);
  move_group.setMaxVelocityScalingFactor(view_vel);
  move_group.setMaxAccelerationScalingFactor(view_acc);

  geometry_msgs::msg::TransformStamped Tw_view;
  if (!lookup_tf_blocking(tf_buffer, app_node, world_frame, view_goal_frame, Tw_view, tf_timeout_sec))
  {
    RCLCPP_WARN(logger, "TF timeout: %s <- %s. Skip VIEW.",
                world_frame.c_str(), view_goal_frame.c_str());
    if (g_csv && g_csv->enabled)
      g_csv->row(app_node->get_clock()->now(), "VIEW", "TF", "SKIP", 0.0, 0.0, 0, 0.0, "frame=" + view_goal_frame);
  }
  else
  {
    const auto cur_cam_ps2 = move_group.getCurrentPose(camera_frame.empty() ? ee_link : camera_frame);

    geometry_msgs::msg::PoseStamped view_goal_cam;
    view_goal_cam.header.frame_id = world_frame;
    view_goal_cam.pose.position = cur_cam_ps2.pose.position;
    view_goal_cam.pose.orientation = Tw_view.transform.rotation;

    geometry_msgs::msg::PoseStamped view_goal_ee;
    if (!convert_goal_pose_for_ee(tf_buffer, logger, camera_frame, ee_link, view_goal_cam, view_goal_ee))
    {
      RCLCPP_WARN(logger, "VIEW: convert_goal_pose_for_ee failed (camera_frame=%s ee_link=%s). Skip VIEW.",
                  camera_frame.c_str(), ee_link.c_str());
    }
    else
    {
      geometry_msgs::msg::Pose p1 = view_goal_ee.pose;
      geometry_msgs::msg::Pose p2 = view_goal_ee.pose;
      p1.position.z += 1e-4;
      p2.position.z -= 1e-4;

      std::vector<geometry_msgs::msg::Pose> wps;
      wps.push_back(move_group.getCurrentPose(ee_link).pose);
      wps.push_back(p1);
      wps.push_back(p2);

      if (!execute_cartesian_waypoints(logger, move_group, ee_link,
                                       wps,
                                       view_cart_eef_step,
                                       0.0,
                                       view_cart_min_fraction,
                                       view_cart_avoid_coll,
                                       view_vel, view_acc,
                                       p0_warn_rad))
      {
        RCLCPP_WARN(logger, "VIEW failed (best-effort).\n");
        if (g_csv && g_csv->enabled)
          g_csv->row(app_node->get_clock()->now(), "VIEW", "END", "FAIL",
                     view_cart_eef_step, 0.0, static_cast<int>(wps.size()), 0.0, "");
      }
      else
      {
        RCLCPP_INFO(logger, "VIEW success.");
        if (g_csv && g_csv->enabled)
          g_csv->row(app_node->get_clock()->now(), "VIEW", "END", "SUCCESS",
                     view_cart_eef_step, 0.0, static_cast<int>(wps.size()), 0.0, "");
      }
    }
  }

  RCLCPP_INFO(logger, "DONE: leaf5 coarse->fine->view finished.");
  if (g_csv && g_csv->enabled)
    g_csv->row(app_node->get_clock()->now(), "DONE", "FINISH", "OK", 0.0, 0.0, 0, 0.0, "");
  return cleanup_and_exit(0);
}
