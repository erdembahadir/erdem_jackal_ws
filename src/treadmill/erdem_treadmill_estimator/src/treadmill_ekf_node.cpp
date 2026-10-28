// EKF for the pose of base_link relative to the ground (treadmill frame) and the belt speed.
//   state  s = [x, y, yaw, v_b]
//   input  v (wheel speed), w (gyro yaw rate, bias removed)
//   model  x' = v cos(yaw) - v_b,  y' = v sin(yaw),  yaw' = w,  v_b' = random walk
// Lidar poses (LidarPose) are applied at their own timestamp + lidar_time_offset: a history of states and inputs is kept,
// the update is applied at the measurement time and the later steps are re-propagated.  lidar_time_offset aligns the lidar
// poses with the wheel / IMU time line (real robot, 28 Oct G2: +0.19 s, analysis/lab_20261028); a pose whose time is ahead of the
// newest state waits until the state has caught up.
// Clearpath's platform/odom* are NOT used: they assume a fixed floor.
#include <atomic>
#include <cmath>
#include <cstdio>
#include <chrono>
#include <deque>
#include <mutex>

#include <Eigen/Dense>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "erdem_treadmill_estimator/registration.hpp"
#include "erdem_treadmill_msgs/msg/lidar_pose.hpp"
#include "erdem_treadmill_msgs/msg/treadmill_estimate.hpp"

using erdem::wrap_angle;
using Vec4 = Eigen::Vector4d;
using Mat4 = Eigen::Matrix4d;

struct Entry
{
  double t;
  Vec4 x;
  Mat4 P;
  double v, w, dt;   // input held over the step that led to this entry
};

class TreadmillEkf : public rclcpp::Node
{
public:
  TreadmillEkf() : Node("treadmill_ekf"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false)
  {
    ns_ = declare_parameter<std::string>("robot_ns", "j100_0000");
    const auto joint_topic = declare_parameter<std::string>("joint_states_topic", "platform/joint_states");
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "sensors/imu_0/data");
    frame_ = declare_parameter<std::string>("treadmill_frame", "treadmill");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    left_ = declare_parameter<std::vector<std::string>>(
      "left_wheel_joints", {"front_left_wheel_joint", "rear_left_wheel_joint"});
    right_ = declare_parameter<std::vector<std::string>>(
      "right_wheel_joints", {"front_right_wheel_joint", "rear_right_wheel_joint"});
    wheel_radius_ = declare_parameter("wheel_radius", 0.098);
    wheel_scale_ = declare_parameter("wheel_scale_k", 1.0);   // calibration factor
    rate_ = declare_parameter("rate", 100.0);
    bias_window_ = declare_parameter("gyro_bias_window", 2.0);
    gyro_bias_ = declare_parameter("gyro_bias_initial", 0.0);
    sigma_wheel_ = declare_parameter("sigma_wheel", 0.02);
    sigma_gyro_ = declare_parameter("sigma_gyro", 0.01);
    sigma_vb_ = declare_parameter("sigma_vb_walk", 0.05);
    pos_walk_ = declare_parameter("position_walk", 0.01);
    yaw_walk_ = declare_parameter("yaw_walk", 0.003);
    vb0_ = declare_parameter("belt_speed_initial", 0.0);
    vb0_sigma_ = declare_parameter("belt_speed_initial_sigma", 0.5);
    meas_floor_xy_ = declare_parameter("meas_sigma_floor_xy", 0.005);
    meas_floor_yaw_ = declare_parameter("meas_sigma_floor_yaw", 0.005);
    gate_chi2_ = declare_parameter("gate_chi2", 25.0);
    max_rejects_ = declare_parameter("max_consecutive_rejects", 15);
    lidar_timeout_ = declare_parameter("lidar_timeout", 0.3);
    history_s_ = declare_parameter("history_seconds", 3.0);
    publish_tf_ = declare_parameter("publish_tf", true);
    base_height_ = declare_parameter("base_height", 0.0);   // [m] base_link above the treadmill frame (belt surface); TF only, not estimated
    lidar_offset_ = declare_parameter("lidar_time_offset", 0.0);   // [s] added to the LidarPose stamp before fusion

    // process noise can be changed at runtime (tuning): ros2 param set /treadmill_ekf sigma_vb_walk 0.1
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {
        std::lock_guard<std::mutex> l(mtx_);
        for (const auto & p : ps) {
          if (p.get_name() == "sigma_wheel") sigma_wheel_ = p.as_double();
          else if (p.get_name() == "sigma_gyro") sigma_gyro_ = p.as_double();
          else if (p.get_name() == "sigma_vb_walk") sigma_vb_ = p.as_double();
          else if (p.get_name() == "position_walk") pos_walk_ = p.as_double();
          else if (p.get_name() == "yaw_walk") yaw_walk_ = p.as_double();
          else if (p.get_name() == "lidar_time_offset") lidar_offset_ = p.as_double();
        }
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        return r;
      });
    sub_joint_ = create_subscription<sensor_msgs::msg::JointState>(
      "/" + ns_ + "/" + joint_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_joints(*m);});
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/" + ns_ + "/" + imu_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    sub_lidar_ = create_subscription<erdem_treadmill_msgs::msg::LidarPose>(
      "/treadmill/lidar_pose", 10,
      [this](erdem_treadmill_msgs::msg::LidarPose::ConstSharedPtr m) {on_lidar(*m);});
    pub_ = create_publisher<erdem_treadmill_msgs::msg::TreadmillEstimate>("/treadmill/estimate", 10);
    pub_rej_ = create_publisher<std_msgs::msg::String>("/treadmill/lidar_rejects", 50);
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    srv_reset_ = create_service<std_srvs::srv::Trigger>(
      "~/reset", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> l(mtx_);
        reset_locked();
        res->success = true;
        res->message = "EKF reset; re-initialises from the next valid lidar pose";
      });
    // node clock (sim time / bag replay / system time), not the wall clock
    timer_ = create_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {step();});
    rcl_jump_threshold_t th;
    th.on_clock_change = true;
    th.min_forward.nanoseconds = 500000000;       // +0.5 s
    th.min_backward.nanoseconds = -500000000;     // -0.5 s
    jump_handler_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t & j) {on_clock_jump(j);}, th);
    RCLCPP_INFO(get_logger(), "treadmill_ekf: wheels %s, imu %s, r=%.3f k=%.3f",
      sub_joint_->get_topic_name(), sub_imu_->get_topic_name(), wheel_radius_, wheel_scale_);
  }

private:
  void reset_locked()
  {
    init_ = false;
    hist_.clear();
    have_lidar_ = false;
    pending_.clear();
  }

  void on_joints(const sensor_msgs::msg::JointState & m)
  {
    double sl = 0, sr = 0;
    int nl = 0, nr = 0;
    for (size_t i = 0; i < m.name.size() && i < m.velocity.size(); i++) {
      for (const auto & n : left_) if (n == m.name[i]) {sl += m.velocity[i]; nl++;}
      for (const auto & n : right_) if (n == m.name[i]) {sr += m.velocity[i]; nr++;}
    }
    if (nl == 0 || nr == 0) return;
    std::lock_guard<std::mutex> l(mtx_);
    v_wheel_ = 0.5 * (sl / nl + sr / nr) * wheel_radius_ * wheel_scale_;
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    const double wz = m.angular_velocity.z;
    std::lock_guard<std::mutex> l(mtx_);
    gyro_raw_ = wz;
    if (!bias_done_) {
      if (bias_t0_ < 0) bias_t0_ = t;
      bias_sum_ += wz;
      bias_n_++;
      if (t - bias_t0_ >= bias_window_ && bias_n_ > 5) {
        gyro_bias_ = bias_sum_ / bias_n_;
        bias_done_ = true;
        RCLCPP_INFO(get_logger(), "gyro bias %.5f rad/s from %d samples", gyro_bias_, bias_n_);
      }
    }
    have_imu_ = true;
  }

  static void propagate(Vec4 & x, Mat4 & P, double v, double w, double dt, const TreadmillEkf & s)
  {
    const double c = std::cos(x(2)), sn = std::sin(x(2));
    Mat4 F = Mat4::Identity();
    F(0, 2) = -v * sn * dt;
    F(0, 3) = -dt;
    F(1, 2) = v * c * dt;
    x(0) += (v * c - x(3)) * dt;
    x(1) += v * sn * dt;
    x(2) = wrap_angle(x(2) + w * dt);
    Vec4 gv(c * dt, sn * dt, 0, 0), gw(0, 0, dt, 0);
    Mat4 Q = s.sigma_wheel_ * s.sigma_wheel_ * gv * gv.transpose() +
      s.sigma_gyro_ * s.sigma_gyro_ * gw * gw.transpose();
    Q(0, 0) += s.pos_walk_ * s.pos_walk_ * dt;
    Q(1, 1) += s.pos_walk_ * s.pos_walk_ * dt;
    Q(2, 2) += s.yaw_walk_ * s.yaw_walk_ * dt;
    Q(3, 3) += s.sigma_vb_ * s.sigma_vb_ * dt;
    P = F * P * F.transpose() + Q;
  }

  // Clock jump of 0.5 s or more (runs on the clock thread).  Backward: every stamp in the history is in the future, so the
  // filter starts over from the next valid lidar pose.  Forward: lidar_age exceeds the timeout by itself (estimate invalid),
  // the next propagation step counts at most 0.2 s.
  void on_clock_jump(const rcl_time_jump_t & j)
  {
    const double delta = 1e-9 * static_cast<double>(j.delta.nanoseconds);
    if (j.clock_change != RCL_ROS_TIME_NO_CHANGE) return;      // time source switched
    std::lock_guard<std::mutex> l(mtx_);
    if (delta < 0) {
      RCLCPP_WARN(get_logger(), "clock jumped back by %.3f s: filter reset", -delta);
      reset_locked();
    } else {
      RCLCPP_WARN(get_logger(), "clock jumped forward by %.3f s: estimate invalid until the next lidar update", delta);
    }
  }

  void step()
  {
    const double t = now().seconds();
    std::lock_guard<std::mutex> l(mtx_);
    if (t <= 0) return;
    if (init_) {
      const double dt = t - hist_.back().t;
      if (dt > 0) {
        const double w = bias_done_ ? gyro_raw_ - gyro_bias_ : 0.0;   // still while the bias is measured
        Entry e = hist_.back();
        e.t = t;
        e.v = v_wheel_;
        e.w = w;
        e.dt = std::min(dt, 0.2);
        propagate(e.x, e.P, e.v, e.w, e.dt, *this);
        hist_.push_back(e);
        while (hist_.back().t - hist_.front().t > history_s_) hist_.pop_front();
        apply_pending_locked();
      } else if (dt < 0) {          // clock stepped back by less than the jump threshold: re-stamp, no propagation
        hist_.back().t = t;         // (dt == 0: same instant, nothing to do).  The last time is always brought up to date
        last_accept_ = std::min(last_accept_, t);
      }
    }
    publish_locked(t);
  }

  void on_lidar(const erdem_treadmill_msgs::msg::LidarPose & m)
  {
    std::lock_guard<std::mutex> l(mtx_);
    if (init_ && m.valid && meas_time(m) > hist_.back().t) {   // ahead of the newest state (positive offset): wait for it
      pending_.push_back(m);
      return;
    }
    apply_lidar_locked(m);
  }

  double meas_time(const erdem_treadmill_msgs::msg::LidarPose & m) const
  {
    return rclcpp::Time(m.header.stamp).seconds() + lidar_offset_;
  }

  // mtx_ held: poses that waited for the state to reach their time
  void apply_pending_locked()
  {
    while (!pending_.empty() && meas_time(pending_.front()) <= hist_.back().t) {
      const auto m = pending_.front();
      pending_.pop_front();
      apply_lidar_locked(m);
    }
  }

  void apply_lidar_locked(const erdem_treadmill_msgs::msg::LidarPose & m)
  {
    last_fitness_ = m.fitness;
    last_eig_ = {m.eigenvalues[0], m.eigenvalues[1], m.eigenvalues[2]};
    // a lidar pose that the localizer marks invalid (ICP not converged / poor fit) is a rejected measurement: no
    // update, and estimate.valid is NOT touched; it only goes false when no update is accepted for lidar_timeout
    if (!m.valid) {
      char buf[160];
      std::snprintf(buf, sizeof buf, "icp_invalid,%s,converged=%d fitness=%.4f inlier_ratio=%.2f inliers=%u",
        m.converged ? "poor_fit" : "not_converged", int(m.converged), m.fitness, m.inlier_ratio, m.num_inliers);
      reject(buf);
      return;
    }
    const double ts = meas_time(m);
    Eigen::Matrix3d R;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R(i, j) = m.covariance[3 * i + j];
    R.diagonal() += Eigen::Vector3d(
      meas_floor_xy_ * meas_floor_xy_, meas_floor_xy_ * meas_floor_xy_, meas_floor_yaw_ * meas_floor_yaw_);
    const Eigen::Vector3d z(m.x, m.y, m.yaw);
    if (!init_) {
      Entry e;
      e.t = std::max(ts, now().seconds());
      e.x << m.x, m.y, m.yaw, vb0_;
      e.P = Mat4::Zero();
      e.P.topLeftCorner<3, 3>() = R;
      e.P(3, 3) = vb0_sigma_ * vb0_sigma_;
      e.v = v_wheel_;
      e.w = 0;
      e.dt = 0;
      hist_.clear();
      hist_.push_back(e);
      init_ = true;
      last_accept_ = now().seconds();
      have_lidar_ = true;
      RCLCPP_INFO(get_logger(), "initialised at (%.3f, %.3f, %.3f)", m.x, m.y, m.yaw);
      return;
    }
    if (ts < hist_.front().t) {                     // older than the history
      reject("stale_scan,older_than_history");
      return;
    }
    size_t i = 0;
    double best = 1e9;
    for (size_t k = 0; k < hist_.size(); k++) {
      const double d = std::abs(hist_[k].t - ts);
      if (d < best) {best = d; i = k;}
    }
    Entry & e = hist_[i];
    Eigen::Matrix<double, 3, 4> H = Eigen::Matrix<double, 3, 4>::Zero();
    H.topLeftCorner<3, 3>().setIdentity();
    Eigen::Vector3d y = z - H * e.x;
    y(2) = wrap_angle(y(2));
    Eigen::Matrix3d S = H * e.P * H.transpose() + R;
    const double d2 = y.dot(S.ldlt().solve(y));
    if (d2 > gate_chi2_) {                          // Mahalanobis gate on the innovation (chi2, 3 dof)
      char buf[160];
      std::snprintf(buf, sizeof buf, "gate_chi2,d2=%.1f>%.1f,innov_xy=%.1fmm innov_yaw=%.2fdeg consecutive=%d",
        d2, gate_chi2_, 1e3 * std::hypot(y(0), y(1)), y(2) * 180.0 / M_PI, rejects_ + 1);
      reject(buf);
      if (++rejects_ < max_rejects_) return;
      S = H * e.P * H.transpose() + 10.0 * R;       // re-acquire: accept with inflated noise
      R = 10.0 * R;
    }
    rejects_ = 0;
    const Eigen::Matrix<double, 4, 3> K = e.P * H.transpose() * S.inverse();
    e.x += K * y;
    e.x(2) = wrap_angle(e.x(2));
    const Mat4 IKH = Mat4::Identity() - K * H;
    e.P = IKH * e.P * IKH.transpose() + K * R * K.transpose();
    for (size_t j = i + 1; j < hist_.size(); j++) {        // re-propagate the later steps
      hist_[j].x = hist_[j - 1].x;
      hist_[j].P = hist_[j - 1].P;
      propagate(hist_[j].x, hist_[j].P, hist_[j].v, hist_[j].w, hist_[j].dt, *this);
    }
    last_accept_ = now().seconds();
    have_lidar_ = true;
  }

  // one line per rejected lidar measurement on /treadmill/lidar_rejects: "<kind>,<detail>[,<numbers>]"
  void reject(const std::string & what)
  {
    std_msgs::msg::String m;
    m.data = what;
    pub_rej_->publish(m);
    RCLCPP_DEBUG(get_logger(), "lidar measurement rejected: %s", what.c_str());
  }

  void publish_locked(double t)
  {
    erdem_treadmill_msgs::msg::TreadmillEstimate o;
    o.header.stamp = now();
    o.header.frame_id = frame_;
    const double age = have_lidar_ ? t - last_accept_ : 1e9;
    o.lidar_age = std::min(age, 1e6);
    o.valid = init_ && age < lidar_timeout_;
    o.v_wheel = v_wheel_;
    o.gyro_bias = gyro_bias_;
    o.icp_fitness = last_fitness_;
    for (int i = 0; i < 3; i++) o.icp_eigenvalues[i] = last_eig_[i];
    if (init_) {
      const Entry & e = hist_.back();
      o.x = e.x(0); o.y = e.x(1); o.yaw = e.x(2);
      o.belt_speed = e.x(3);
      o.belt_speed_variance = e.P(3, 3);
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) o.covariance[3 * i + j] = e.P(i, j);
    }
    pub_->publish(o);
    if (publish_tf_ && init_) publish_tf_locked();
  }

  // treadmill -> odom such that treadmill -> base_link is the estimate at the time of the latest
  // odom -> base_link transform
  void publish_tf_locked()
  {
    geometry_msgs::msg::TransformStamped ob;
    try {
      ob = tf_buffer_.lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    const double t_ob = rclcpp::Time(ob.header.stamp).seconds();
    size_t i = 0;
    double best = 1e9;
    for (size_t k = 0; k < hist_.size(); k++) {
      const double d = std::abs(hist_[k].t - t_ob);
      if (d < best) {best = d; i = k;}
    }
    const Vec4 & x = hist_[i].x;
    tf2::Transform T_tb, T_ob;
    T_tb.setOrigin(tf2::Vector3(x(0), x(1), 0));
    tf2::Quaternion q;
    q.setRPY(0, 0, x(2));
    T_tb.setRotation(q);
    T_ob.setOrigin(tf2::Vector3(
      ob.transform.translation.x, ob.transform.translation.y, ob.transform.translation.z));
    T_ob.setRotation(tf2::Quaternion(
      ob.transform.rotation.x, ob.transform.rotation.y, ob.transform.rotation.z, ob.transform.rotation.w));
    // z, roll and pitch are not estimated: roll and pitch come from odom -> base, z is the fixed height of base_link above
    // the belt surface (the treadmill frame lies on the belt surface, REP-105: the robot is drawn on the belt)
    double r, p, yo;
    tf2::Matrix3x3(T_ob.getRotation()).getRPY(r, p, yo);
    T_tb.setOrigin(tf2::Vector3(x(0), x(1), base_height_));
    tf2::Quaternion q2;
    q2.setRPY(r, p, x(2));
    T_tb.setRotation(q2);
    const tf2::Transform T_to = T_tb * T_ob.inverse();
    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = ob.header.stamp;
    out.header.frame_id = frame_;
    out.child_frame_id = odom_frame_;
    out.transform.translation.x = T_to.getOrigin().x();
    out.transform.translation.y = T_to.getOrigin().y();
    out.transform.translation.z = T_to.getOrigin().z();
    out.transform.rotation.x = T_to.getRotation().x();
    out.transform.rotation.y = T_to.getRotation().y();
    out.transform.rotation.z = T_to.getRotation().z();
    out.transform.rotation.w = T_to.getRotation().w();
    tf_pub_->sendTransform(out);
  }

  std::string ns_, frame_, odom_frame_, base_frame_;
  std::vector<std::string> left_, right_;
  double wheel_radius_, wheel_scale_, rate_, bias_window_, gyro_bias_, sigma_wheel_, sigma_gyro_;
  double sigma_vb_, pos_walk_, yaw_walk_, vb0_, vb0_sigma_, meas_floor_xy_, meas_floor_yaw_;
  double gate_chi2_, lidar_timeout_, history_s_, base_height_, lidar_offset_ = 0.0;
  std::deque<erdem_treadmill_msgs::msg::LidarPose> pending_;
  int max_rejects_;
  bool publish_tf_;
  std::mutex mtx_;
  std::deque<Entry> hist_;
  bool init_ = false, bias_done_ = false, have_imu_ = false, have_lidar_ = false;
  double v_wheel_ = 0, gyro_raw_ = 0, bias_sum_ = 0, bias_t0_ = -1, last_accept_ = 0, last_fitness_ = 1e9;
  int bias_n_ = 0, rejects_ = 0;
  std::array<double, 3> last_eig_{0, 0, 0};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<erdem_treadmill_msgs::msg::LidarPose>::SharedPtr sub_lidar_;
  rclcpp::Publisher<erdem_treadmill_msgs::msg::TreadmillEstimate>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_rej_;
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TreadmillEkf>());
  rclcpp::shutdown();
  return 0;
}
