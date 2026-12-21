
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <random>

#include "actuator_msgs/msg/actuators.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "magis_sitl/sitl_api.h"

namespace {
constexpr double kG = 9.80665;
constexpr double kGyroLsbPerDps = 16.4;
constexpr double kAccLsbPerG = 4096.0;
constexpr uint16_t kRcMin = 1000, kRcMax = 2000;

int16_t to_i16(double v) {
  return static_cast<int16_t>(std::lround(std::clamp(v, -32768.0, 32767.0)));
}
}

class MagisSitlNode : public rclcpp::Node {
 public:
  MagisSitlNode() : Node("magis_sitl_node") {
    rc_rate_hz_   = declare_parameter("rate_hz", 20.0);
    cmd_timeout_  = declare_parameter("command_timeout_s", 0.5);
    aux_[0]       = declare_parameter("aux1", 2000);
    aux_[1]       = declare_parameter("aux2", 1000);
    aux_[2]       = declare_parameter("aux3", 1000);
    tick_us_      = declare_parameter("loop_tick_us", 50);
    gyro_lpf_hz_  = declare_parameter("gyro_dlpf_hz", 51.2);
    acc_lpf_hz_   = declare_parameter("acc_dlpf_hz", 5.7);
    omega_max_    = declare_parameter("motor_omega_max", 2790.0);
    pwm_exponent_ = declare_parameter("motor_pwm_exponent", 0.5);
    motor_v_ref_  = declare_parameter("motor_v_ref", 4.0);
    auto ts = declare_parameter("motor_thrust_scale", std::vector<double>{ 1.0, 1.0, 1.0, 1.0 });
    for (size_t i = 0; i < 4 && i < ts.size(); i++) thrust_scale_[i] = std::max(0.0, ts[i]);
    batt_v_       = declare_parameter("battery_start_v", 4.05);
    batt_sag_     = declare_parameter("battery_sag_v_per_s", 0.00082);
    batt_hover_duty_ = declare_parameter("battery_hover_duty", 0.63);
    auto order = declare_parameter("gz_from_fw", std::vector<int64_t>{ 1, 2, 3, 0 });
    for (size_t i = 0; i < 4 && i < order.size(); i++) gz_from_fw_[i] = static_cast<int>(order[i]);

    ground_alt_m_ = declare_parameter("ground_altitude_m", 0.0);
    air_temp_c_   = declare_parameter("air_temperature_c", 25.0);
    baro_noise_pa_ = declare_parameter("baro_noise_pa", 0.4);
    mag_field_ut_ = declare_parameter("mag_field_ut", 45.0);
    mag_incl_deg_ = declare_parameter("mag_inclination_deg", 30.0);
    mag_decl_deg_ = declare_parameter("mag_declination_deg", 0.0);
    mag_noise_ut_ = declare_parameter("mag_noise_ut", 0.0);
    sitl_set_baro(pressure_at(0.0), static_cast<float>(air_temp_c_));

    msp_tcp_port_ = declare_parameter("msp_tcp_port", 0);
    sitl_set_msp_tcp_port(static_cast<int>(msp_tcp_port_));
    sitl_set_link_rx_delay(declare_parameter("link_rx_delay_s", 0.04));
    sitl_set_link_tx_delay(declare_parameter("link_tx_delay_s", 0.045));
    baro_inflow_k_  = declare_parameter("baro_inflow_pa_per_count", 0.0086);
    baro_inflow_g_  = declare_parameter("baro_inflow_ground_frac", 1.0);
    baro_inflow_h0_ = declare_parameter("baro_inflow_h0_m", 0.25);
    ge_radius_m_  = declare_parameter("ground_effect_rotor_radius_m", 0.0275);
    ge_rotor_z_m_ = declare_parameter("ground_effect_rotor_z_m", 0.011);
    ge_max_       = declare_parameter("ground_effect_max", 1.25);
    motor_pub_every_ = static_cast<int>(declare_parameter("motor_pub_every", 3));
    baro_delay_s_ = declare_parameter("baro_delay_s", 0.0);

    const int boot = sitl_init();
    if (boot == -2) {
      RCLCPP_FATAL(get_logger(),
                   "TCP port %ld is already in use: another simulation (or program) is running. "
                   "Stop it first, e.g. Ctrl-C its launch or: pkill -f \"ign gazebo\"; pkill -f magis_sitl_node",
                   static_cast<long>(msp_tcp_port_));
      throw std::runtime_error("MSP TCP port in use");
    }
    if (boot != 0) throw std::runtime_error("MagisV2 firmware failed to boot (memory map?)");
    RCLCPP_INFO(get_logger(), "MagisV2 firmware booted (defaults from resetConf(), target PRIMUS_V5)");

    motor_pub_ = create_publisher<actuator_msgs::msg::Actuators>("/pluto/command/motor_speed", 10);
    pwm_pub_   = create_publisher<std_msgs::msg::Int32MultiArray>("/magis_sitl/motor_pwm", 10);
    batt_pub_  = create_publisher<std_msgs::msg::Float32>("/magis_sitl/battery_v", 10);
    sitl_set_battery_v(batt_v_);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/pluto/odometry", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          height_m_ = m->pose.pose.position.z;
          att_q_ = m->pose.pose.orientation;
        });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/pluto/imu", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(*m); });

    if (msp_tcp_port_ > 0) {
      RCLCPP_INFO(get_logger(), "RC via firmware MSP on TCP port %ld -- start pluto_linking_node with "
                  "ip:=127.0.0.1 port:=%ld", static_cast<long>(msp_tcp_port_), static_cast<long>(msp_tcp_port_));
    } else {
      setup_ros_rc();
    }
    status_timer_ = create_wall_timer(std::chrono::seconds(2), [this] { log_status(); });
  }

 private:
  void setup_ros_rc() {
    att_pub_ = create_publisher<geometry_msgs::msg::Vector3>("/drone_attitude", 10);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/drone_command", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) { on_command(*m); });

    arm_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          armed_req_ = true;
          arm_time_ = now_s_;
          res->success = true;
          res->message = "AUX4 -> 1500, throttle held at 1000 for 1 s";
        });
    disarm_srv_ = create_service<std_srvs::srv::Trigger>(
        "/disarm", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          armed_req_ = false;
          res->success = true;
          res->message = "AUX4 -> 1000";
        });
  }

  void on_command(const geometry_msgs::msg::Twist &msg) {
    auto clamp = [](double v) { return static_cast<uint16_t>(std::clamp<double>(v, kRcMin, kRcMax)); };
    cmd_ = { clamp(msg.linear.y), clamp(msg.linear.x), clamp(msg.linear.z), clamp(msg.angular.z) };
    cmd_time_ = now_s_;
    have_cmd_ = true;
  }

  void send_rc_frame() {
    bool fresh = have_cmd_ && (now_s_ - cmd_time_) < cmd_timeout_;
    std::array<uint16_t, 4> c = fresh ? cmd_ : std::array<uint16_t, 4>{ 1500, 1500, kRcMin, 1500 };
    uint16_t thr = c[2];
    if (!armed_req_ || now_s_ - arm_time_ < 1.0) thr = kRcMin;
    uint16_t aux4 = armed_req_ ? 1500 : 1000;
    uint16_t frame[8] = { c[0], c[1], thr, c[3], static_cast<uint16_t>(aux_[0]),
                          static_cast<uint16_t>(aux_[1]), static_cast<uint16_t>(aux_[2]), aux4 };
    sitl_set_rc(frame, 8);
  }

  void on_imu(const sensor_msgs::msg::Imu &m) {
    const uint64_t stamp_us = static_cast<uint64_t>(m.header.stamp.sec) * 1000000ull +
                              static_cast<uint64_t>(m.header.stamp.nanosec) / 1000ull;
    if (!started_) {
      started_ = true;
      sim_t0_us_ = stamp_us;
      fw_t0_us_ = sitl_time_us();
      last_stamp_us_ = stamp_us;
      next_rc_us_ = stamp_us;
      for (int i = 0; i < 3; i++) acc_f_[i] = (i == 2) ? kG : 0.0;
    }
    if (stamp_us < last_stamp_us_) return;
    const double dt = (stamp_us - last_stamp_us_) * 1e-6;
    last_stamp_us_ = stamp_us;
    now_s_ = stamp_us * 1e-6;

    const double w[3] = { m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z };
    const double a[3] = { m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z };
    const double kg = gyro_lpf_hz_ > 0 ? 1.0 - std::exp(-2.0 * M_PI * gyro_lpf_hz_ * dt) : 1.0;
    const double ka = acc_lpf_hz_ > 0 ? 1.0 - std::exp(-2.0 * M_PI * acc_lpf_hz_ * dt) : 1.0;
    int16_t graw[3], araw[3];
    for (int i = 0; i < 3; i++) {
      gyro_f_[i] += kg * (w[i] - gyro_f_[i]);
      acc_f_[i] += ka * (a[i] - acc_f_[i]);
      graw[i] = to_i16(gyro_f_[i] * 180.0 / M_PI * kGyroLsbPerDps);
      araw[i] = to_i16(acc_f_[i] / kG * kAccLsbPerG);
    }
    sitl_set_imu(graw, araw);
    feed_baro_and_mag();

    const uint64_t target_fw_us = fw_t0_us_ + (stamp_us - sim_t0_us_);
    const uint64_t rc_period_us = static_cast<uint64_t>(1e6 / std::max(1.0, rc_rate_hz_));
    while (msp_tcp_port_ <= 0 && next_rc_us_ <= stamp_us) {
      const uint64_t rc_fw_us = fw_t0_us_ + (next_rc_us_ - sim_t0_us_);
      sitl_run_until(rc_fw_us, static_cast<uint32_t>(tick_us_));
      send_rc_frame();
      next_rc_us_ += rc_period_us;
    }
    sitl_run_until(target_fw_us, static_cast<uint32_t>(tick_us_));

    if (++motor_pub_count_ >= motor_pub_every_) {
      motor_pub_count_ = 0;
      publish_motors(m.header.stamp);
    }
  }

  double pressure_at(double height_m) const {
    const double T = air_temp_c_ + 273.15;
    const double p_sea = 101325.0;
    return p_sea * std::exp(-(ground_alt_m_ + height_m) / (29.271267 * T));
  }

  void feed_baro_and_mag() {
    std::normal_distribution<double> n01(0.0, 1.0);
    baro_hist_.emplace_back(now_s_, height_m_);
    double h_baro = baro_hist_.front().second;
    while (baro_hist_.size() > 1 && baro_hist_[1].first <= now_s_ - baro_delay_s_) {
      baro_hist_.pop_front();
      h_baro = baro_hist_.front().second;
    }
    const double wash = -baro_inflow_k_ * 1000.0 * std::max(0.0, last_duty_mean_) *
                        (1.0 - baro_inflow_g_ * std::exp(-std::max(0.0, height_m_) / std::max(0.01, baro_inflow_h0_)));
    sitl_set_baro(static_cast<float>(pressure_at(h_baro) + wash + baro_noise_pa_ * n01(rng_)),
                  static_cast<float>(air_temp_c_));

    const double I = mag_incl_deg_ * M_PI / 180.0, D = mag_decl_deg_ * M_PI / 180.0;
    const double bh = mag_field_ut_ * std::cos(I), bv = mag_field_ut_ * std::sin(I);
    const double bw[3] = { bh * std::sin(D), bh * std::cos(D), -bv };
    const double qw = att_q_.w, qx = att_q_.x, qy = att_q_.y, qz = att_q_.z;
    const double R[3][3] = {
      { 1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw) },
      { 2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw) },
      { 2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy) } };
    double bb[3];
    for (int i = 0; i < 3; i++)
      bb[i] = R[0][i] * bw[0] + R[1][i] * bw[1] + R[2][i] * bw[2] + mag_noise_ut_ * n01(rng_);
    const int16_t raw[3] = { to_i16(bb[0] / 0.15), to_i16(-bb[1] / 0.15), to_i16(-bb[2] / 0.15) };
    sitl_set_mag(raw);
  }

  void publish_motors(const builtin_interfaces::msg::Time &stamp) {
    uint16_t pwm[4];
    sitl_get_motors(pwm);
    actuator_msgs::msg::Actuators out;
    out.header.stamp = stamp;
    out.velocity.resize(4);
    std_msgs::msg::Int32MultiArray pwm_msg;
    pwm_msg.data.resize(4);
    const double vfac = batt_v_ / motor_v_ref_;
    double ge = 1.0;
    if (ge_radius_m_ > 0.0) {
      const double zr = std::max(0.0, height_m_) + ge_rotor_z_m_;
      const double k = ge_radius_m_ / (4.0 * std::max(zr, 1e-3));
      ge = (k < 0.99) ? std::min(ge_max_, 1.0 / (1.0 - k * k)) : ge_max_;
    }
    const double ge_w = std::sqrt(ge);
    double duty_sum = 0.0;
    for (int gz = 0; gz < 4; gz++) {
      const int fw = gz_from_fw_[gz];
      const uint16_t p = pwm[fw];
      const double duty = std::clamp((static_cast<double>(p) - 1000.0) / 1000.0, 0.0, 1.0);
      duty_sum += duty;
      out.velocity[gz] = omega_max_ * std::sqrt(thrust_scale_[fw]) * vfac * ge_w * std::pow(duty, pwm_exponent_);
    }
    for (int i = 0; i < 4; i++) pwm_msg.data[i] = pwm[i];
    motor_pub_->publish(out);
    pwm_pub_->publish(pwm_msg);
    last_duty_mean_ = duty_sum / 4.0;
    const double now = now_s_;
    if (batt_t_ > 0 && now > batt_t_ && duty_sum > 0.2) {
      batt_v_ -= batt_sag_ * (now - batt_t_) * (duty_sum / 4.0) / std::max(0.05, batt_hover_duty_);
      sitl_set_battery_v(batt_v_);
    }
    batt_t_ = now;
    if (++batt_pub_div_ >= 50) {
      batt_pub_div_ = 0;
      std_msgs::msg::Float32 b;
      b.data = static_cast<float>(batt_v_);
      batt_pub_->publish(b);
    }

    sitl_status_t s;
    sitl_get_status(&s);
    geometry_msgs::msg::Vector3 att;
    att.x = s.roll_decideg / 10.0;
    att.y = s.pitch_decideg / 10.0;
    att.z = s.heading_deg;
    if (att_pub_) att_pub_->publish(att);
  }

  void log_status() {
    if (!started_) {
      if (++waiting_logs_ <= 5)
        RCLCPP_INFO(get_logger(), "waiting for Gazebo IMU on /pluto/imu (normal at startup) ...");
      else
        RCLCPP_WARN(get_logger(), "still no IMU on /pluto/imu after %d s: is Gazebo running and the "
                    "bridge up?", 2 * waiting_logs_);
      return;
    }
    sitl_status_t s;
    uint16_t p[4];
    sitl_get_status(&s);
    sitl_get_motors(p);
    RCLCPP_INFO(get_logger(),
                "fw t=%.1fs armed=%d ok_to_arm=%d angle=%d calib=%d failsafe=%d | att r=%.1f p=%.1f h=%d | "
                "rc=[%d %d %d %d] | pwm RR,FR,RL,FL=[%u %u %u %u] | alt=%.2fm (truth %.2f) | loop=%uus",
                sitl_time_us() / 1e6, s.armed, s.ok_to_arm, s.angle_mode, s.calibrating, s.failsafe,
                s.roll_decideg / 10.0, s.pitch_decideg / 10.0, s.heading_deg, s.rc_command[0],
                s.rc_command[1], s.rc_command[2], s.rc_command[3], p[0], p[1], p[2], p[3], s.est_alt_cm / 100.0,
                height_m_, s.cycle_time_us);
  }

  double rc_rate_hz_, cmd_timeout_, gyro_lpf_hz_, acc_lpf_hz_, omega_max_, pwm_exponent_;
  double motor_v_ref_ = 4.0, thrust_scale_[4] = { 1, 1, 1, 1 };
  double batt_v_ = 4.05, batt_sag_ = 0.0015, batt_hover_duty_ = 0.63, batt_t_ = -1.0;
  int batt_pub_div_ = 0;
  int motor_pub_every_ = 3, motor_pub_count_ = 0;
  double ge_radius_m_ = 0.0275, ge_rotor_z_m_ = 0.011, ge_max_ = 1.25;
  double baro_inflow_k_ = 0.0086, baro_inflow_g_ = 1.0, baro_inflow_h0_ = 0.25, last_duty_mean_ = 0.0;
  int64_t aux_[3];
  int64_t tick_us_;
  int64_t msp_tcp_port_ = 0;
  int waiting_logs_ = 0;
  double ground_alt_m_, air_temp_c_, baro_noise_pa_, mag_field_ut_, mag_incl_deg_, mag_decl_deg_, mag_noise_ut_;
  double height_m_ = 0.0;
  double baro_delay_s_ = 0.0;
  std::deque<std::pair<double, double>> baro_hist_;
  geometry_msgs::msg::Quaternion att_q_;
  std::mt19937 rng_{ 12345 };
  int gz_from_fw_[4] = { 1, 2, 3, 0 };

  bool started_ = false, have_cmd_ = false, armed_req_ = false;
  uint64_t sim_t0_us_ = 0, fw_t0_us_ = 0, last_stamp_us_ = 0, next_rc_us_ = 0;
  double now_s_ = 0, cmd_time_ = -1e9, arm_time_ = -1e9;
  double gyro_f_[3] = { 0, 0, 0 }, acc_f_[3] = { 0, 0, kG };
  std::array<uint16_t, 4> cmd_{ 1500, 1500, kRcMin, 1500 };

  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr motor_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr att_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pwm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr batt_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_srv_, disarm_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MagisSitlNode>());
  rclcpp::shutdown();
  return 0;
}
