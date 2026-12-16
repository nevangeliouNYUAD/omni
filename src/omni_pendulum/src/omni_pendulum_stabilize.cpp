#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <Eigen/Dense>

#include <deque>
#include <fstream>
#include <cmath>
#include <array>
#include <vector>
#include <chrono>
#include <memory>

using std::placeholders::_1;
using namespace std::chrono_literals;

class PendulumStabilizer : public rclcpp::Node {
public:
  PendulumStabilizer()
  : Node("pendulum_stabilizer")
  , timeout_sec_(0.01)
  , pendulum_stabilized_(false)
  , time_buffer_(/*max size*/write_buffer_size_)
  , joint1_buffer_(write_buffer_size_)
  , joint2_buffer_(write_buffer_size_)
  , tau0_buffer_(write_buffer_size_)
  , tau1_buffer_(write_buffer_size_)
  , tau2_buffer_(write_buffer_size_)
  , FX_buffer_(write_buffer_size_)
  , FY_buffer_(write_buffer_size_)
  , tau_phi_buffer_(write_buffer_size_)
  {
    // Publishers / Subscribers
    // velocity_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/omni/cmd_vel", 1);
    velocity_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/nav_vel", 1);
    joint_sub_  = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 1,
                    std::bind(&PendulumStabilizer::jointCallback, this, _1));
    omni_pose_sub_   = this->create_subscription<geometry_msgs::msg::PoseStamped>("/vrpn_mocap/omni/pose", rclcpp::SensorDataQoS(),
                    std::bind(&PendulumStabilizer::odomPoseCallback, this, _1));
    omni_twist_sub_   = this->create_subscription<geometry_msgs::msg::TwistStamped>("/vrpn_mocap/omni/twist", rclcpp::SensorDataQoS(),
                    std::bind(&PendulumStabilizer::odomTwistCallback, this, _1));

    // Open log file
    log_file_.open("controller_log.txt", std::ios::out | std::ios::trunc);

    // Gains / matrices
    initGainsAndJacobians();

    // Initial references
    pend_init_pos_[0] = deg2rad(0.0);
    pend_init_pos_[1] = deg2rad(0.0);
    pend_init_tol_[0] = std::abs(0.0872665E-1);
    pend_init_tol_[1] = std::abs(0.0872665E-4);

    // Timer
    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(timeout_sec_),
      std::bind(&PendulumStabilizer::updateVector, this));

    t_init_ = getSimTime();
  }

  ~PendulumStabilizer() override {
    // Write CSV on destruction
    RCLCPP_INFO(this->get_logger(), ">>> destroy_node called. Writing CSV...");
    std::ofstream csv("controller_data.csv", std::ios::out | std::ios::trunc);
    csv << "Time [s],Joint1 [deg],Joint2 [deg],Tau0 [Nm],Tau1 [Nm],Tau2 [Nm],FX [N],FY [N],Tau_phi [Nm]\n";
    size_t N = time_buffer_.size();
    for (size_t i = 0; i < N; ++i) {
      csv << time_buffer_[i] << ","
          << joint1_buffer_[i] << ","
          << joint2_buffer_[i] << ","
          << tau0_buffer_[i]   << ","
          << tau1_buffer_[i]   << ","
          << tau2_buffer_[i]   << ","
          << FX_buffer_[i]     << ","
          << FY_buffer_[i]     << ","
          << tau_phi_buffer_[i] << "\n";
    }
    csv.close();
    if (log_file_.is_open()) log_file_.close();
  }

private:
  // ----- Callbacks -----
  void jointCallback(const sensor_msgs::msg::JointState & msg) {
    // Track only pendulum_joint1 and pendulum_joint2
    for (size_t i = 0; i < msg.name.size(); ++i) {
      const auto & name = msg.name[i];
      if (name == "Pendulum_Joint_1") {
        joint_pos_[0] = (i < msg.position.size()) ? msg.position[i] : 0.0;
        joint_vel_[0] = (i < msg.velocity.size()) ? msg.velocity[i] : 0.0;
      } else if (name == "Pendulum_Joint_2") {
        joint_pos_[1] = (i < msg.position.size()) ? msg.position[i] : 0.0;
        joint_vel_[1] = (i < msg.velocity.size()) ? msg.velocity[i] : 0.0;
      }
    }
    joint_received_ = true;
  }

  void odomPoseCallback(const geometry_msgs::msg::PoseStamped & msg) {
    odom_pos_x_ = msg.pose.position.x - odom_pos_x_init;
    odom_pos_y_ = msg.pose.position.y - odom_pos_y_init;
    odom_yaw_ = tf2::getYaw(msg.pose.orientation) - odom_yaw_init;
    if(!odom_pose_received_)
    {
      odom_pos_x_init = odom_pos_x_;
      odom_pos_y_init = odom_pos_y_;
      odom_yaw_init = odom_yaw_;
      odom_pos_x_ = odom_pos_y_ = odom_yaw_=0.0;
    }
    odom_pose_received_ = true;
  }

  void odomTwistCallback(const geometry_msgs::msg::TwistStamped & msg) {
    odom_vel_x_ = msg.twist.linear.x;
    odom_vel_y_ = msg.twist.linear.y;
    odom_yaw_rate_ = msg.twist.angular.z;
    odom_twist_received_ = true;
  }

  void updateVector() {
    if (!joint_received_ || !odom_pose_received_ || !odom_twist_received_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for joint and odom data...");
      return;
    }

    // Build state vector:
    // [pos_x, vel_x, j1_pos, j1_vel, pos_y, vel_y, j2_pos, j2_vel, yaw, yaw_rate]
    Eigen::Matrix<double,10,1> x;
    x << odom_pos_x_,
         odom_vel_x_,
         joint_pos_[0],
         joint_vel_[0],
         odom_pos_y_,
         odom_vel_y_,
         joint_pos_[1],
         joint_vel_[1],
         odom_yaw_,
         odom_yaw_rate_;

    //RCLCPP_INFO(this->get_logger(), ("State vector: " + vecToString(x)).c_str());

    Eigen::Vector3d tau_motors(0.0, 0.0, 0.0);
    Eigen::Vector3d u(0.0, 0.0, 0.0);
    Eigen::Vector3d velocity_per_motor{0.0, 0.0, 0.0};
    Eigen::Vector3d frame_velocity{0.0, 0.0, 0.0};

    const double t_now = getSimTime();

    // Initial stabilization for 30s (sim-time)
    if (!pendulum_stabilized_) {
      // Check tolerances
      bool ok =
        (std::abs(joint_pos_[0] - pend_init_pos_[0]) < pend_init_tol_[0]) &&
        (std::abs(joint_vel_[0])                      < pend_init_tol_[1]) &&
        (std::abs(joint_pos_[1] - pend_init_pos_[1]) < pend_init_tol_[0]) &&
        (std::abs(joint_vel_[1])                      < pend_init_tol_[1]);
	ok = true;

      if (ok) {
        pendulum_stabilized_ = true;
        RCLCPP_INFO(this->get_logger(),
          "Pendulum stabilized at initial position!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        // Reset timer for logging window
        t_init_ = t_now;
      }
      else {RCLCPP_INFO(this->get_logger(), "Pendulum not stabulized");}
    } else {
      // u = K * x  -> [Fx, Fy, tau_phi]
      u = K_ * x;
      RCLCPP_INFO(this->get_logger(), ("Input force [u] vector: " + vecToString(u)).c_str());

      // Convert input forces to wheel torques: tau = J_torque_ * u
      tau_motors = J_torque_ * u;
      RCLCPP_INFO(this->get_logger(), ("Output motor toqrue [tau] vector: " + vecToString(tau_motors)).c_str());

      // Convert wheel torques to per wheel velocity
      velocity_per_motor = tau_motors * (mot_vel_max / mot_torque_max);

      //Convert per wheel velocity to vehicle velocity
      frame_velocity = J_torque_.transpose() * velocity_per_motor;
      
    }

    // Merge outputs [3 motors + 2 pendulum joints]
    std::array<double,3> out = {
      frame_velocity(0), frame_velocity(1), frame_velocity(2)
    };

    // Publish
    geometry_msgs::msg::Twist msg;
    msg.linear.x = out[0];
    msg.linear.y = out[1];
    msg.linear.z = out[2];
    velocity_pub_->publish(msg);

    // Log to file
    if (log_file_.is_open() && pendulum_stabilized_) {
      log_file_ << "State vector: " << vecToString(x) << "\n";
      log_file_ << "Input [u] vector: " << vecToString(u) << "\n";
      log_file_ << "Torque [tau] vector: [" << out[0] << ", " << out[1] << ", " << out[2]
                << "]\n\n";
      log_file_.flush();
    }

    // Buffers for plotting (after stabilization)
    if (pendulum_stabilized_) {
      time_buffer_.push_back(t_now - t_init_);
      joint1_buffer_.push_back(rad2deg(joint_pos_[0]));
      joint2_buffer_.push_back(rad2deg(joint_pos_[1]));
      tau0_buffer_.push_back(out[0]);
      tau1_buffer_.push_back(out[1]);
      tau2_buffer_.push_back(out[2]);
      FX_buffer_.push_back(u(0));
      FY_buffer_.push_back(u(1));
      tau_phi_buffer_.push_back(u(2));
    }
  }

  // ----- Helpers / Setup -----
  void initGainsAndJacobians() {
    // K (3x10), then scale by 8
    K_.setZero();
    K_(0,0) = 29.2912; K_(0,1) = 49.9549; K_(0,2) = 565.4618; K_(0,3) = 176.7206;
    K_(1,4) = 29.4622; K_(1,5) = 49.3618; K_(1,6) = 557.5248; K_(1,7) = 167.2713;
    K_(2,8) = -0.0627; K_(2,9) = 0.4548;
    K_ *= 1.0;

    const double theta_ = deg2rad(-60.0);
    const double L_ = 0.1285;
    const double a_ = 0.101;
    // Wheel mounting angles
    const std::array<double,3> phi_deg = {90.0, 330.0, 210.0};
    std::array<double,3> phi = {deg2rad(phi_deg[0]), deg2rad(phi_deg[1]), deg2rad(phi_deg[2])};

    // Wheel positions relative to center
    const double dX[3] = { L_, -L_/2.0, -L_/2.0 };
    const double dY[3] = { 0.0, -std::sqrt(3.0)*L_/2.0, std::sqrt(3.0)*L_/2.0 };

    // Build J (3x3) rows per Python
    Eigen::Matrix3d J;
    for (int i = 0; i < 3; ++i) {
      double cphi = std::cos(phi[i]);
      double sphi = std::sin(phi[i]);
      double cth  = std::cos(theta_);
      double sth  = std::sin(theta_);

      J(i,0) = cphi * cth + sphi * sth;
      J(i,1) = cth * sphi - cphi * sth;
      J(i,2) = dX[i] * sphi - dY[i] * cphi;
    }

    // J_vel = J / a
    Eigen::Matrix3d J_vel = J / a_;

    // J_vel_inv
    Eigen::Matrix3d J_vel_inv = J_vel.inverse();

    // J_torque
    J_torque_ = J_vel_inv.transpose();

    // Init pendulum state refs
    //pend_init_pos_.setZero();
  }

  static double deg2rad(double d) { return d * M_PI / 180.0; }
  static double rad2deg(double r) { return r * 180.0 / M_PI; }

  template<typename Derived>
  std::string vecToString(const Eigen::MatrixBase<Derived> & v) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < v.size(); ++i) {
      oss << v(i);
      if (i + 1 < v.size()) oss << ", ";
    }
    oss << "]";
    return oss.str();
  }

  template<typename DerivedV, typename DerivedB>
  auto Clip(const Eigen::ArrayBase<DerivedV> & v, 
            const Eigen::ArrayBase<DerivedV> & bound) {
    return v.min(bound).max(-bound);
  }

  double getSimTime() {
    // Uses ROS time (sim time if /clock is active)
    return this->get_clock()->now().seconds();
  }

  // ----- Members -----
  // IO
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr omni_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr omni_twist_sub_;  
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::ofstream log_file_;

  // State flags
  bool joint_received_{false};
  bool odom_pose_received_{false};
  bool odom_twist_received_{false};

  // Timing
  const double timeout_sec_;
  double t_init_{0.0};
  const double mot_torque_max{7.1};
  const double mot_vel_max{7.33};

  // Gains / transforms
  Eigen::Matrix<double,3,10> K_;      // 3x10
  Eigen::Matrix3d J_torque_;          // 3x3

  // Pendulum init
  bool   pendulum_stabilized_;
  Eigen::Vector2d pend_init_pos_;
  std::array<double,2> pend_init_tol_;

  // Joint / odom storage
  std::array<double,2> joint_pos_{0.0, 0.0};
  std::array<double,2> joint_vel_{0.0, 0.0};
  double odom_pos_x_{0.0}, odom_pos_y_{0.0}, odom_pos_x_init{0.0}, odom_pos_y_init{0.0};
  double odom_vel_x_{0.0}, odom_vel_y_{0.0};
  double odom_yaw_{0.0}, odom_yaw_rate_{0.0}, odom_yaw_init{0.0};

  // Buffers (bounded deques)
  std::deque<double> time_buffer_;
  std::deque<double> joint1_buffer_;
  std::deque<double> joint2_buffer_;
  std::deque<double> tau0_buffer_;
  std::deque<double> tau1_buffer_;
  std::deque<double> tau2_buffer_;
  std::deque<double> FX_buffer_;
  std::deque<double> FY_buffer_;
  std::deque<double> tau_phi_buffer_;
  const int write_buffer_size_{20000};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PendulumStabilizer>();
  try {
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
