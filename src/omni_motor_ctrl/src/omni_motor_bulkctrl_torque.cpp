#include <rclcpp/rclcpp.hpp>
#include <dynamixel_workbench_toolbox/dynamixel_workbench.h>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <memory>
#include <array>
#include <sstream>
#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

#define USB_ADDR "/dev/dynamixel"
#define BAUDRATE 1000000U

#define RPM2RADPERSEC 0.104719755
#define MAX_VEL_RPM 68.7

class DynamixelControl : public rclcpp::Node 
{
public:
  DynamixelControl() : Node("dynamixel_control_node") 
  {
    dynamixel_wb_ = new DynamixelWorkbench();

    // Initialize the Dynamixel
    if (!dynamixel_wb_->init(USB_ADDR, 1000000U)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize Dynamixel.");
      rclcpp::shutdown();
    }

    //Prepare odometry publish topic(assume no slippage)
    velocity_publisher_= this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("/omni/wheel_odometry",1); 

    // Subscribe to user wrench command topic
    wrench_subscriber_ = this->create_subscription<geometry_msgs::msg::Wrench>(
      "/omni/cmd_wrench", 1,
      std::bind(&DynamixelControl::wrench_callback, this, std::placeholders::_1));

    // Subscribe to joystick velocity command topic from twist_mux
    joy_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/omni/cmd_vel", 1,
      std::bind(&DynamixelControl::joy_vel_callback, this, std::placeholders::_1));

    // Initiate motors
    uint16_t model_number = 0;
    for(auto id : DXL_IDS){
      if (!dynamixel_wb_->ping(id, &model_number))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to ping motor with ID %d", id);
      }

      //Get raw voltage and update TORQUE2CURR constant
      int32_t raw_voltage = 0;
      if (!dynamixel_wb_->itemRead(id, "Present_Input_Voltage", &raw_voltage))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to read voltage from motor %d", id);
      }
      raw_voltage = raw_voltage*0.1;
      TORQUE2CURR *= raw_voltage/12.0;
      TORQUE_LIM *= raw_voltage/12.0;

      //Set current limits?
      /*
      uint8_t data[4];  // 4-byte buffer
      data[0] = DXL_LOBYTE(DXL_LOWORD(ACC_MS));
      data[1] = DXL_HIBYTE(DXL_LOWORD(ACC_MS));
      data[2] = DXL_LOBYTE(DXL_HIWORD(ACC_MS));
      data[3] = DXL_HIBYTE(DXL_HIWORD(ACC_MS));
      if(!dynamixel_wb_->writeRegister(id, 108, 4, data))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to set acceleration value in ms to motor with ID %d", id);
      }
      */

      // Set torque on
      if (!dynamixel_wb_->torqueOn(id))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to turn torque on, on motor with ID %d", id);
      }
    }

    //Initialize sync read/write vars
    if (!dynamixel_wb_->addSyncWriteHandler(DXL_IDS[0], "Goal_Current"))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize sync write handler");
      rclcpp::shutdown();
    }
    if (!dynamixel_wb_->addSyncReadHandler(DXL_IDS[0], "Present_Velocity"))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize sync read handler");
      rclcpp::shutdown();
    }

    //Instantiate Jacobian
    initGainsAndJacobians();

    //Set zero torques
    set_motor_torques(Eigen::Vector3d::Zero());

    // Create a timer that calls frame_velocity_publisher at 100 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10), 
        std::bind(&DynamixelControl::frame_velocity_publisher, this));

    // Create a timer that arbitrates and sends motor torques at 100 Hz
    command_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&DynamixelControl::command_timer_callback, this));

    // Initialize velocity frame covariance
    current_frame_velocity.header.frame_id = "base_link";
    current_frame_velocity.twist.twist.linear.x = current_frame_velocity.twist.twist.linear.y = current_frame_velocity.twist.twist.angular.z = 0.0 ;
    std::array<double, 36> omni_covariance{}; 
    for(uint8_t i=0;i<36;i+=7) omni_covariance[i] = 0.01;
    current_frame_velocity.twist.set__covariance(omni_covariance);
  }

  ~DynamixelControl() {
    std::cout << "Destructor called" << std::endl;
    set_motor_torques(Eigen::Vector3d::Zero());
    for(auto id : DXL_IDS)
    {
      // Set torque off
      if (!dynamixel_wb_->torqueOff(id))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to turn torque off, on motor with ID %d", id);
      }
    }
    delete dynamixel_wb_;
    dynamixel_wb_ = nullptr;
  }

private:
  DynamixelWorkbench *dynamixel_wb_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr wrench_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr joy_vel_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_publisher_;
  geometry_msgs::msg::TwistWithCovarianceStamped current_frame_velocity;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr command_timer_;

  Eigen::Vector3d wrench_torques_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d joy_vel_torques_ = Eigen::Vector3d::Zero();
  rclcpp::Time last_joy_vel_time_;
  bool joy_vel_active_ = false;
  static constexpr double JOY_VEL_TIMEOUT_SEC = 0.1;

  static constexpr float VELOCITY_LIM_RADPERSEC = MAX_VEL_RPM * RPM2RADPERSEC;
  Eigen::Matrix3d J_vel, J_vel_inv, J_torque;          // 3x3

  static constexpr uint32_t ACC_MS = 500;
  static constexpr std::array<uint8_t, 3> DXL_IDS = {0, 1, 2};
  static constexpr auto DXL_NUM = DXL_IDS.size();

  static constexpr uint8_t SYNC_WRITE_HANDLER = 0;
  static constexpr uint8_t SYNC_READ_HANDLER  = 0;
  float TORQUE2CURR= 4.7/4.5; // Taken from DXL manual Torque-Curr plot for 12Volts. Units are \frac{N*m}{Amp}. 
  float TORQUE_LIM = 4.7; //For nominal operation

   // ----- Helpers -----
   // --------------------------------------------------------------------------------------------------------------------------
  // ---------------------------------------------------------------------------------------------------------------------------
   // --------------------------------------------------------------------------------------------------------------------------

  void initGainsAndJacobians() {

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
    J_vel = J / a_;

    // J_vel_inv
    J_vel_inv = J_vel.inverse();

    //J_torque converts frame forces torques to wheel torques
    J_torque = J_vel_inv.transpose();
  }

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

  template<typename T>
  T saturate(T val, T min, T max) {
      return std::min(std::max(val, min), max);
  }

  static float deg2rad(double d) { return d * M_PI / 180.0; }
  static float rad2deg(double r) { return r * 180.0 / M_PI; }
  // --------------------------------------------------------------------------------------------------------------------------
  // ---------------------------------------------------------------------------------------------------------------------------
  // --------------------------------------------------------------------------------------------------------------------------

 void frame_velocity_publisher() 
{
  int32_t raw_present_velocities[DXL_NUM] = {0};

  // Perform sync read
  if (!dynamixel_wb_->syncRead(SYNC_READ_HANDLER))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed sync read");
    return;
  }

  // Extract read data
  if (!dynamixel_wb_->getSyncReadData(SYNC_READ_HANDLER,raw_present_velocities))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to get sync read data");
    return;
  }

  // Convert Dynamixel values -> rad/s
  Eigen::Vector3d current_motor_velocities = Eigen::Vector3d::Zero();

  for (uint8_t i = 0; i < DXL_NUM; i++)
  {
    current_motor_velocities(i) =dynamixel_wb_->convertValue2Velocity(DXL_IDS[i],raw_present_velocities[i]);
  }

  // Wheel velocities -> frame velocities
  Eigen::Vector3d current_frame_velocities =J_vel_inv * current_motor_velocities;

  // Fill ROS message
  current_frame_velocity.header.stamp = this->now();
  current_frame_velocity.twist.twist.linear.x =current_frame_velocities(0);
  current_frame_velocity.twist.twist.linear.y =current_frame_velocities(1);
  current_frame_velocity.twist.twist.angular.z =current_frame_velocities(2);

  // Publish
  velocity_publisher_->publish(current_frame_velocity);
}

  void wrench_callback(const geometry_msgs::msg::Wrench::SharedPtr msg) 
  {
    // Convert user wrench command to wheel torques using Jacobian.
    // This callback only stores the resulting torques. The 100 Hz command
    // timer decides whether to use these torques or joystick-derived torques.
    Eigen::Vector3d des_frame_wrench(msg->force.x, msg->force.y, msg->torque.z);
    wrench_torques_ = J_torque * des_frame_wrench;

    RCLCPP_INFO(this->get_logger(),("Stored wrench motor torques[Nm] vector: " + vecToString(wrench_torques_)).c_str());
  }

  void joy_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_joy_vel_time_ = this->now();
    joy_vel_active_ = true;

    Eigen::Vector3d des_frame_velocity(
      msg->linear.x,
      msg->linear.y,
      msg->angular.z);

    //Convert desired_velocity to a desired frame wrench using the Jacobian
    Eigen::Vector3d des_per_motor_velocity = J_vel * des_frame_velocity;
    joy_vel_torques_ = des_per_motor_velocity * (VELOCITY_LIM_RADPERSEC / TORQUE_LIM) * 0.5;
    //Saturate
    joy_vel_torques_ = joy_vel_torques_ * 1.0;
  }

  void command_timer_callback()
  {
    const auto now = this->now();

    if (joy_vel_active_ && (now - last_joy_vel_time_).seconds() > JOY_VEL_TIMEOUT_SEC)
    {
      joy_vel_active_ = false;
      joy_vel_torques_ = Eigen::Vector3d::Zero();
    }

    if (joy_vel_active_)
    {
      RCLCPP_INFO(this->get_logger(),"Joy vel active");
      set_motor_torques(joy_vel_torques_);
    }
    else
    {
      set_motor_torques(wrench_torques_);
    }
  }

  void set_motor_torques(const Eigen::Vector3d& torques)
  {
    //Take torque make it current and saturate
    int32_t raw_goal_currents[DXL_NUM];
    for (uint8_t i = 0; i < DXL_NUM; i++) 
    {
      float torque = saturate(static_cast<float>(torques(i)), -TORQUE_LIM, TORQUE_LIM);
      float current = (torque / TORQUE2CURR) * 1000.0f;// This is an integer value. The unit value in DXL is 2.69mA.
      raw_goal_currents[i] = dynamixel_wb_->convertCurrent2Value(DXL_IDS[i], current);
    }

    //Write to DXLs
    if (!dynamixel_wb_->syncWrite(SYNC_WRITE_HANDLER, raw_goal_currents)) 
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to sync write goal currents");
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DynamixelControl>();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();                 // returns when SIGINT triggers shutdown internally

  exec.remove_node(node);      // optional but tidy
  node.reset();                // run ~DynamixelControl() here (close USB)
  rclcpp::shutdown();       // not needed if spin returned via SIGINT; harmless if called
  return 0;
}