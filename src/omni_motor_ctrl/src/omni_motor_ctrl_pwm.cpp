#include <rclcpp/rclcpp.hpp>
#include <dynamixel_workbench_toolbox/dynamixel_workbench.h>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <memory>

#define USB_ADDR "/dev/dynamixel"
#define BAUDRATE 1000000U
#define L 0.1285
#define alpha 0.101 //0.041
#define DXL_MAX_VEL_RPM 70.0
#define ONE_RAD_PER_SEC_TO_RPM 9.5493
#define DXL_MAX_PWM 885

template<typename T>
T saturate(T val, T min, T max) {
    return std::min(std::max(val, min), max);
}

class DynamixelControl : public rclcpp::Node 
{
public:
  DynamixelControl() : Node("dynamixel_control_node") 
  {
    dynamixel_wb_ = new DynamixelWorkbench();

    // Initialize the Dynamixel
    if (!dynamixel_wb_->init("/dev/dynamixel", 1000000U)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize Dynamixel.");
      rclcpp::shutdown();
    }

    //Prepare odometry publish topic(assume no slippage)
    velocity_publisher_= this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("/omni/wheel_odometry_vel",1);
    wheel_state_publisher_= this->create_publisher<sensor_msgs::msg::JointState>("joint_states",1);

    // Subscribe to velocity topic
    velocity_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/omni/cmd_vel", 1,
      std::bind(&DynamixelControl::velocity_callback_to_pwm, this, std::placeholders::_1));

    // Ping motors
    uint16_t model_number = 0;
    for(uint8_t i=1;i<=3;i++){
      //Ping
      if (!dynamixel_wb_->ping(i, &model_number))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to ping motor %d",i);
        rclcpp::shutdown();
      }

      // Set max PWM
      if (!dynamixel_wb_->setPWMControlMode(i))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to setPWM mode, on motor %d", i);
        rclcpp::shutdown();
      }

      // Set torque on
      if (!dynamixel_wb_->torqueOn(i))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to turn torque on, on motor %d", i);
        rclcpp::shutdown();
      }

      //Set initial pwm to zero (useful if recovering from a previous experiment)
      set_motor_pwm(i, 0);
    }


    //Read current position of each wheel. This will be initialized to a zero joint value
    for(uint8_t i=1;i<=3;i++)
    {
      //Read motor velocity
      if (!dynamixel_wb_->getPresentPositionData(i, &motor_position_init[i-1]))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to get present position from motor %d",i);
      }
    }

    //current_wheel_joint_state.header.frame_id = "base_link";
    current_wheel_joint_state.name = {"Wheel_1_RotJoint","Wheel_2_RotJoint","Wheel_3_RotJoint"};
    current_wheel_joint_state.position = {0.0,0.0,0.0};
    current_wheel_joint_state.velocity = {0.0,0.0,0.0};

    // Create a timer that calls frame_velocity_publisher every 100 ms
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10), 
        std::bind(&DynamixelControl::frame_state_publisher_, this));
    
    // Create a timer that calls frame_velocity_publisher every 100 ms
    timer_2 = this->create_wall_timer(
        std::chrono::milliseconds(1000), 
        std::bind(&DynamixelControl::on_timer_expire_zero_pwm, this));

    // Initialize velocity frame covariance
    current_frame_velocity.header.frame_id = "base_link";
    current_frame_velocity.twist.twist.linear.x = current_frame_velocity.twist.twist.linear.y = current_frame_velocity.twist.twist.angular.z = 0.0 ;
    std::array<double, 36> omni_covariance{}; 
    for(uint8_t i=0;i<36;i+=7) omni_covariance[i] = 0.1;
    current_frame_velocity.twist.set__covariance(omni_covariance);

  }

  ~DynamixelControl() {
    for(uint8_t i=1;i<=3;i++)
    {
      //Zero pwm
      set_motor_pwm(i, 0);
      //Zero torque
      if (!dynamixel_wb_->torqueOff(i))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to turn torque off, on motor %d", i);
      }
    }
    delete dynamixel_wb_;
  }

private:
  DynamixelWorkbench *dynamixel_wb_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_state_publisher_;
  geometry_msgs::msg::TwistWithCovarianceStamped current_frame_velocity;
  int32_t motor_position[3], motor_position_init[3];
  double wheel_reference_velocity[3];
  sensor_msgs::msg::JointState current_wheel_joint_state;
  rclcpp::TimerBase::SharedPtr timer_, timer_2;
  // To store the time of the last received message
  rclcpp::Time last_received_time_;
  // Create a clock instance that uses system time
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);


  void frame_state_publisher_()
  {
    //Step 1: Publish joint states
    current_wheel_joint_state.header.stamp = this->get_clock()->now();
    int32_t motor_position[3];
    //Read current position of each wheel. This will be initialized to a zero joint value
    for(uint8_t i=1;i<4;i++)
    {
      //Read motor position
      if (!dynamixel_wb_->getPresentPositionData(i, &motor_position[i-1]))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to get present position from motor %d",i);
      }
      else
      {
        //RCLCPP_INFO(this->get_logger(), "Position of motor %d is %f", i, current_wheel_joint_state.position[i-1]);
        //Convert to radians - currently we don't account for value overflow //TODO
        //current_wheel_joint_state.position[i-1] = 2 * M_PI * (motor_position[i-1]-motor_position_init[i-1])/4096.0;
        current_wheel_joint_state.position[i-1] = dynamixel_wb_->convertValue2Radian(i, motor_position[i-1]-motor_position_init[i-1]);
      }

      //Read motor velocity
      uint32_t item;
      if(!dynamixel_wb_->readRegister(i,128, 4, &item))
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to get present velocity from motor %d", i);
      }
      else{
        // Create an array to hold the 4 uint32_t values
        current_wheel_joint_state.velocity[i-1] = dynamixel_wb_->convertValue2Velocity(i, (int32_t) item);
      }
    }
    wheel_state_publisher_->publish(current_wheel_joint_state);

    //Step 2: Publish frame velocity
     //Convert to frame rotation. See Matlab code and paper
    current_frame_velocity.header.stamp = this->now();
    current_frame_velocity.twist.twist.linear.x = alpha *  ( -(std::sqrt(3)/3) * current_wheel_joint_state.velocity[0]  + (std::sqrt(3)/3) * current_wheel_joint_state.velocity[1]);
    current_frame_velocity.twist.twist.linear.y = alpha *  ( (2.0/3) * current_wheel_joint_state.velocity[2]  - (1.0/3) * current_wheel_joint_state.velocity[0] - (1.0/3) * current_wheel_joint_state.velocity[1]);
    current_frame_velocity.twist.twist.angular.z = - alpha *  ( (1/(3*L)) * current_wheel_joint_state.velocity[0] + (1/(3*L)) * current_wheel_joint_state.velocity[1] + (1/(3*L)) * current_wheel_joint_state.velocity[2]);
    velocity_publisher_->publish(current_frame_velocity);  
  }

  void velocity_callback_to_pwm(const geometry_msgs::msg::Twist::SharedPtr msg) //w.r.t. base_link
  {
    last_received_time_ = clock->now();
    //Convert to wheel angular velocity (rad/s). See Matlab code and paper
    double omegas[3] = {-(std::sqrt(3.0) * msg->linear.x / 2.0 + 1.0 * msg->linear.y / 2.0 + L * msg->angular.z)/alpha,
                          (std::sqrt(3.0) * msg->linear.x / 2.0 - 1.0 * msg->linear.y / 2.0 - L * msg->angular.z)/alpha,
                            (msg->linear.y - L* msg->angular.z) / alpha};

    //Convert to DXL velocity using built-in function
    for(uint8_t i=1; i<4; i++)
    {
      double omega_to_dxl_rpm = saturate(omegas[i-1] * ONE_RAD_PER_SEC_TO_RPM, -DXL_MAX_VEL_RPM, DXL_MAX_VEL_RPM);
      set_motor_pwm(i, static_cast<int>(std::floor((omega_to_dxl_rpm*DXL_MAX_PWM)/DXL_MAX_VEL_RPM)));
      usleep(250);
    }
  }

  void on_timer_expire_zero_pwm()
  {
    if ((clock->now() - last_received_time_).seconds() >= 1.0)
      {
        // If no new message, set PWM to zero
        for (uint8_t i = 1; i < 4; i++)
        {
          set_motor_pwm(i, 0);  // Set PWM to 0
          usleep(250);
        }
      }
  }

  bool set_motor_pwm(uint8_t motor_id, int PWM) 
  {
    if (!dynamixel_wb_->itemWrite(motor_id, "Goal_PWM" , PWM)){
      RCLCPP_ERROR(this->get_logger(), "Failed to set goal PWM %d for motor %d.", PWM, motor_id);
      return false;
    }
    return true;
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamixelControl>());
  rclcpp::shutdown();
  return 0;
}