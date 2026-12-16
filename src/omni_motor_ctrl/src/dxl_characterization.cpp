#include <rclcpp/rclcpp.hpp>
#include <dynamixel_workbench_toolbox/dynamixel_workbench.h>
#include <memory>
#include <fstream>
#include <chrono>

#define USB_ADDR "/dev/ttyUSB0"
#define BAUDRATE 1000000U
#define MOTOR_ID 3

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
    if (!dynamixel_wb_->init("/dev/ttyUSB0", 1000000U)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize Dynamixel.");
      rclcpp::shutdown();
    }

    // Ping motor
    uint16_t model_number = 0;
    if (!dynamixel_wb_->ping(3, &model_number))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to ping motor 1");
    }

    // Set torque on
    if (!dynamixel_wb_->torqueOn(3))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to turn torque on, on motor 3");
    }

    //Set initial velocity to zero if recovering from a previous experiment
    set_motor_pwm(3, 0);
    
    //if(!dynamixel_wb_->itemRead(3,"Current_Velocity", &item)) RCLCPP_INFO(this->get_logger(), "present velocity is %d", item);
    //else RCLCPP_INFO(this->get_logger(), "no read");
    if (!read_motor_velocity())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to get present velocity from motor 3 or velocity %f is higher than 0", motor_velocity);
      rclcpp::shutdown();
    }

    // Create a timer that takes a measurement every 10ms
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1), 
        std::bind(&DynamixelControl::frame_velocity_logger, this));
    
    // Open CSV file if not already opened
    csv_file_.open("velocity_data.csv", std::ios::out);
    if (!csv_file_.is_open())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open CSV file.");
      rclcpp::shutdown();
    }

    // Set output format to fixed-point notation with sufficient precision
    csv_file_ << std::fixed << std::setprecision(9); // Set precision to 9 digits to preserve nanoseconds

    //Start clock
    startclock = this->get_clock()->now();
  }

  ~DynamixelControl() {
    //Zero velocity
    set_motor_pwm(3, 0);
    //Zero torque
    if (!dynamixel_wb_->torqueOff(3))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to turn torque off, on motor");
    }
    dynamixel_wb_->reboot(3);
    delete dynamixel_wb_;
    csv_file_.close();
  }

private:
  DynamixelWorkbench *dynamixel_wb_;
  rclcpp::TimerBase::SharedPtr timer_;
  // CSV file stream to store velocity data
  std::ofstream csv_file_;
  rclcpp::Time startclock;
  float motor_velocity; 
  uint8_t motor_id = MOTOR_ID;


  void frame_velocity_logger()
  {
    //Check if 3 seconds have passed and assign the motor velocity
    if((this->get_clock()->now().seconds() - startclock.seconds()) > 3) set_motor_pwm(MOTOR_ID, 885);
    //Read motor velocity
    //if (!dynamixel_wb_->getPresentVelocityData(3,&motor_velocity))
    if(!read_motor_velocity())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to get present velocity from motor 3");
    }
    else
    {
      // Get ROS wall time (in seconds and nanoseconds)
      auto now = this->get_clock()->now();
      csv_file_ << now.seconds() << "," << motor_velocity << "\n";
      RCLCPP_INFO(this->get_logger(), "present velocity from motor 3 %f", motor_velocity);
    }
  }

  bool read_motor_velocity()
  {
    uint32_t item[4];
    if(!dynamixel_wb_->readRegister(MOTOR_ID,128, 4, &item[0]))
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to get present velocity from motor %d", motor_id);
      return false;
    }
    // Create an array to hold the 4 uint32_t values
    uint8_t bytes[4];

    // Copy each 32-bit integer into the byte array in little-endian order
    bytes[0] = static_cast<uint8_t>(item[0] & 0xFF);
    bytes[1] = static_cast<uint8_t>((item[0] >> 8) & 0xFF);
    bytes[2] = static_cast<uint8_t>((item[0] >> 16) & 0xFF);
    bytes[3] = static_cast<uint8_t>((item[0] >> 24) & 0xFF);

    // Use memcpy to interpret the bytes as a float
    motor_velocity = static_cast<float>(bytes[0]) * 0.229 * M_PI / 30.0;
    //std::memcpy(&motor_velocity, bytes, sizeof(motor_velocity));
    RCLCPP_INFO(this->get_logger(), "Velocity is %f, %d, %d, %d, %d", motor_velocity, bytes[0], bytes[1], bytes[2], bytes[3]);
    return true;
  }


  bool set_motor_pwm(uint8_t motor_id, int PWM) 
  {
    if (!dynamixel_wb_->itemWrite(motor_id, "Goal_PWM" , PWM)){
      RCLCPP_ERROR(this->get_logger(), "Failed to set goal velocity for motor %d.", motor_id);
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