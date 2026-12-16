#include <rclcpp/rclcpp.hpp>
#include <amt21_driver.h>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

static const std::string USB_ADDR1 = "/dev/amt21_encoder_1";
static const std::string USB_ADDR2 = "/dev/amt21_encoder_2";
static constexpr bool CALIBRATE_ENCODERS= true; //run calibration before starting
static constexpr int RATE = 100; //Hz can go up to 1kHz
static constexpr float kPi = 3.14159265358979323846;

class PendulumControl : public rclcpp::Node 
{
public:
  //Constructor
  PendulumControl() : Node("pendulum_control_node") 
  {
    // Initialize the Encoder interface
    for(uint8_t i=0;i<2;i++)
    {
      if (!driver[i].Open()) 
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize Encoder %d", i);
        rclcpp::shutdown();
      }
    }

    //Prepare odometry publish topic(assume no slippage)
    encoder_publisher_= this->create_publisher<std_msgs::msg::Float32MultiArray>("/omni/encoder_angles",1);
    joint_state_publisher_= this->create_publisher<sensor_msgs::msg::JointState>("joint_states",1);

    // Create a timer that calls frame_velocity_publisher every 100 ms
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000/RATE), 
        std::bind(&PendulumControl::encoder_angle_publisher, this));
    
    //Initialize the float32MultiyArray to hold 2 variables
    enc_val_pub.layout.dim.resize(1); // Resize for 1 dimension
    enc_val_pub.layout.dim[0].size = 2; // Set size to 2 (for two variables)
    enc_val_pub.layout.dim[0].stride = 1; // Set stride to 1 (for contiguous data)
    enc_val_pub.layout.dim[0].label = "encoder_values"; // Optional label
    enc_val_pub.data.resize(6); // Resize data to hold all values

    //Initialize joint state publisher
    //current_pendulum_joint_state.header.frame_id = "base_link";
    current_pendulum_joint_state.name = {"Pendulum_Joint_1","Pendulum_Joint_2"};
    current_pendulum_joint_state.position = {0.0,0.0};
    current_pendulum_joint_state.velocity = {0.0,0.0};

    //Fill up from default values
    enc_val_pub.data[2] = encoder_limits[1][0];
    enc_val_pub.data[3] = encoder_limits[1][1];
    enc_val_pub.data[4] = encoder_limits[0][0];
    enc_val_pub.data[5] = encoder_limits[0][1];

    //Calibration
    if(CALIBRATE_ENCODERS){
      RCLCPP_INFO(this->get_logger(), "Keep pendulum centered for 10 seconds");
      rclcpp::Clock clock; // Create a clock
      auto start_time = clock.now();
      //Reset fixed starting limits
      for(uint8_t i=0;i<2;i++)
      {
        encoder_limits[i][0] = kPi;
        encoder_limits[i][1] = -kPi;
      }

      std::vector<float> enc_meas0, enc_meas1;
      while ((clock.now() - start_time).seconds() < 10.0) 
      {
        //Read value
        float val0 = -driver[0].GetEncoderAngle();
        float val1 = -driver[1].GetEncoderAngle();
        if(val0>kPi) val0 -= 2*kPi; //[-180,180]
        if(val1>kPi) val1 -= 2*kPi; //[-180,180]
        //For some reason first 2 values are obsolete
        if(((clock.now()- start_time).seconds()) > 2.0)
        {
          enc_meas0.push_back(val0);
          enc_meas1.push_back(val1);
        }
        // Sleep for a short duration to avoid busy-waiting
        rclcpp::sleep_for(std::chrono::milliseconds(10)); // Adjust as necessary
      }

      //Pendulum is constantly at center. Take average of all measurements and set min-max based on mean (middle value)
      float enc_mean0 = std::accumulate(enc_meas0.begin(), enc_meas0.end(), 0.0f)/ enc_meas0.size();
      float enc_mean1 = std::accumulate(enc_meas1.begin(), enc_meas1.end(), 0.0f)/ enc_meas1.size();

      enc_val_pub.data[2] = enc_mean0 - 15.0*kPi/180.0;
      enc_val_pub.data[3] = enc_mean0 + 15.0*kPi/180.0;
      enc_val_pub.data[4] = enc_mean1 - 15.0*kPi/180.0;;
      enc_val_pub.data[5] = enc_mean1 + 15.0*kPi/180.0;
      //Print
      RCLCPP_INFO(this->get_logger(), "Min max values are %f %f %f %f", enc_val_pub.data[2],enc_val_pub.data[3],enc_val_pub.data[4],enc_val_pub.data[5]);
    }
    //Update zero position 
    encoder_zero_values.push_back(enc_val_pub.data[2] + (enc_val_pub.data[3]-enc_val_pub.data[2])/2.0);
    encoder_zero_values.push_back(enc_val_pub.data[4] + (enc_val_pub.data[5]-enc_val_pub.data[4])/2.0);
    RCLCPP_INFO(this->get_logger(), "Center values are %f %f", encoder_zero_values[0], encoder_zero_values[1]);

    //Update first position data 
    for(uint8_t i=0;i<2;i++)
    {
      //Read value
      float val = -driver[i].GetEncoderAngle();
      if(val>kPi) val -=2*kPi; //[-180,180]
      //Limits check
      if(val>enc_val_pub.data[i*2+2] && val<enc_val_pub.data[i*2+3]) 
      {
        enc_val_pub.data[i] = val;
        //Adjust for joint state publisher
        current_pendulum_joint_state.position[i] = enc_val_pub.data[i] - encoder_zero_values[i];
      }
    }

    //If all goes well inform user 
    RCLCPP_INFO(this->get_logger(), "MAIN LOOP");
  }
  //Destructor
  ~PendulumControl() {
    for(uint8_t i=0;i<2;i++)  driver[i].Close();
  }

private:
  //Vars and functins
  Amt21Driver driver[2] = {Amt21Driver(USB_ADDR1, AMT21Resolution::k14Bit, AMT21BaudRate::k115200, AMT21TurnType::kSingleTurn), 
                           Amt21Driver(USB_ADDR2, AMT21Resolution::k14Bit, AMT21BaudRate::k115200, AMT21TurnType::kSingleTurn)};
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr encoder_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  sensor_msgs::msg::JointState current_pendulum_joint_state;
  std::vector<float> encoder_zero_values;
  std_msgs::msg::Float32MultiArray enc_val_pub = std_msgs::msg::Float32MultiArray();
  rclcpp::TimerBase::SharedPtr timer_;
  float encoder_limits[2][2] = {{-4.259357, -4.010454}, {-0.719864, -0.481315}}; //For our pendulum


  void encoder_angle_publisher() 
  {
    for(uint8_t i=0;i<2;i++)
    {
      //Read value
      float val = -driver[i].GetEncoderAngle();
      if(i==0) current_pendulum_joint_state.header.stamp = this->get_clock()->now();
      if(val>kPi) val -=2*kPi; //[-180,180]
      if (i==0) std::cout << val << std::endl; 
      //Limits check
      if(val>enc_val_pub.data[i*2+2] && val<enc_val_pub.data[i*2+3]) 
      {
        enc_val_pub.data[i] = val;
        //Adjust for joint state publisher
        current_pendulum_joint_state.velocity[i] = ((enc_val_pub.data[i] - encoder_zero_values[i]) - current_pendulum_joint_state.position[i])*RATE;
        current_pendulum_joint_state.position[i] = enc_val_pub.data[i] - encoder_zero_values[i];
        if (i==0) std::cout << "Raw: " << val << ", Robot: " << current_pendulum_joint_state.position[i] << std::endl; 
      }
      else std::cout << "OUT OF BOUNDS" << std::endl;
    }
    //Publish
    encoder_publisher_->publish(enc_val_pub);
    joint_state_publisher_->publish(current_pendulum_joint_state);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PendulumControl>());
  rclcpp::shutdown();
  return 0;
}