#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

volatile float lowest=-0.20;
volatile float highest=0.0;
volatile float ground = -0.10;
volatile float digging_speed = 0.01;
volatile float extend_speed = 0.05;
volatile float chain_speed = 2.0;

class Extraction : public rclcpp::Node
{
public:
  Extraction()
  : Node("extraction")
  {
    auto topic_callback =
      [this](std_msgs::msg::String::UniquePtr msg) -> void {
        state=msg->data;
        if(msg->data == "activate"){
          //digging
          if(position>lowest){
            
            if(position>ground){
              motor_out.data=0;
              linear_out.data=-extend_speed;
            }
            else{
              motor_out.data=chain_speed;
              linear_out.data=-digging_speed;
            }
          }
          else{
              motor_out.data=chain_speed;
              linear_out.data=0;
            }
          
          
        }
        else if(msg->data == "deactivate"){
          //retracting
          if(position<highest)
          {
            motor_out.data=0.0;
            linear_out.data=extend_speed;
          }
          else{
            motor_out.data=0;
            linear_out.data=0;
          }
          
        }
        else if(msg->data=="stop"){
          motor_out.data=0;
          linear_out.data=0;
        }
        else{
          RCLCPP_WARN(this->get_logger(), "extraction_state needs to be either activate or deactivate or stop");
        }
        extend_pub_ ->publish(linear_out);
        chain_pub_->publish(motor_out);
      };
    state_subscription_ =
      this->create_subscription<std_msgs::msg::String>("extraction_state", 10, topic_callback);
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/extraction/extension/state", 10,
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        if (!msg->position.empty()) {
          position=msg->position[0];
          if(position<=ground && state=="activate"){
            motor_out.data=chain_speed;
            chain_pub_->publish(motor_out);
          }
        }
      });

    RCLCPP_INFO(get_logger(), "Extraction node started");
    
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr extend_pub_ = create_publisher<std_msgs::msg::Float64>(
      "/cmd_vel/extraction_extension", 10);
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr chain_pub_ = create_publisher<std_msgs::msg::Float64>(
      "/cmd_vel/extraction_chain", 10);
    std_msgs::msg::Float64 motor_out;
    std_msgs::msg::Float64 linear_out;
  float position=0.0;
  std::string state = "stop";

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Extraction>());
  rclcpp::shutdown();
  return 0;
}
