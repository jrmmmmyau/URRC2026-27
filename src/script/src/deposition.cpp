#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"

class Deposition : public rclcpp::Node
{
public:
  Deposition()
  : Node("deposition")
  {
    auto topic_callback =
      [this](std_msgs::msg::String::UniquePtr msg) -> void {
        if(msg->data == "activate"){
          //extend depo
          out.data=0.18;
          depo_pub_->publish(out);
        }
        else if(msg->data == "deactivate"){
          //retract depo
          out.data=0.0;
          depo_pub_->publish(out);
        }
        else{
          RCLCPP_WARN(this->get_logger(), "depo_state needs to be either activate or deactivate");
        }
      };
    subscription_ =
      this->create_subscription<std_msgs::msg::String>("depo_state", 10, topic_callback);
    RCLCPP_INFO(get_logger(), "Depo node started");
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr depo_pub_ = create_publisher<std_msgs::msg::Float64>(
      "/cmd_pos/deposition_extension", 10);
  std_msgs::msg::Float64 out;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Deposition>());
  rclcpp::shutdown();
  return 0;
}