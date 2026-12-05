#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class Extraction : public rclcpp::Node
{
public:
  Extraction()
  : Node("extraction")
  {
    
  }

private:

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Extraction>());
  rclcpp::shutdown();
  return 0;
}