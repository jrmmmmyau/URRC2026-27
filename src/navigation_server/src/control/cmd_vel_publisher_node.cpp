#include "navigation_server/control/cmd_vel_publisher.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<navigation_server::control::CmdVelPublisher>();

    RCLCPP_INFO(rclcpp::get_logger("cmd_vel_publisher"), "Ready to cmd_vel");

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
