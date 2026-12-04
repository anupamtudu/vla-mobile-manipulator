#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "mobile_manipulator_control/joint_controller_node.hpp"

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<mobile_manipulator_control::JointControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}