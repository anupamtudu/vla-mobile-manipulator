# pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "mobile_manipulator_control/joint_limiter.hpp"

namespace mobile_manipulator_control{
    class JointControllerNode : public rclcpp::Node{
        public:
            explicit JointControllerNode(
                const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
        
        private:
            void loadParameters();
            void targetCallback(const sensor_msgs::msg::JointState& msg);
            void presetCallback(const std_msgs::msg::String& msg);
            void publishCommand();

            std::string command_topic_;
            std::string target_topic_;
            std::string preset_topic_;
            double publish_rate_hz_{20.0};

            std::vector<std::string> joint_names_;
            std::unordered_map<std::string, std::size_t> joint_index_map_;
            std::optional<JointLimiter> limiter_;

            std::unordered_map<std::string, std::vector<double>> presets_;
            std::vector<double> current_target_;

            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_sub_;
            rclcpp::Subscription<std_msgs::msg::String>::SharedPtr preset_sub_;
            rclcpp::TimerBase::SharedPtr publish_timer_;
            
    };
}

