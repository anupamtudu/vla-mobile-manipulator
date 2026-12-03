#include "mobile_manipulator_control/joint_controller_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace mobile_manipulator_control{
    JointControllerNode::JointControllerNode(const rclcpp::NodeOptions& options) : Node("joint_controller_node", options){
        loadParameters();

        command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(command_topic_, 10);
        target_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(target_topic_, 10, 
            [this](const sensor_msgs::msg::JointState& msg){ targetCallback(msg); });

        preset_sub_ = this->create_subscription<std_msgs::msg::String>(preset_topic_, 10, 
            [this](const std_msgs::msg::String& msg) { presetCallback(msg); });

        const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
        publish_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            [this]() { publishCommand(); }
        );

        RCLCPP_INFO(
            this->get_logger(), 
            "JointControllerNode ready: %zu joints, %zu presets, publishing to '%s' at %.1f Hz",
            joint_names_.size(), presets_.size(), command_topic_.c_str(), publish_rate_hz_);        
    }

    void JointControllerNode::loadParameters(){
        command_topic_ = this->declare_parameter<std::string>("command_topic", "/joint_command");
        target_topic_ = this->declare_parameter<std::string>("target_topic", "/arm_joint_target");
        preset_topic_ = this->declare_parameter<std::string>("preset_topic", "/arm_preset");
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 20.0);

        if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0){
            throw std::invalid_argument(
                "JointController: 'publish_rate_hz' must be finite and > 0"
            );
        }

        joint_names_ = this->declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
        const auto lower_limits = this->declare_parameter<std::vector<double>>("lower_limits", std::vector<double>{});
        const auto upper_limits = this->declare_parameter<std::vector<double>>("upper_limits", std::vector<double>());

        if (joint_names_.empty()){
            throw std::invalid_argument("JointControllerNode: 'joint_names' parameter must not be empty");
        }
        if (lower_limits.size() != joint_names_.size() || upper_limits.size() != joint_names_.size()){
            throw std::invalid_argument("JointControllerNode: 'joint_names', 'lower_limits', and 'upper_limits; sizes must match");
        }

        std::unordered_map<std::string, JointLimit> limits_map;
        limits_map.reserve(joint_names_.size());
        joint_index_map_.reserve(joint_names_.size());

        for (std::size_t i = 0; i < joint_names_.size(); ++i){
            if (!joint_index_map_.emplace(joint_names_[i], i).second){
                throw std::invalid_argument(
                    "JointControllerNode: duplicate joint name '" + joint_names_[i] + "'");
            }
            limits_map.emplace(
            joint_names_[i], JointLimit{lower_limits[i], upper_limits[i]});
        }

        limiter_.emplace(std::move(limits_map));

        const auto preset_names = this->declare_parameter<std::vector<std::string>>("preset_names", std::vector<std::string>{});
        const auto default_preset = this->declare_parameter<std::string>("default_preset", "");

        for (const auto& name : preset_names) {
            const auto raw_pose = this->declare_parameter<std::vector<double>>(
            "presets." + name, std::vector<double>{});
            if (raw_pose.size() != joint_names_.size()) {
                throw std::invalid_argument(
                    "JointControllerNode: preset '" + name + "' length does not match joint_names");
            }

            const auto clamped_pose = limiter_->clampPositions(joint_names_, raw_pose);
            if (clamped_pose != raw_pose) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Preset '%s' contained out-of-range values and was clamped to joint limits",
                    name.c_str());
                }
            presets_.emplace(name, clamped_pose);
        }

        const auto default_it = presets_.find(default_preset);
        if (default_it == presets_.end()) {
            throw std::invalid_argument(
                "JointControllerNode: default_preset '" + default_preset + "' not found in presets");
            }
        current_target_ = default_it->second;
    }

    void JointControllerNode::targetCallback(const sensor_msgs::msg::JointState& msg){
        if (msg.name.empty() && msg.position.empty()){
            return;
        }

        try{
            const auto clamped = limiter_->clampPositions(msg.name, msg.position);
            for (std::size_t i = 0; i < msg.name.size(); ++i){
                current_target_[joint_index_map_.at(msg.name[i])] = clamped[i];
            }
        } catch (const std::exception& e){
            RCLCPP_WARN(
                this->get_logger(), "Rejected incoming joint target command: %s", e.what()
            );
        }
    }

    void JointControllerNode::presetCallback(const std_msgs::msg::String& msg){
        const auto it = presets_.find(msg.data);
        if(it == presets_.end()){
            RCLCPP_WARN(
                this->get_logger(), "Unknown arm preset requested: '%s'", msg.data.c_str()
            );
            return;
        }

        current_target_ = it->second;
        RCLCPP_INFO(
            this->get_logger(), "Switched arm target to preset '%s'", msg.data.c_str()
        );
    }

    void JointControllerNode::publishCommand(){
        sensor_msgs::msg::JointState cmd_msg;
        cmd_msg.header.stamp = this->now();
        cmd_msg.name = joint_names_;
        cmd_msg.position = current_target_;
        command_pub_->publish(cmd_msg);
    }

}