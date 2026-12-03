#include <gtest/gtest.h>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "mobile_manipulator_control/joint_controller_node.hpp"

namespace mobile_manipulator_control{
    using namespace std::chrono_literals;

    class JointControllerNodeTest : public ::testing::Test{
        protected:
            static void SetUpTestSuite(){
                if (!rclcpp::ok()){
                    rclcpp::init(0, nullptr);
                }
            }

            static void TearDownTestSuite(){
                if (rclcpp::ok()){
                    rclcpp::shutdown();
                }
            }

            void SetUp() override {
                rclcpp::NodeOptions options;
                options.arguments({"--ros-args", "--params-file", FRANKA_CONFIG_PATH});

                controller_node_ = std::make_shared<JointControllerNode>(options);
                test_node_ = std::make_shared<rclcpp::Node>("test_harness_node");

                executor_.add_node(controller_node_);
                executor_.add_node(test_node_);

                cmd_sub_ = test_node_->create_subscription<sensor_msgs::msg::JointState>(
                "/joint_command", 10,
                [this](const sensor_msgs::msg::JointState& msg) { latest_cmd_ = msg; });

                target_pub_ = test_node_->create_publisher<sensor_msgs::msg::JointState>(
                "/arm_joint_target", 10);
                preset_pub_ = test_node_->create_publisher<std_msgs::msg::String>(
                "/arm_preset", 10);
            }

            void TearDown() override {
                executor_.remove_node(test_node_);
                executor_.remove_node(controller_node_);
                cmd_sub_.reset();
                target_pub_.reset();
                preset_pub_.reset();
                test_node_.reset();
                controller_node_.reset();
                latest_cmd_.reset();
            }

            bool spinUntil(
                const std::function<bool()>& condition,
                std::chrono::milliseconds timeout = 3000ms)
            {
                const auto deadline = std::chrono::steady_clock::now() + timeout;
                while (std::chrono::steady_clock::now() < deadline) {
                executor_.spin_some();
                if (condition()) {
                    return true;
                }
                std::this_thread::sleep_for(10ms);
                }
                return condition();
            }

            std::shared_ptr<JointControllerNode> controller_node_;
            std::shared_ptr<rclcpp::Node> test_node_;
            rclcpp::executors::SingleThreadedExecutor executor_;

            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr target_pub_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr preset_pub_;
            std::optional<sensor_msgs::msg::JointState> latest_cmd_;
    };

    TEST_F(JointControllerNodeTest, LoadsYamlAndPublishesDefaultHomePose) {
        ASSERT_TRUE(spinUntil([this]() { return latest_cmd_.has_value(); }));

        ASSERT_EQ(latest_cmd_->name.size(), 9u);
        ASSERT_EQ(latest_cmd_->position.size(), 9u);
        EXPECT_EQ(latest_cmd_->name[0], "panda_joint1");
        EXPECT_NEAR(latest_cmd_->position[0], 0.0, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[1], -0.785, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[7], 0.04, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[8], 0.04, 1e-4);
    }

    TEST_F(JointControllerNodeTest, SwitchesToReadyPreset) {
        ASSERT_TRUE(spinUntil([this]() {
            return preset_pub_->get_subscription_count() > 0 && latest_cmd_.has_value();
        }));

        std_msgs::msg::String msg;
        msg.data = "ready";
        preset_pub_->publish(msg);

        ASSERT_TRUE(spinUntil([this]() {
            return latest_cmd_.has_value() && std::abs(latest_cmd_->position[0] - 0.5) < 1e-4;
        }));

        EXPECT_NEAR(latest_cmd_->position[0], 0.5, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[7], 0.0, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[8], 0.0, 1e-4);
    }

    TEST_F(JointControllerNodeTest, ClampsOutOfRangeTargetCommand) {
        ASSERT_TRUE(spinUntil([this]() {
            return target_pub_->get_subscription_count() > 0 && latest_cmd_.has_value();
        }));

        sensor_msgs::msg::JointState target;
        target.name = {"panda_joint1", "panda_finger_joint1"};
        target.position = {9.9, -0.5};
        target_pub_->publish(target);

        ASSERT_TRUE(spinUntil([this]() {
            return latest_cmd_.has_value() && std::abs(latest_cmd_->position[0] - 2.8973) < 1e-4;
        }));

        EXPECT_NEAR(latest_cmd_->position[0], 2.8973, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[7], 0.0, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[1], -0.785, 1e-4);
    }

    TEST_F(JointControllerNodeTest, RejectsUnknownBaseJointWithoutCorruptingState) {
        ASSERT_TRUE(spinUntil([this]() {
            return target_pub_->get_subscription_count() > 0 && latest_cmd_.has_value();
        }));

        sensor_msgs::msg::JointState invalid_target;
        invalid_target.name = {"joint_wheel_left"};
        invalid_target.position = {1.0};
        target_pub_->publish(invalid_target);

        // Spin past several 20 Hz publish cycles and verify state remained at 'home'
        latest_cmd_.reset();
        ASSERT_TRUE(spinUntil([this]() { return latest_cmd_.has_value(); }));
        EXPECT_NEAR(latest_cmd_->position[0], 0.0, 1e-4);
        EXPECT_NEAR(latest_cmd_->position[7], 0.04, 1e-4);
    }

    TEST(JointControllerNodeStartupTest, ThrowsWithoutParameters) {
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
        EXPECT_THROW(
            std::make_shared<JointControllerNode>(rclcpp::NodeOptions()),
            std::invalid_argument);
        rclcpp::shutdown();
    }
}