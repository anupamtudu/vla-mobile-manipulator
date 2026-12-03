#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "mobile_manipulator_control/joint_limiter.hpp"

namespace mobile_manipulator_control{
    namespace {
        class JointLimiterTest : public ::testing::Test{
        protected:
            JointLimiterTest() : limiter_({
                {"panda_joint1", {-2.8973, 2.8973}},
                {"panda_joint2", {-1.7628, 1.7628}},
                {"panda_joint3", {-2.8973, 2.8973}},
                {"panda_joint4", {-3.0718, -0.0698}},
                {"panda_joint5", {-2.8973, 2.8973}},
                {"panda_joint6", {-0.0175, 3.7525}},
                {"panda_joint7", {-2.8973, 2.8973}},
                {"panda_finger_joint1", {0.0, 0.04}},
                {"panda_finger_joint2", {0.0, 0.04}},
            }){}

            JointLimiter limiter_;
        };

        TEST(JointLimiterConstructorTest, RejectsEmptyLimitsMap){
            EXPECT_THROW(JointLimiter({}), std::invalid_argument);
        }

        TEST(JointLimiterConstructorTest, RejectsInvertedBounds){
            const std::unordered_map<std::string, JointLimit> bad_limits = {
                {"panda_joint1", {1.0, -1.0}},
            };
            EXPECT_THROW(JointLimiter{bad_limits}, std::invalid_argument);
        }

        TEST(JointLimiterConstructorTest, RejectsNonFiniteBounds){
            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            constexpr double inf = std::numeric_limits<double>::infinity();

            using LimitMap = std::unordered_map<std::string, JointLimit>;

            const LimitMap nan_lower = {{"panda_joint1", {nan, 1.0}}};
            const LimitMap nan_upper = {{"panda_joint1", {-1.0, nan}}};
            const LimitMap neg_inf_lower = {{"panda_joint1", {-inf, 1.0}}};
            const LimitMap pos_inf_upper = {{"panda_joint1", {-1.0, inf}}};

            EXPECT_THROW(JointLimiter{nan_lower}, std::invalid_argument);
            EXPECT_THROW(JointLimiter{nan_upper}, std::invalid_argument);
            EXPECT_THROW(JointLimiter{neg_inf_lower}, std::invalid_argument);
            EXPECT_THROW(JointLimiter{pos_inf_upper}, std::invalid_argument);
        }

        TEST(JointLimiterConstructorTest, AllowsDegenerateEqualBounds){
            const std::unordered_map<std::string, JointLimit> locked_limits = {
                {"locked_joint", {0.5, 0.5}},
            };
            const JointLimiter limiter(locked_limits);

            EXPECT_DOUBLE_EQ(limiter.clamp("locked_joint", -2.0), 0.5);
            EXPECT_DOUBLE_EQ(limiter.clamp("locked_joint", 0.5), 0.5);
            EXPECT_DOUBLE_EQ(limiter.clamp("locked_joint", 2.0), 0.5);
        }

        TEST_F(JointLimiterTest, PassesThroughInRangeValues){
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint1", 0.0), 0.0);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint4", -1.5), -1.5);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_finger_joint1", 0.02), 0.02);
        }

        TEST_F(JointLimiterTest, PreservesExactBoundaryValues){
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint1", -2.8973), -2.8973);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint1", 2.8973), 2.8973);

            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint4", -3.0718), -3.0718);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint4", -0.0698), -0.0698);

            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_finger_joint1", 0.0), 0.0);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_finger_joint1", 0.04), 0.04);
        }

        TEST_F(JointLimiterTest, ClampsBelowLowerAndAboveUpper){
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint1", -5.0), -2.8973);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint1", 5.0), 2.8973);

            // Asymmetric all-negative range: 0.0 is above the upper soft limit
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint4", -4.0), -3.0718);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_joint4", 0.0), -0.0698);

            // Narrow prismatic gripper range
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_finger_joint1", -0.01), 0.0);
            EXPECT_DOUBLE_EQ(limiter_.clamp("panda_finger_joint1", 0.10), 0.04);
        }
        
        TEST_F(JointLimiterTest, RecognizesOnlyActuatedFrankaJoints){
            const std::vector<std::string> actuated_joints = {
                "panda_joint1", "panda_joint2", "panda_joint3",
                "panda_joint4", "panda_joint5", "panda_joint6",
                "panda_joint7", "panda_finger_joint1", "panda_finger_joint2",
            };
            for (const auto& name: actuated_joints){
                EXPECT_TRUE(limiter_.hasJoint(name)) << "Expected joint: " << name;
            }

            const std::vector<std::string> non_actuated_joints = {
                "panda_joint8",
                "joint_caster_left",
                "joint_caster_right",
                "joint_caster_base",
                "joint_swing_left",
                "joint_swing_right",
                "",
            };

            for (const auto& name: non_actuated_joints){
                EXPECT_FALSE(limiter_.hasJoint(name)) << "Unexpected joint: " << name;
            }
        }
        
        TEST_F(JointLimiterTest, ThrowsOnUnknownOrBaseJoint){
            EXPECT_THROW(limiter_.clamp("joint_wheel_left", 0.0), std::out_of_range);
            EXPECT_THROW(limiter_.clamp("panda_joint8", 0.0), std::out_of_range);
            EXPECT_THROW(limiter_.clamp("", 0.0), std::out_of_range);
        }

        TEST_F(JointLimiterTest, ThrowsOnNanAndInfinityTargets){
            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            constexpr double inf = std::numeric_limits<double>::infinity();

            EXPECT_THROW(limiter_.clamp("panda_joint1", nan), std::invalid_argument);
            EXPECT_THROW(limiter_.clamp("panda_joint1", inf), std::invalid_argument);
            EXPECT_THROW(limiter_.clamp("panda_joint1", -inf), std::invalid_argument);
        }

        TEST_F(JointLimiterTest, ClampsFullNineJointCommand){
            const std::vector<std::string> names = {
                "panda_joint1", "panda_joint2", "panda_joint3",
                "panda_joint4", "panda_joint5", "panda_joint6",
                "panda_joint7", "panda_finger_joint1", "panda_finger_joint2",
            };
            const std::vector<double> targets = {
                -5.0, 0.5, 4.0, 0.0, -1.0, -0.5, 2.8973, -0.01, 0.08,
            };
            const std::vector<double> expected = {
                -2.8973, 0.5, 2.8973, -0.0698, -1.0, -0.0175, 2.8973, 0.0, 0.04,
            };

            const auto result = limiter_.clampPositions(names, targets);
            ASSERT_EQ(result.size(), expected.size());
            for (std::size_t i = 0; i < expected.size(); ++i) {
                EXPECT_DOUBLE_EQ(result[i], expected[i]) << "Mismatch at index " << i;
            }
        }

        TEST_F(JointLimiterTest, ClampsShuffledJointOrderCorrectly){
            const std::vector<std::string> names = {
                "panda_finger_joint2", "panda_joint4", "panda_joint6", "panda_joint1",
            };
            const std::vector<double> targets = {0.10, 1.0, -1.0, 0.25};
            const std::vector<double> expected = {0.04, -0.0698, -0.0175, 0.25};

            const auto result = limiter_.clampPositions(names, targets);
            ASSERT_EQ(result.size(), expected.size());
            for (std::size_t i = 0; i < expected.size(); ++i) {
                EXPECT_DOUBLE_EQ(result[i], expected[i]) << "Mismatch at index " << i;
            }
        }

        TEST_F(JointLimiterTest, ThrowsOnVectorSizeMismatch){
            const std::vector<std::string> names = {"panda_joint1", "panda_joint2"};
            const std::vector<double> too_few = {0.0};
            const std::vector<double> too_many = {0.0, 0.0, 0.0};

            EXPECT_THROW(limiter_.clampPositions(names, too_few), std::invalid_argument);
            EXPECT_THROW(limiter_.clampPositions(names, too_many), std::invalid_argument);
        }

        TEST_F(JointLimiterTest, HandlesEmptyVectorsCleanly){
            const auto result = limiter_.clampPositions({}, {});
            EXPECT_TRUE(result.empty());
        }

        TEST_F(JointLimiterTest, ThrowsIfBatchContainsUnknownJointOrNan) {
            constexpr double nan = std::numeric_limits<double>::quiet_NaN();

            const std::vector<std::string> names_with_unknown = {
                "panda_joint1", "joint_wheel_left",
            };
            const std::vector<double> valid_targets = {0.0, 0.0};
            EXPECT_THROW(
                limiter_.clampPositions(names_with_unknown, valid_targets),
                std::out_of_range);

            const std::vector<std::string> valid_names = {
                "panda_joint1", "panda_joint2",
            };
            const std::vector<double> targets_with_nan = {0.0, nan};
            EXPECT_THROW(
                limiter_.clampPositions(valid_names, targets_with_nan),
                std::invalid_argument);
        }
    }
}
