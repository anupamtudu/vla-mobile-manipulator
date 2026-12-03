#pragma once

#include <string>
#include <unordered_map>
#include <vector>

namespace mobile_manipulator_control{
    struct JointLimit{
        double lower;
        double upper;
    };

    class JointLimiter{
    public:
        explicit JointLimiter(std::unordered_map<std::string, JointLimit> limits);

        bool hasJoint(const std::string& joint_name) const noexcept;
        double clamp(const std::string& joint_name, double position) const;
        std::vector<double> clampPositions(
            const std::vector<std::string>& names,
            const std::vector<double>& positions) const;
        
    private:
        std::unordered_map<std::string, JointLimit> limits_;
    };
}
