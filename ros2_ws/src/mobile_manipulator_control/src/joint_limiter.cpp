#include "mobile_manipulator_control/joint_limiter.hpp"

#include <algorithm>
#include <stdexcept>
#include <cmath>
#include <utility>
#include <cstddef>

namespace mobile_manipulator_control{
    JointLimiter::JointLimiter(std::unordered_map<std::string, JointLimit> limits) : limits_(std::move(limits)){
        if (limits_.empty()){
            throw std::invalid_argument("Joint limits map cannot be empty.");
        }

        for (const auto& [name, limit] : limits_){
            if (!std::isfinite(limit.lower) || !std::isfinite(limit.upper) || limit.lower > limit.upper){
                throw std::invalid_argument("Invalid limits for joint '" + name + "': bounds must be finite and lower must not exceed upper.");
            }
        }
    }

    bool JointLimiter::hasJoint( const std::string& joint_name) const noexcept{
        return limits_.find(joint_name) != limits_.end();
    }

    double JointLimiter::clamp(const std::string& joint_name, double position) const{
        const auto it = limits_.find(joint_name);
        if (it == limits_.end()){
            throw std::out_of_range("Unknown joint: '" + joint_name + "'.");
        }
        if (!std::isfinite(position)){
            throw std::invalid_argument("Target position for joint '" + joint_name + "' must be finite.");
        }

        const auto& limit = it->second;
        return std::clamp(position, limit.lower, limit.upper);
    }

    std::vector<double> JointLimiter::clampPositions(
        const std::vector<std::string>& names,
        const std::vector<double>& positions) const{
            if (names.size() != positions.size()){
                throw std::invalid_argument("Joint names and positions must have the same size.");
            }

            std::vector<double> clamped;
            clamped.reserve(positions.size());

            for (std::size_t i = 0; i < names.size(); ++i){
                clamped.push_back(clamp(names[i], positions[i]));
            }
            return clamped;
        }
}