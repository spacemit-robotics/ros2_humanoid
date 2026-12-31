// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include <atomic>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "g1_omni_collision.hpp"
#include "g1_omni_tracking.hpp"

namespace humanoid {
using PoseStamped = geometry_msgs::msg::PoseStamped;
using TwistStamped = geometry_msgs::msg::TwistStamped;

class G1OmniController : public nav2_core::Controller {
public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
        auto node = parent.lock();
        if (!node || !tf || !costmap) {
            throw nav2_core::PlannerException("G1 controller requires a node, TF and local costmap");
        }
        clock_ = node->get_clock();
        tf_ = std::move(tf);
        costmap_ = std::move(costmap);
        auto read = [&](const std::string& key, double& value, bool allow_zero = false) {
            const auto parameter = name + "." + key;
            if (!node->has_parameter(parameter)) {
                node->declare_parameter<double>(parameter, value);
            }
            value = node->get_parameter(parameter).as_double();
            if (!std::isfinite(value) || value < 0.0 || (!allow_zero && value == 0.0)) {
                throw nav2_core::PlannerException("Invalid G1 controller parameter: " + parameter);
            }
        };
        read("cruise_speed", cfg_.cruise_speed);
        read("approach_speed", cfg_.approach_speed);
        read("lateral_speed", cfg_.lateral_speed);
        read("strafe_drift_speed", cfg_.strafe_drift_speed, true);
        read("max_yaw_rate", cfg_.max_yaw_rate);
        read("min_spin_rate", cfg_.min_spin_rate);
        read("lookahead", cfg_.lookahead);
        read("strafe_distance", cfg_.strafe_distance, true);
        read("lateral_gain", cfg_.lateral_gain);
        read("lateral_deadband", cfg_.lateral_deadband, true);
        read("yaw_gain", cfg_.yaw_gain);
        read("yaw_deadband", cfg_.yaw_deadband, true);
        read("filter_time", cfg_.filter_time, true);
        read("spin_enter", cfg_.spin_enter);
        read("spin_exit", cfg_.spin_exit);
        read("slowdown_distance", cfg_.slowdown_distance);
        read("collision_time", cfg_.collision_time);
        read("transform_tolerance", cfg_.transform_tolerance, true);
        if (cfg_.approach_speed > cfg_.cruise_speed || cfg_.lateral_speed > cfg_.cruise_speed ||
            cfg_.strafe_drift_speed > cfg_.lateral_speed || cfg_.min_spin_rate > cfg_.max_yaw_rate ||
            cfg_.yaw_deadband >= cfg_.spin_exit || cfg_.spin_exit >= cfg_.spin_enter ||
            cfg_.spin_enter >= M_PI_2) {
            throw nav2_core::PlannerException("Inconsistent G1 speed limits or angular thresholds");
        }
        speed_limit_ = cfg_.cruise_speed;
    }

    void activate() override { tracker_.reset(); }

    void deactivate() override {
        path_.clear();
        tracker_.reset();
    }

    void cleanup() override {
        path_.clear();
        tf_.reset();
        costmap_.reset();
        clock_.reset();
    }

    void setSpeedLimit(const double& value, const bool& percentage) override {
        if (value == nav2_costmap_2d::NO_SPEED_LIMIT) {
            speed_limit_ = cfg_.cruise_speed;
        } else if (std::isfinite(value) && value > 0.0) {
            speed_limit_ = percentage ? cfg_.cruise_speed * value / 100.0 : value;
        }
    }

    void setPlan(const nav_msgs::msg::Path& plan) override {
        if (plan.poses.empty() || plan.header.frame_id.empty()) {
            throw nav2_core::PlannerException("G1 received empty or unframed path");
        }
        const auto goal = planar(plan.poses.back().pose);
        // A periodic replan to the same destination must not restart the gait filters.
        if (path_.empty() || frame_ != plan.header.frame_id ||
            g1::distance(goal.position, goal_.position) > 0.05 ||
            std::abs(g1::wrap(goal.yaw - goal_.yaw)) > 0.05) {
            tracker_.reset();
        }
        path_.clear();
        frame_ = plan.header.frame_id;
        for (const auto& pose : plan.poses) {
            const auto& p = pose.pose.position;
            if ((!pose.header.frame_id.empty() && pose.header.frame_id != frame_) || !std::isfinite(p.x) ||
                !std::isfinite(p.y)) {
                throw nav2_core::PlannerException("G1 received inconsistent path coordinates");
            }
            path_.push_back({p.x, p.y});
        }
        goal_ = goal;
        cursor_ = 0;
    }

    TwistStamped computeVelocityCommands(
        const PoseStamped& pose, const geometry_msgs::msg::Twist&, nav2_core::GoalChecker* goal_checker) override {
        geometry_msgs::msg::Pose tolerance;
        geometry_msgs::msg::Twist velocity_tolerance;
        if (path_.empty() || !goal_checker || !goal_checker->getTolerances(tolerance, velocity_tolerance)) {
            throw nav2_core::PlannerException("G1 needs a path and goal tolerances");
        }
        const double xy = tolerance.position.x;
        const double yaw = std::abs(tf2::getYaw(tolerance.orientation));
        if (!std::isfinite(xy) || xy <= cfg_.lateral_deadband || !std::isfinite(yaw) || yaw <= 0.0) {
            throw nav2_core::PlannerException("Invalid G1 goal tolerances");
        }

        const auto now = clock_->now();
        const double dt = (now.nanoseconds() - last_time_ns_) * 1e-9;
        last_time_ns_ = now.nanoseconds();
        const auto robot = transform(pose, frame_);
        const auto target = g1::preview(path_, cursor_, robot.position, cfg_.lookahead);
        const auto cmd = tracker_.compute(cfg_, robot, target, goal_, xy, yaw, dt, speed_limit_.load());
        const auto local = transform(pose, costmap_->getGlobalFrameID());
        if (!g1::collisionFree(
                *costmap_->getCostmap(), costmap_->getRobotFootprint(), local, cmd, cfg_.collision_time)) {
            tracker_.reset();
            throw nav2_core::PlannerException("G1 projected footprint blocked or outside local costmap");
        }
        TwistStamped out;
        out.header.stamp = now;
        out.header.frame_id = costmap_->getBaseFrameID();
        out.twist.linear.x = cmd.vx;
        out.twist.linear.y = cmd.vy;
        out.twist.angular.z = cmd.wz;
        return out;
    }

private:
    static g1::Pose planar(const geometry_msgs::msg::Pose& pose) {
        const auto& p = pose.position;
        const double yaw = tf2::getYaw(pose.orientation);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw)) {
            throw nav2_core::PlannerException("Invalid G1 pose");
        }
        return {{p.x, p.y}, yaw};
    }

    g1::Pose transform(const PoseStamped& pose, const std::string& frame) const {
        if (pose.header.frame_id == frame) {
            return planar(pose.pose);
        }
        PoseStamped result;
        if (!nav2_util::transformPoseInTargetFrame(pose, result, *tf_, frame, cfg_.transform_tolerance)) {
            throw nav2_core::PlannerException("Cannot transform G1 pose to " + frame);
        }
        return planar(result.pose);
    }

    g1::Settings cfg_;
    g1::Tracker tracker_;
    g1::Pose goal_{};
    std::vector<g1::Point> path_;
    size_t cursor_ = 0;
    std::string frame_;
    int64_t last_time_ns_ = 0;
    std::atomic<double> speed_limit_{0.0};
    rclcpp::Clock::SharedPtr clock_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
};
}  // namespace humanoid

PLUGINLIB_EXPORT_CLASS(humanoid::G1OmniController, nav2_core::Controller)
