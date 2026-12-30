// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef TELEOP_HPP
#define TELEOP_HPP

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <string>

#include "storage.hpp"

namespace g1_web {
// All methods run on the ROS executor. Each press gets a new, short-lived lease.
// Only a fresh browser heartbeat publishes a nonzero velocity. Never replay it on a timer.
class Teleop {
public:
    using Twist = geometry_msgs::msg::Twist;
    using Clock = std::chrono::steady_clock;
    static constexpr const char* kTopic = "/g1_web/teleop_cmd_vel";

    Teleop(rclcpp::Node& node, Log& log) : log_(log) {
        pub_ = node.create_publisher<Twist>(kTopic, rclcpp::QoS(1).best_effort().durability_volatile());
    }

    bool Held() const { return !lease_.empty(); }
    bool Connected() const { return pub_->get_subscription_count() > 0; }

    void Halt(const std::string& reason) {
        if (!Held()) return;
        lease_.clear();
        pub_->publish(Twist{});
        if (moving_) log_.Write(peer_ + " 停止遥控 · " + reason);
        moving_ = false;
    }

    void Release(const Json& body) {
        // A late pointer-up from a previous press must not cancel a new press.
        if (!body.contains("lease") || body.at("lease") == lease_) Halt("操作员停止");
    }

    void Check(bool ready) {
        if (!ready) Halt("遥控条件失效");
        if (Clock::now() >= deadline_) Halt("指令超时");
    }

    void Arm(const Json& body) {
        if (Held()) throw Invalid("已有遥控操作，请先松开方向键");
        const std::string direction = body.at("direction");
        const auto& speed = body.at("speed");
        if (!speed.contains("linear") || !speed.contains("angular") ||
            !speed.at("linear").is_number() || !speed.at("angular").is_number())
            throw Invalid("遥控速度参数无效，请刷新页面");
        const double v = speed.at("linear"), w = speed.at("angular");
        if (!std::isfinite(v) || v < 0.1 || v > 0.7) throw Invalid("线速度范围为 0.10–0.70 m/s");
        // The bridge raises smaller nonzero turns to 0.30 rad/s.
        if (!std::isfinite(w) || w < 0.3 || w > 1.0) throw Invalid("角速度范围为 0.30–1.00 rad/s");
        command_ = Twist{};
        if (direction == "forward") command_.linear.x = v;
        else if (direction == "back") command_.linear.x = -v;
        else if (direction == "left") command_.linear.y = v;
        else if (direction == "right") command_.linear.y = -v;
        else if (direction == "turnLeft") command_.angular.z = w;
        else if (direction == "turnRight") command_.angular.z = -w;
        else throw Invalid("无效的遥控方向");
        peer_ = body.at("peer");
        description_ = direction + " " + (command_.angular.z ? Json(w).dump() + " rad/s" : Json(v).dump() + " m/s");
        lease_ = body.at("lease");
        deadline_ = Clock::now() + kTimeout;
    }

    void Drive(const Json& body) {
        if (!Held() || body.at("lease") != lease_ || body.at("peer") != peer_ || Clock::now() >= deadline_)
            throw Invalid("遥控已停止，请松开后重新按住");
        deadline_ = Clock::now() + kTimeout;
        pub_->publish(command_);
        if (!moving_) log_.Write(peer_ + " 开始遥控 " + description_);
        moving_ = true;
    }

private:
    static constexpr std::chrono::milliseconds kTimeout{250};
    Log& log_;
    rclcpp::Publisher<Twist>::SharedPtr pub_;
    Clock::time_point deadline_{};
    Twist command_;
    std::string lease_, peer_, description_;
    bool moving_ = false;
};
}  // namespace g1_web
#endif
