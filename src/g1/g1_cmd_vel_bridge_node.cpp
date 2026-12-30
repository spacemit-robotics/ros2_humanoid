/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file g1_cmd_vel_bridge_node.cpp
 * @brief Forward ROS velocities through the same operator client as hmi_tui.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "operator_client.h"
#include "operator_client_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace {
using Clock = std::chrono::steady_clock;

bool Ready(const operator_service::Status& status) {
    return status.online && status.hmi_connected && status.state == "RL" && !status.trajectory_enabled &&
        !status.fault.active && !status.fault.latched && !status.motion_rearm_required;
}

class G1CmdVelBridge : public rclcpp::Node {
public:
    G1CmdVelBridge() : Node("g1_cmd_vel_bridge") {
        const auto topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        min_angular_velocity_ = declare_parameter<double>("min_angular_velocity", 0.3);
        min_in_place_angular_velocity_ = declare_parameter<double>("min_in_place_angular_velocity", 0.0);
        timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.2);
        release_timeout_s_ = declare_parameter<double>("control_release_timeout_s", 5.0);
        const auto rate = declare_parameter<double>("publish_rate_hz", 10.0);
        const auto ttl = declare_parameter<int64_t>("velocity_ttl_ms", 300);
        const auto socket_timeout = declare_parameter<int64_t>("socket_timeout_ms", 300);
        if (!std::isfinite(min_angular_velocity_) || min_angular_velocity_ < 0.0) {
            throw std::invalid_argument("min_angular_velocity must be finite and nonnegative");
        }
        if (!std::isfinite(min_in_place_angular_velocity_) || min_in_place_angular_velocity_ < 0.0) {
            throw std::invalid_argument("min_in_place_angular_velocity must be finite and nonnegative");
        }
        if (!std::isfinite(timeout_s_) || timeout_s_ <= 0.0 || !std::isfinite(rate) || rate < 1.0 || rate > 50.0 ||
            ttl < 50 || ttl > 1000 || 1000.0 / rate >= ttl || socket_timeout < 100 || socket_timeout > 10000) {
            throw std::invalid_argument("require finite cmd_vel_timeout_s > 0, publish_rate_hz in [1, 50], "
                                        "velocity_ttl_ms in [50, 1000] and greater than the send period, "
                                        "socket_timeout_ms in [100, 10000]");
        }
        if (!std::isfinite(release_timeout_s_) || release_timeout_s_ <= timeout_s_) {
            throw std::invalid_argument("control_release_timeout_s must be finite and greater than cmd_vel_timeout_s");
        }
        velocity_ttl_ms_ = static_cast<int>(ttl);
        socket_timeout_ms_ = static_cast<int>(socket_timeout);
        const auto config = humanoid_operator::ResolvePath(declare_parameter<std::string>("robot_config_path", ""));
        const auto connection = declare_parameter<std::string>("connection_file", "");
        if (!connection.empty()) {
            connection_file_ = humanoid_operator::ResolvePath(connection);
        } else if (!config.empty()) {
            connection_file_ = humanoid_operator::ConnectionFile(config, "");
        } else {
            connection_file_ = humanoid_operator::DefaultConnectionFile("g1");
        }

        // A best-effort reader accepts reliable and best-effort ROS publishers.
        // Keep only the latest volatile command, never a retained velocity.
        subscription_ =
            create_subscription<geometry_msgs::msg::Twist>(topic, rclcpp::QoS(1).best_effort().durability_volatile(),
                [this](geometry_msgs::msg::Twist::ConstSharedPtr message) { Receive(*message); });
        status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 1);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
            [this]() { Tick(); });
        RCLCPP_INFO(get_logger(), "cmd_vel=%s; operator connection=%s; waiting for RL and fresh commands",
            topic.c_str(), connection_file_.c_str());
    }

    ~G1CmdVelBridge() override { Idle(client_.LatestStatus()); }

private:
    bool Releasing(const operator_service::Status& status) const {
        // The last status can still show us as owner after a successful release.
        return release_pending_ || (status.owns_control && !lease_acquired_);
    }

    void ExpireInhibition(Clock::time_point now) {
        if (now - last_input_ > std::chrono::duration<double>(timeout_s_)) {
            inhibited_ = false;
        }
    }

    void Receive(const geometry_msgs::msg::Twist& message) {
        const auto now = Clock::now();
        ExpireInhibition(now);
        last_input_ = now;
        have_command_ = false;
        if (!std::isfinite(message.linear.x) || !std::isfinite(message.linear.y) ||
            !std::isfinite(message.angular.z)) {
            // Bad samples neither start nor clear a handover block.
            return;
        }
        const auto status = client_.LatestStatus();
        if (message.linear.x == 0 && message.linear.y == 0 && message.angular.z == 0) {
            inhibited_ = false;
            // A later sample in this timer period must not cancel the release.
            release_pending_ = lease_acquired_;
            return;
        }
        const auto access = client_.Navigation();
        if (access.inhibited || !Ready(status)) {
            // Drop ongoing commands across handover, even if the publisher keeps refreshing them.
            inhibited_ = true;
            return;
        }
        if (Releasing(status) || inhibited_ || !access.revision) return;
        target_ = {message.linear.x, message.linear.y, message.angular.z};
        // Apply the extra turn floor only to pure rotation, never to steering while walking.
        const double min_wz = target_.vx == 0.0 && target_.vy == 0.0
            ? std::max(min_angular_velocity_, min_in_place_angular_velocity_) : min_angular_velocity_;
        if (target_.wz != 0.0 && std::abs(target_.wz) < min_wz) {
            target_.wz = std::copysign(min_wz, target_.wz);
        }
        revision_ = access.revision;
        last_command_ = now;
        have_command_ = true;
    }

    bool Fresh() const {
        return have_command_ && std::chrono::duration<double>(Clock::now() - last_command_).count() <= timeout_s_;
    }

    bool WithinReleaseTimeout() const {
        return have_command_ &&
            std::chrono::duration<double>(Clock::now() - last_command_).count() <= release_timeout_s_;
    }

    void Idle(const operator_service::Status& status) {
        have_command_ = false;
        target_ = {};
        if (client_.Connected() && lease_acquired_) {
            if (Ready(status) && status.owns_control) {
                (void)client_.SetVelocity({}, velocity_ttl_ms_);
            }
            if (!client_.ReleaseControl().ok && status.owns_control) {
                release_pending_ = true;
                return;
            }
        }
        lease_acquired_ = false;
        release_pending_ = false;
    }

    void Tick() {
        auto status = client_.LatestStatus();
        const auto access = client_.Navigation();
        if (access.inhibited && have_command_) inhibited_ = true;
        ExpireInhibition(Clock::now());
        const bool blocked = !access.revision || !Ready(status) || inhibited_ || Releasing(status);
        std_msgs::msg::String report;
        report.data = "state=" + status.state + " online=" + (status.online ? "true" : "false") +
            " owner=" + status.owner +
            " blocked=" + (blocked ? "true" : "false") +
            " forwarding=" + (!blocked && status.owns_control && Fresh() ? "true" : "false");
        status_pub_->publish(report);

        if (!client_.Connected()) {
            Idle(status);
            const auto now = Clock::now();
            if (now < next_connect_) {
                return;
            }
            next_connect_ = now + std::chrono::seconds(1);
            try {
                auto connection = operator_service::Client::ReadNavigationConnectionFile(connection_file_);
                connection.timeout_ms = socket_timeout_ms_;
                std::string error;
                if (!client_.Connect(connection, &error)) throw std::runtime_error(error);
                RCLCPP_INFO(get_logger(), "Connected to G1 operator service; waiting for a new cmd_vel");
            } catch (const std::exception& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
            }
            return;
        }
        if (blocked || !WithinReleaseTimeout() || (!access.hold_idle && !Fresh())) {
            Idle(status);
            return;
        }
        const auto now = Clock::now();
        if (!status.owns_control) {
            if (!Fresh() && !lease_acquired_) {
                // Stale commands may retain our existing lease, but must never acquire one.
                Idle(status);
            } else if (!status.owner.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "cmd_vel ignored: control belongs to %s; release it in the owning client", status.owner.c_str());
                Idle(status);
            } else if (lease_acquired_) {
                // Acquire replies can arrive before the next asynchronous status event.
                if (now - last_renew_ >= std::chrono::milliseconds(250)) {
                    Idle(status);
                }
            } else {
                const auto reply = client_.AcquireNavigation(revision_);
                // Even a timed-out request may have acquired a lease. Release it on failure.
                lease_acquired_ = true;
                last_renew_ = Clock::now();
                if (!reply.ok) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 2000, "control acquisition rejected: %s", reply.message.c_str());
                    Idle(client_.LatestStatus());
                }
            }
            return;
        }
        if (now - last_renew_ >= std::chrono::milliseconds(250)) {
            const auto reply = client_.RenewControl();
            last_renew_ = Clock::now();
            if (!reply.ok) {
                Idle(client_.LatestStatus());
                return;
            }
        }
        // Recheck after synchronous RPCs, so a timeout or state change cannot replay a command.
        status = client_.LatestStatus();
        const auto latest = client_.Navigation();
        if (!latest.revision || !Ready(status) || !status.owns_control || !WithinReleaseTimeout() ||
            (!latest.hold_idle && !Fresh())) {
            Idle(status);
            return;
        }
        // Without a voice session, retain the configured grace period on input silence.
        const auto command = Fresh() ? target_ : operator_service::Velocity{};
        const auto reply = client_.SetVelocity(command, velocity_ttl_ms_);
        if (!reply.ok) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "velocity rejected: %s", reply.message.c_str());
            Idle(client_.LatestStatus());
        }
    }

    operator_service::Client client_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string connection_file_;
    operator_service::Velocity target_;
    bool inhibited_ = false;
    uint64_t revision_ = 0;
    Clock::time_point last_input_{};
    bool have_command_ = false;
    bool lease_acquired_ = false;
    bool release_pending_ = false;
    double timeout_s_ = 0.2;
    double min_angular_velocity_ = 0.3;
    double min_in_place_angular_velocity_ = 0.0;
    double release_timeout_s_ = 5.0;
    int velocity_ttl_ms_ = 300;
    int socket_timeout_ms_ = 300;
    Clock::time_point last_command_{};
    Clock::time_point last_renew_{};
    Clock::time_point next_connect_{};
};
} // namespace

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<G1CmdVelBridge>());
    } catch (const std::exception& error) {
        std::fprintf(stderr, "[g1_cmd_vel_bridge] %s\n", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
