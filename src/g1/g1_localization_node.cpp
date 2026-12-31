// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "g1_localization_match.hpp"

namespace g1_localization {
namespace {
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;
using Clock = std::chrono::steady_clock;
using Get = rcl_interfaces::srv::GetParameters;
using Set = rcl_interfaces::srv::SetParametersAtomically;
using Update = std_srvs::srv::Empty;
using Status = std_msgs::msg::String;

struct Setting {
    const char* name;
    const char* sift;
    const char* normal;
};

// RTAB-Map declares its core parameters as strings. Leave Kp/DetectorStrategy
// alone: only visual registration should change, never the map vocabulary.
constexpr std::array<Setting, 3> kSettings{{
    {"RGBD/LoopClosureReextractFeatures", "true", "false"},
    {"Vis/FeatureType", "1", "8"},
    {"SIFT/ContrastThreshold", "0.006", "0.04"},
}};

class Localization : public rclcpp::Node {
public:
    Localization() : Node("g1_localization") {
        loss_timeout_ = std::chrono::seconds(declare_parameter<int>("loss_timeout_s", kMatchLifetime.count()));
        if (loss_timeout_ <= 0s) throw std::invalid_argument("loss_timeout_s must be positive");
        get_ = create_client<Get>("rtabmap/get_parameters");
        set_ = create_client<Set>("rtabmap/set_parameters_atomically");
        update_ = create_client<Update>("rtabmap/update_parameters");
        status_ = create_publisher<Status>("g1/localization/status", 1);
        auto latest = rclcpp::QoS(1).best_effort();
        info_ = create_subscription<Info>("info", latest, [this](const Info& msg) {
            if (Matched(msg, since_)) Confirm();
        });
        pose_ = create_subscription<Pose>("localization_pose", latest, [this](const Pose& msg) {
            if (Matched(msg, since_)) Confirm();
        });
        initial_ = create_subscription<Pose>("initialpose", 1, [this](const Pose& msg) {
            if (msg.header.frame_id != "map" && !msg.header.frame_id.empty()) return;
            auto stamp = Stamp(msg.header.stamp);
            Reset(stamp ? stamp : now().nanoseconds(), "initial pose");
        });
        timer_ = create_wall_timer(100ms, [this] { Tick(); });
    }

private:
    void Publish(const std::string& state) {
        auto time = Clock::now();
        if (state == state_ && time < next_status_) return;
        if (state != state_) RCLCPP_INFO(get_logger(), "Localization registration: %s", state.c_str());
        state_ = state;
        Status msg;
        msg.data = state;
        status_->publish(msg);
        next_status_ = time + 1s;
    }

    void Confirm() {
        if (await_sift_) return;
        last_match_ = Clock::now();
        if (!want_sift_) return;
        want_sift_ = false;
        next_read_ = {};
        Publish("to_orb");
    }

    void Reset(int64_t stamp, const char* reason) {
        RCLCPP_INFO(get_logger(), "Requesting SIFT: %s", reason);
        since_ = stamp;
        // Do not let delayed frames or an outstanding ORB write undo this request.
        await_sift_ = true;
        want_sift_ = true;
        next_read_ = {};
        Publish("to_sift");
    }

    void Fail(const std::string& reason) {
        if (state_ != "error") RCLCPP_WARN(get_logger(), "Registration change failed: %s", reason.c_str());
        pending_ = false;
        next_read_ = Clock::now() + 2s;
        Publish("error");
    }

    // A ROS parameter read can already reflect a write even when the event has
    // not reached RTAB-Map's core. Explicitly apply it before reporting success.
    void Apply() {
        if (!update_->service_is_ready()) return Fail("RTAB-Map update_parameters unavailable");
        deadline_ = Clock::now() + 5s;
        update_->async_send_request(
            std::make_shared<Update::Request>(), [this](rclcpp::Client<Update>::SharedFuture response) {
                response.get();
                apply_needed_ = false;
                pending_ = false;
                next_read_ = Clock::now() + 200ms;
            });
    }

    void Check(const Get::Response& reply) {
        first_read_ = false;
        const auto& values = reply.values;
        if (values.size() != kSettings.size() + 1 || values.back().string_value != "false")
            return Fail("expected RTAB-Map localization mode");
        auto request = std::make_shared<Set::Request>();
        bool same = true;
        for (size_t i = 0; i < kSettings.size(); ++i) {
            const auto& setting = kSettings[i];
            if (values[i].type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING)
                return Fail(std::string("missing string parameter ") + setting.name);
            std::string target = want_sift_ ? setting.sift : setting.normal;
            if (values[i].string_value != target) same = false;
            request->parameters.push_back(rclcpp::Parameter(setting.name, target).to_parameter_msg());
        }
        if (same) {
            if (apply_needed_) return Apply();
            pending_ = false;
            await_sift_ = false;
            next_read_ = Clock::now() + 5s;
            Publish(want_sift_ ? "sift" : "orb");
            return;
        }
        Publish(want_sift_ ? "to_sift" : "to_orb");
        // A timed-out write may still have taken effect. Keep this set until
        // update_parameters has replied and then read back the current target.
        apply_needed_ = true;
        deadline_ = Clock::now() + 5s;
        set_->async_send_request(request, [this](rclcpp::Client<Set>::SharedFuture response) {
            const auto result = response.get()->result;
            if (!result.successful) return Fail(result.reason);
            Apply();
        });
    }

    void Tick() {
        auto time = Clock::now();
        if (!want_sift_ && time - last_match_ >= loss_timeout_) Reset(now().nanoseconds(), "localization timeout");
        Publish(state_);
        if (pending_) {
            if (time < deadline_) return;
            get_->prune_pending_requests();
            set_->prune_pending_requests();
            update_->prune_pending_requests();
            return Fail("RTAB-Map parameter service timeout");
        }
        if (time < next_read_) return;
        if (!get_->service_is_ready() || !set_->service_is_ready()) {
            if (!want_sift_) Reset(now().nanoseconds(), "RTAB-Map disconnected");
            next_read_ = time + 500ms;
            Publish("waiting");
            return;
        }
        auto request = std::make_shared<Get::Request>();
        for (const auto& setting : kSettings) request->names.emplace_back(setting.name);
        request->names.emplace_back("Mem/IncrementalMemory");
        pending_ = true;
        // RTAB-Map advertises parameter services before it finishes loading the database.
        deadline_ = time + (first_read_ ? 60s : 5s);
        get_->async_send_request(
            request, [this](rclcpp::Client<Get>::SharedFuture response) { Check(*response.get()); });
    }

    rclcpp::Client<Get>::SharedPtr get_;
    rclcpp::Client<Set>::SharedPtr set_;
    rclcpp::Client<Update>::SharedPtr update_;
    rclcpp::Publisher<Status>::SharedPtr status_;
    rclcpp::Subscription<Info>::SharedPtr info_;
    rclcpp::Subscription<Pose>::SharedPtr pose_, initial_;
    rclcpp::TimerBase::SharedPtr timer_;
    Clock::time_point last_match_{}, next_read_{}, deadline_{}, next_status_{};
    std::chrono::seconds loss_timeout_{};
    int64_t since_ = 0;
    bool first_read_ = true;
    bool want_sift_ = true, await_sift_ = false, pending_ = false, apply_needed_ = false;
    std::string state_ = "waiting";
};
}  // namespace
}  // namespace g1_localization

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<g1_localization::Localization>());
    rclcpp::shutdown();
    return 0;
}
