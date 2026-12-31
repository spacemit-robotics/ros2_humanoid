// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rtabmap_msgs/msg/info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <future>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "console.hpp"
#include "g1_localization_match.hpp"
#include "teleop.hpp"

namespace g1_web {
namespace {
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;
using Steady = std::chrono::steady_clock;
using Time = Steady::time_point;
using GridMsg = nav_msgs::msg::OccupancyGrid;
using UpdateMsg = map_msgs::msg::OccupancyGridUpdate;
using Cloud = sensor_msgs::msg::PointCloud2;
using Polygon = geometry_msgs::msg::PolygonStamped;
using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;
using Info = rtabmap_msgs::msg::Info;
using Action = nav2_msgs::action::NavigateToPose;
using Handle = rclcpp_action::ClientGoalHandle<Action>;
using Status = action_msgs::msg::GoalStatusArray;
using Parameters = rcl_interfaces::srv::GetParameters;

double Round(double number) {
    return std::round(number * 1000) / 1000;
}

template <class Q>
double Yaw(const Q& q) {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

struct Raster {
    Grid grid;
    Time received{}, rendered{};
    bool dirty = false;

    void Full(const GridMsg& msg) {
        const auto& info = msg.info;
        const auto& pose = info.origin;
        Grid next{info.width, info.height, info.resolution, pose.position.x, pose.position.y,
            Yaw(pose.orientation), msg.header.frame_id, {}};
        if (!next.ValidSize() || msg.data.size() != size_t(next.width) * next.height) return;
        received = Steady::now();
        if (grid.width == next.width && grid.height == next.height && grid.x == next.x && grid.y == next.y &&
            grid.yaw == next.yaw && grid.resolution == next.resolution && grid.frame == next.frame &&
            grid.cells == msg.data)
            return;
        next.cells = msg.data;
        grid = std::move(next);
        dirty = true;
    }

    void Patch(const UpdateMsg& patch) {
        if (patch.header.frame_id != grid.frame || patch.x < 0 || patch.y < 0 ||
            size_t(patch.x) + patch.width > grid.width || size_t(patch.y) + patch.height > grid.height ||
            patch.data.size() != size_t(patch.width) * patch.height)
            return;
        received = Steady::now();
        for (uint32_t row = 0; row < patch.height; ++row) {
            auto dest = grid.cells.begin() + (patch.y + row) * grid.width + patch.x;
            auto src = patch.data.begin() + row * patch.width;
            if (std::equal(src, src + patch.width, dest)) continue;
            std::copy_n(src, patch.width, dest);
            dirty = true;
        }
    }
};

class Navigation : public rclcpp::Node {
public:
    explicit Navigation(Console& console)
        : Node("g1_navigation_web"), console_(console), teleop_(*this, console.log),
            tf_(get_clock()), listener_(tf_, this, false) {
        action_ = rclcpp_action::create_client<Action>(this, "/navigate_to_pose");
        controller_params_ = create_client<Parameters>("/controller_server/get_parameters");
        // Wait for RTAB-Map in the HTTP worker. The ROS executor must keep processing the response and TF.
        using Backup = std_srvs::srv::Empty;
        auto client = create_client<Backup>("/rtabmap/backup");
        console_.backup = [client] {
            if (!client->service_is_ready()) throw Invalid("RTAB-Map 备份服务尚未就绪");
            auto result = client->async_send_request(std::make_shared<Backup::Request>());
            if (result.wait_for(90s) != std::future_status::ready) {
                client->remove_pending_request(result);
                throw Invalid("保存超时，请检查 RTAB-Map 日志和地图列表");
            }
            result.get();
        };
        initial_ = create_publisher<PoseMsg>("/initialpose", 1);
        auto retained = rclcpp::QoS(1).transient_local().reliable();
        auto latest = rclcpp::QoS(1).best_effort();
        Listen<GridMsg>("/map", retained, [this](const GridMsg& msg) {
            if (msg.header.frame_id == "map") rasters_["map"].Full(msg);
        });
        for (std::string name : {"global", "local"}) {
            auto topic = "/" + name + "_costmap/costmap";
            Listen<GridMsg>(topic, retained, [this, name](const GridMsg& msg) {
                if (msg.header.frame_id == "odom" || msg.header.frame_id == "map") rasters_[name].Full(msg);
            });
            Listen<UpdateMsg>(topic + "_updates", rclcpp::QoS(20),
                [this, name](const UpdateMsg& msg) { rasters_[name].Patch(msg); });
        }
        Listen<Cloud>("/camera/obstacles", latest, [this](Cloud::ConstSharedPtr cloud) {
            // The camera can lead the latest LIO transform. Keep a short, bounded history.
            if (clouds_.size() >= 6) clouds_.pop_front();
            clouds_.push_back(std::move(cloud));
        });
        Listen<nav_msgs::msg::Path>("/plan", latest, [this](const nav_msgs::msg::Path& msg) {
            if (msg.header.frame_id != "map") return;
            Json points = Json::array();
            size_t step = (msg.poses.size() + 511) / 512;
            for (size_t i = 0; i < msg.poses.size(); i += step) {
                auto& p = msg.poses[i].pose.position;
                points.push_back({Round(p.x), Round(p.y)});
            }
            if (step > 1) {
                auto& p = msg.poses.back().pose.position;
                points.push_back({Round(p.x), Round(p.y)});
            }
            plan_seen_ = Steady::now();
            console_.Publish("path", {Json::object(), points.empty() ? "" : points.dump()});
        });
        Listen<Polygon>("/local_costmap/published_footprint", latest, [this](const Polygon& msg) {
            if (msg.header.frame_id != "odom" && msg.header.frame_id != "map") return;
            if (msg.polygon.points.size() < 3 || msg.polygon.points.size() > 128) return;
            Json polygon = Json::array();
            for (auto& p : msg.polygon.points) polygon.push_back({Round(p.x), Round(p.y)});
            footprint_ = {{"points", polygon}, {"frame", msg.header.frame_id}};
            footprint_seen_ = Steady::now();
        });
        Listen<std_msgs::msg::String>(
            "/g1_cmd_vel_bridge/status", latest, [this](const std_msgs::msg::String& msg) {
                bridge_seen_ = Steady::now();
                bridge_ready_ = msg.data.find("blocked=false") != std::string::npos &&
                    msg.data.find("online=true") != std::string::npos;
                bridge_ = msg.data.substr(0, msg.data.find(' '));
                bridge_free_ = msg.data.find(" owner= ") != std::string::npos;
                forwarding_ = msg.data.find(" forwarding=true") != std::string::npos;
                if (!bridge_ready_ || bridge_ != "state=RL" || (!bridge_free_ && !forwarding_))
                    teleop_.Halt("速度桥受限");
            });
        Listen<Info>("/info", latest, [this](const Info& msg) {
            info_seen_ = Steady::now();
            if (g1_localization::Matched(msg, initial_stamp_)) match_seen_ = info_seen_;
        });
        Listen<PoseMsg>("/localization_pose", latest, [this](const PoseMsg& msg) {
            if (g1_localization::Matched(msg, initial_stamp_)) match_seen_ = Steady::now();
        });
        Listen<PoseMsg>("/initialpose", 1, [this](const PoseMsg& msg) {
            if (msg.header.frame_id != "map" && !msg.header.frame_id.empty()) return;
            auto stamp = g1_localization::Stamp(msg.header.stamp);
            if (stamp && stamp == initial_stamp_) return;  // Already reset by this console.
            initial_stamp_ = stamp ? stamp : now().nanoseconds();
            match_seen_ = {};
        });
        Listen<std_msgs::msg::String>(
            "/g1/localization/status", latest, [this](const std_msgs::msg::String& msg) {
                static const std::map<std::string, std::string> labels{{"waiting", "等待参数服务"},
                    {"sift", "SIFT"}, {"orb", "GFTT + ORB"}, {"to_sift", "切换至 SIFT"},
                    {"to_orb", "切换至 GFTT + ORB"}, {"error", "参数确认失败，将重试"}};
                const auto it = labels.find(msg.data);
                if (it == labels.end()) return;
                algorithm_seen_ = Steady::now();
                if (algorithm_ == msg.data) return;
                algorithm_ = msg.data;
                console_.log.Write("RTAB-Map 定位算法 · " + it->second, algorithm_ == "error" ? "WARN" : "INFO");
            });
        Listen<rcl_interfaces::msg::Log>(
            "/rosout", rclcpp::QoS(20).best_effort(), [this](const rcl_interfaces::msg::Log& msg) {
                using Event = rcl_interfaces::msg::Log;
                static const std::unordered_set<std::string> sources{"rtabmap", "g1_localization",
                    "g1_nav2_startup", "lifecycle_manager_navigation", "g1_rgbd_obstacles",
                    "g1_cmd_vel_bridge", "fastlio_odom_converter_node", "controller_server", "planner_server",
                    "bt_navigator", "behavior_server", "local_costmap.local_costmap",
                    "global_costmap.global_costmap", "velocity_smoother"};
                if (msg.level < Event::WARN || !sources.count(msg.name)) return;
                auto& last = warning_seen_[msg.name];
                if (Steady::now() - last < 5s && msg.level < Event::ERROR) return;
                last = Steady::now();
                auto text = msg.msg.substr(0, 512);
                if (text.find("token") != std::string::npos) text = "连接凭据错误，详情见节点日志";
                console_.log.Write(msg.name + " · " + text, msg.level >= Event::ERROR ? "ERROR" : "WARN");
            });
        Listen<Status>("/navigate_to_pose/_action/status", retained, [this](const Status& msg) {
            busy_ = std::any_of(msg.status_list.begin(), msg.status_list.end(),
                [](const auto& item) { return item.status >= 1 && item.status <= 3; });
        });
        timer_ = create_wall_timer(50ms, [this] {
            try {
                teleop_.Check(can_drive_);
                if (++tick_ % 4 == 0) Update();
                console_.Process([this](const auto& op, const auto& body, Grid* snapshot) {
                    Execute(op, body, snapshot);
                });
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
            }
        });
    }

private:
    template <class Message, class Callback>
    void Listen(const std::string& topic, const rclcpp::QoS& qos, Callback callback) {
        subscriptions_.push_back(create_subscription<Message>(topic, qos, std::move(callback)));
    }

    Json Transform(const std::string& frame) {
        try {
            auto tf = tf_.lookupTransform("map", frame, tf2::TimePointZero);
            double age = (now() - rclcpp::Time(tf.header.stamp)).seconds();
            if (age < -1 || age > 1.5) return nullptr;
            auto& t = tf.transform;
            return {Round(t.translation.x), Round(t.translation.y), Round(Yaw(t.rotation))};
        } catch (const tf2::TransformException&) {
            return nullptr;
        }
    }

    // Use all three camera axes at the acquisition timestamp before projecting onto XY.
    // Quantize relative to the sensor in odom, so a localization correction moves the entire layer.
    bool Project(const Cloud& msg) {
        double age = (now() - rclcpp::Time(msg.header.stamp)).seconds();
        if (age < -0.5 || age > 1.0) return false;
        if (!msg.width || !msg.height) {
            console_.Publish("cloud", {});
            cloud_seen_ = Steady::now();
            return true;
        }
        if (msg.is_bigendian || msg.point_step < 12 || uint64_t(msg.point_step) * msg.width > msg.row_step ||
            uint64_t(msg.row_step) * msg.height > msg.data.size())
            return false;
        int fields[3] = {-1, -1, -1};
        for (const auto& field : msg.fields) {
            if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.offset > msg.point_step - 4)
                continue;
            if (field.name == "x") fields[0] = field.offset;
            if (field.name == "y") fields[1] = field.offset;
            if (field.name == "z") fields[2] = field.offset;
        }
        if (fields[0] < 0 || fields[1] < 0 || fields[2] < 0) return false;
        geometry_msgs::msg::TransformStamped frame;
        try {
            const auto stamp = tf2_ros::fromRclcpp(rclcpp::Time(msg.header.stamp));
            frame = tf_.lookupTransform("odom", msg.header.frame_id, stamp);
        } catch (const tf2::TransformException&) {
            return false;  // Never draw an untransformed point cloud.
        }
        const auto& q = frame.transform.rotation;
        const auto& t = frame.transform.translation;
        tf2::Matrix3x3 rotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
        std::unordered_set<uint32_t> seen;
        std::vector<uint32_t> points;
        size_t count = size_t(msg.width) * msg.height;
        for (size_t i = 0; i < count; i += (count + 15999) / 16000) {
            auto ptr = msg.data.data() + (i / msg.width) * msg.row_step + (i % msg.width) * msg.point_step;
            float xyz[3];
            for (int j = 0; j < 3; ++j) std::memcpy(&xyz[j], ptr + fields[j], sizeof(float));
            auto p = rotation * tf2::Vector3(xyz[0], xyz[1], xyz[2]);
            if (!(p.z() + t.z >= 0.12 && p.z() + t.z <= 2 && p.length2() < 36)) continue;
            uint32_t x = uint16_t(std::lround(p.x() * 25));
            uint32_t y = uint16_t(std::lround(p.y() * 25));
            uint32_t packed = x | (y << 16);
            if (seen.insert(packed).second) points.push_back(packed);
        }
        std::string bytes;
        size_t keep = std::min<size_t>(1200, points.size());
        for (size_t i = 0; i < keep; ++i) {
            auto value = points[i * points.size() / keep];
            for (int shift = 0; shift < 32; shift += 8) bytes.push_back(char(value >> shift));
        }
        cloud_seen_ = Steady::now();
        console_.Publish("cloud",
            {{{"x", Round(t.x)}, {"y", Round(t.y)}, {"res", 0.04}, {"count", keep}, {"frame", "odom"}},
                std::move(bytes)});
        return true;
    }

    void CheckController(bool nav, Time time) {
        if (!nav || time - controller_seen_ > 5s) active_controller_.clear();
        if (time < next_check_) return;
        next_check_ = time + 2s;
        // Only one outstanding request. Never block TF, control or cancellation callbacks.
        controller_params_->prune_pending_requests();
        if (!nav || !controller_params_->service_is_ready()) return;
        auto request = std::make_shared<Parameters::Request>();
        request->names = {"FollowPath.plugin"};
        controller_params_->async_send_request(request, [this](rclcpp::Client<Parameters>::SharedFuture result) {
            const auto reply = result.get();
            if (reply->values.size() != 1) return;
            const auto& plugin = reply->values.front().string_value;
            std::string active = "other";
            if (plugin == "humanoid::G1OmniController")
                active = "omni";
            else if (plugin == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")
                active = "rpp";
            if (active_controller_ != active) {
                const bool matches = console_.ControllerReady(active);
                console_.log.Write("Nav2 FollowPath " + plugin + (matches ? "" : " · 与所选控制器不符"),
                    matches ? "INFO" : "ERROR");
            }
            active_controller_ = active;
            controller_seen_ = Steady::now();
        });
    }

    void Update() {
        auto time = Steady::now();
        for (auto it = clouds_.rbegin(); it != clouds_.rend(); ++it) {
            if (Project(**it)) {
                clouds_.erase(clouds_.begin(), it.base());
                break;
            }
        }
        if (cloud_seen_ != Time{} && time - cloud_seen_ > 1500ms) {
            console_.Publish("cloud", {});
            cloud_seen_ = {};
        }
        if (plan_seen_ != Time{} && time - plan_seen_ > 4s) {
            console_.Publish("path", {});
            plan_seen_ = {};
        }
        if (tick_ % 20 == 4 || (!map_source_ && rasters_["map"].grid.width)) {
            map_source_ = count_publishers("/map") > 0;
            stack_present_ = map_source_ || count_publishers("/odom") ||
                count_publishers("/g1_cmd_vel_bridge/status") || count_publishers("/local_costmap/costmap") ||
                count_publishers("/info");
            if (!map_source_) {
                match_seen_ = {};
                initial_stamp_ = 0;
            }
        }
        for (auto& [name, raster] : rasters_) {
            if (name == "map" ? !map_source_
                                : (time - raster.received > 3s &&
                                    (name == "local" || !count_publishers("/global_costmap/costmap")))) {
                if (raster.grid.width) {
                    console_.Publish(name, {});
                    raster = {};
                }
            } else if (raster.dirty && time - raster.rendered >= (name == "local" ? 200ms : 500ms)) {
                console_.Publish(name, raster.grid.Render(name));
                raster.dirty = false;
                raster.rendered = time;
            }
        }
        auto robot = Transform("base_footprint");
        auto odom = Transform("odom");
        bool live = map_source_ && rasters_["map"].grid.width;
        bool nav = action_->action_server_is_ready();
        CheckController(nav, time);
        const bool controller_ready = console_.ControllerReady(active_controller_);
        bool bridge = time - bridge_seen_ < 1500ms;
        bool info = time - info_seen_ < 3s;
        bool matched = match_seen_ != Time{} && time - match_seen_ < g1_localization::kMatchLifetime;
        bool tf = !robot.is_null() && !odom.is_null();
        const bool mapping = console_.Mapping();
        const bool manual = console_.Manual();
        if (time - algorithm_seen_ > 4s) algorithm_.clear();
        // In incremental SLAM the new graph defines map. There is no prior place to recognize.
        const bool tracking = live && tf && info;
        const bool localized = tracking && !mapping && matched;
        if (!nav) busy_ = false;
        if (!nav && owned_ && time - goal_sent_ > 5s) {
            Finish("lost", "Nav2 连接丢失，需现场确认机器人状态");
        }
        if (owned_ && !handle_ && time - goal_sent_ > 5s && !canceling_) {
            canceling_ = true;
            task_["state"] = "canceling";
            console_.log.Write("目标响应超时，收到回执后将自动取消", "WARN");
        }
        can_init_ = !mapping && live && !busy_ && !owned_;
        if (can_init_) {
            // The web and registration nodes only observe resets. Require a consumer as well.
            const auto endpoints = get_subscriptions_info_by_topic("/initialpose");
            can_init_ = std::any_of(endpoints.begin(), endpoints.end(), [this](const auto& endpoint) {
                return endpoint.node_name() != get_name() && endpoint.node_name() != "g1_localization";
            });
        }
        const bool cloud = time - cloud_seen_ < 1500ms;
        can_goal_ = !manual && controller_ready && (mapping ? tracking : localized) && nav && bridge && bridge_ready_ &&
            !busy_ && !owned_ && cloud && time - rasters_["local"].received < 2s;
        can_drive_ = manual && !nav && !busy_ && !owned_ && tracking && cloud && bridge_ready_ &&
            time - bridge_seen_ < 600ms && bridge_ == "state=RL" &&
            (bridge_free_ || (teleop_.Held() && forwarding_)) && teleop_.Connected() &&
            count_publishers(Teleop::kTopic) == 1 &&
            count_publishers("/g1_cmd_vel_bridge/status") == 1;
        teleop_.Check(can_drive_);
        Json status{{"robot", robot}, {"odom", odom}, {"nav", nav}, {"info", info}, {"matched", localized},
            {"tracking", tracking}, {"bridge", bridge ? bridge_ : ""}, {"allowed", bridge && bridge_ready_},
            {"cloud", cloud}, {"canInit", can_init_}, {"canGoal", can_goal_},
            {"canDrive", can_drive_}, {"controlling", teleop_.Held()}, {"forwarding", bridge && forwarding_},
            {"busy", busy_ || owned_}, {"owned", owned_}, {"retryCancel", time - cancel_sent_ >= 3s},
            {"task", task_}, {"external", stack_present_},
            {"localizationAlgorithm", mapping ? "" : algorithm_},
            {"activeController", active_controller_},
            {"footprint", time - footprint_seen_ < 1s ? footprint_ : Json(nullptr)}};
        if (localized != localized_) {
            localized_ = localized;
            console_.log.Write(
                localized ? "RTAB-Map 定位有效" : "定位失效，等待重新匹配", localized ? "INFO" : "WARN");
        }
        if (nav != nav_) {
            nav_ = nav;
            console_.log.Write(nav ? "Nav2 已连接" : "Nav2 已断开", nav ? "INFO" : "WARN");
        }
        console_.Update(std::move(status), live);
    }

    void Finish(const std::string& result, const std::string& message) {
        owned_ = canceling_ = false;
        handle_.reset();
        task_["state"] = result;
        console_.log.Write(message, result == "succeeded" || result == "canceled" ? "INFO" : "WARN");
    }

    void Cancel() {
        if (!owned_ || (canceling_ && Steady::now() - cancel_sent_ < 3s))
            throw Invalid("没有可取消的本机目标或已请求取消");
        cancel_sent_ = Steady::now();
        if (handle_) {
            action_->async_cancel_goal(handle_, [this, id = sequence_](auto response) {
                if (id != sequence_ || !owned_) return;
                if (response->goals_canceling.empty()) {
                    canceling_ = false;
                    task_["state"] = "running";
                    console_.log.Write("Nav2 未接受取消，请检查现场", "WARN");
                }
            });
        }
        canceling_ = true;
        task_["state"] = "canceling";
    }

    void Send(const geometry_msgs::msg::PoseStamped& pose, double yaw) {
        Action::Goal goal;
        goal.pose = pose;
        auto id = ++sequence_;
        rclcpp_action::Client<Action>::SendGoalOptions options;
        options.goal_response_callback = [this, id](Handle::SharedPtr handle) {
            if (id != sequence_ || !owned_) {
                if (handle) action_->async_cancel_goal(handle);
                return;
            }
            if (!handle) return Finish("rejected", "Nav2 拒绝目标");
            handle_ = handle;
            task_["state"] = "running";
            console_.log.Write("Nav2 已接收目标");
            if (canceling_) {
                canceling_ = false;
                Cancel();
            }
        };
        options.feedback_callback = [this, id](
                                        Handle::SharedPtr, std::shared_ptr<const Action::Feedback> feedback) {
            if (id != sequence_ || !owned_) return;
            task_["remaining"] = Round(feedback->distance_remaining);
            task_["eta"] = feedback->estimated_time_remaining.sec;
            task_["duration"] = feedback->navigation_time.sec;
            task_["recoveries"] = feedback->number_of_recoveries;
        };
        options.result_callback = [this, id](const Handle::WrappedResult& result) {
            if (id != sequence_ || !owned_) return;
            using Code = rclcpp_action::ResultCode;
            if (result.code == Code::SUCCEEDED)
                Finish("succeeded", "已到达目标");
            else if (result.code == Code::CANCELED)
                Finish("canceled", "已取消导航");
            else
                Finish("failed", "导航中止或失败");
        };
        action_->async_send_goal(goal, options);
        goal_sent_ = Steady::now();
        owned_ = true;
        task_ = {{"state", "pending"}, {"goal", {pose.pose.position.x, pose.pose.position.y, yaw}}};
    }

    void Execute(const std::string& op, const Json& body, Grid* snapshot) {
        if (op == "halt") return teleop_.Release(body);
        if (op == "cancel") return Cancel();
        if (op == "no_goal") teleop_.Halt("停止服务");
        if (busy_ || owned_) throw Invalid("已有导航任务，请先取消或等待结束");
        if (op == "no_goal") return;
        if (op == "idle") {
            if (stack_present_ || action_->action_server_is_ready() || count_publishers("/map") ||
                count_publishers("/odom") || count_publishers("/g1_cmd_vel_bridge/status"))
                throw Invalid("检测到已有导航节点，请勿重复启动或切换地图");
            return;
        }
        Update();
        if (op == "arm" || op == "drive") {
            if (!can_drive_) throw Invalid("遥控未就绪，请检查建图、点云和速度桥控制权");
            if (op == "arm") return teleop_.Arm(body);
            return teleop_.Drive(body);
        }
        if (op == "save") {
            if (teleop_.Held() || (console_.Manual() && forwarding_))
                throw Invalid("请先停止遥控并确认机器人停稳");
            if (!snapshot || !console_.Mapping() || !map_source_ || !rasters_["map"].grid.width ||
                Steady::now() - info_seen_ > 3s) throw Invalid("请等待建图数据就绪");
            *snapshot = rasters_["map"].grid;
            return;
        }
        double x = body.at("x"), y = body.at("y"), yaw = body.at("yaw");
        if (!std::isfinite(yaw) || std::abs(yaw) > 3.141593 || !rasters_["map"].grid.Free(x, y))
            throw Invalid("请在实时地图的空闲区域内选择位置，朝向需在 ±180° 内");
        geometry_msgs::msg::PoseStamped target;
        target.header.frame_id = "map";
        target.header.stamp = now();
        target.pose.position.x = x;
        target.pose.position.y = y;
        target.pose.orientation.z = std::sin(yaw * 0.5);
        target.pose.orientation.w = std::cos(yaw * 0.5);
        if (op == "initial") {
            if (!can_init_) throw Invalid("请先连接 RTAB-Map 并等待实时地图");
            PoseMsg estimate;
            estimate.header = target.header;
            estimate.pose.pose = target.pose;
            estimate.pose.covariance[0] = estimate.pose.covariance[7] = 0.25;
            estimate.pose.covariance[35] = 0.06854;
            initial_->publish(estimate);
            initial_stamp_ = g1_localization::Stamp(estimate.header.stamp);
            match_seen_ = {};
        } else {
            if (!console_.ControllerReady(active_controller_)) throw Invalid("导航控制器未确认或与所选配置不符");
            if (!can_goal_) throw Invalid("定位、点云、代价地图、Nav2 或速度桥未就绪");
            Send(target, yaw);
        }
        console_.log.Write((op == "initial" ? "初始化定位 " : "提交导航目标 ") +
            Json::array({Round(x), Round(y), Round(yaw)}).dump());
    }

    Console& console_;
    Teleop teleop_;
    tf2_ros::Buffer tf_;
    tf2_ros::TransformListener listener_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    rclcpp::Publisher<PoseMsg>::SharedPtr initial_;
    rclcpp_action::Client<Action>::SharedPtr action_;
    rclcpp::Client<Parameters>::SharedPtr controller_params_;
    Time controller_seen_{}, next_check_{};
    std::string active_controller_;
    std::string algorithm_;
    Time algorithm_seen_{};
    int64_t initial_stamp_ = 0;
    rclcpp::TimerBase::SharedPtr timer_;
    Handle::SharedPtr handle_;
    std::map<std::string, Raster> rasters_;
    std::deque<Cloud::ConstSharedPtr> clouds_;
    std::map<std::string, Time> warning_seen_;
    Time cloud_seen_, info_seen_, match_seen_, plan_seen_, footprint_seen_, bridge_seen_, goal_sent_, cancel_sent_;
    bool map_source_ = false, stack_present_ = false, bridge_ready_ = false, localized_ = false, nav_ = false;
    bool busy_ = false, owned_ = false, canceling_ = false, can_init_ = false, can_goal_ = false;
    bool can_drive_ = false, bridge_free_ = false, forwarding_ = false;
    uint64_t tick_ = 0, sequence_ = 0;
    Json footprint_, task_ = {{"state", "idle"}};
    std::string bridge_;
};
}  // namespace
}  // namespace g1_web

int main(int argc, char** argv) {
    namespace fs = std::filesystem;
    using g1_web::Console;
    using g1_web::Http;
    using g1_web::Navigation;
    rclcpp::init(argc, argv);
    try {
        fs::path root = fs::path(std::getenv("HOME")) / ".ros/g1_web";
        fs::path assets = fs::canonical("/proc/self/exe").parent_path().parent_path().parent_path() /
            "share/humanoid/web/g1/static";
        if (auto dir = std::getenv("G1_WEB_STATIC")) assets = dir;
        int port = 38761;
        if (auto value = std::getenv("G1_WEB_PORT")) port = std::stoi(value);
        if (port < 1024 || port > 65535) throw std::runtime_error("Invalid port");
        Console console(root, assets, std::getenv("G1_WEB_MANAGED") != nullptr);
        auto navigation = std::make_shared<Navigation>(console);
        Http http(port, [&](const auto& request) { return console.Handle(request); });
        console.log.Write("G1 Web 监听 0.0.0.0:" + std::to_string(port));
        rclcpp::spin(navigation);
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
