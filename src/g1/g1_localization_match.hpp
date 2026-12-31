// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef G1_LOCALIZATION_MATCH_HPP
#define G1_LOCALIZATION_MATCH_HPP

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rtabmap_msgs/msg/info.hpp>

#include <chrono>
#include <cstdint>

namespace g1_localization {
using Info = rtabmap_msgs::msg::Info;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
inline constexpr std::chrono::seconds kMatchLifetime{30};

inline int64_t Stamp(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

// A candidate in the odometry cache can still be rejected by RTAB-Map.
inline bool Matched(const Info& msg, int64_t since) {
    return Stamp(msg.header.stamp) >= since &&
        (msg.loop_closure_id > 0 || msg.proximity_detection_id > 0 || msg.landmark_id > 0);
}

inline bool Matched(const Pose& msg, int64_t since) {
    if (msg.header.frame_id != "map" || Stamp(msg.header.stamp) < since) return false;
    for (int index : {0, 7, 35}) {
        double variance = msg.pose.covariance[index];
        if (!(variance >= 0.0 && variance < 1.0)) return false;
    }
    return true;
}
}  // namespace g1_localization
#endif  // G1_LOCALIZATION_MATCH_HPP
