// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef G1_OMNI_COLLISION_HPP
#define G1_OMNI_COLLISION_HPP

#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "g1_omni_tracking.hpp"

namespace humanoid::g1 {
// Sweep the padded convex footprint in the local costmap frame. Sample even
// pure yaw commands, limiting the fastest corner's travel to half a cell.
inline bool collisionFree(nav2_costmap_2d::Costmap2D& map, const std::vector<geometry_msgs::msg::Point>& footprint,
    Pose pose, const Command& cmd, double horizon) {
    if (footprint.size() < 3) {
        return false;
    }
    double radius = 0.0;
    for (const auto& vertex : footprint) {
        radius = std::max(radius, std::hypot(vertex.x, vertex.y));
    }
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map.getMutex());
    const double speed = std::hypot(cmd.vx, cmd.vy) + radius * std::abs(cmd.wz);
    const int steps = std::max(1, static_cast<int>(std::ceil(2 * speed * horizon / map.getResolution())));
    const double dt = horizon / steps;
    std::vector<nav2_costmap_2d::MapLocation> corners(footprint.size()), cells;
    for (int i = 0; i <= steps; ++i) {
        const auto& center = pose.position;
        unsigned int mx, my;
        if (!map.worldToMap(center.x, center.y, mx, my) ||
            map.getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
            return false;
        }
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        for (size_t j = 0; j < corners.size(); ++j) {
            const auto& v = footprint[j];
            if (!map.worldToMap(
                    center.x + c * v.x - s * v.y, center.y + s * v.x + c * v.y, corners[j].x, corners[j].y)) {
                return false;
            }
        }
        cells.clear();
        map.convexFillCells(corners, cells);
        for (const auto& cell : cells) {
            if (map.getCost(cell.x, cell.y) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
                return false;
            }
        }
        const double mid = pose.yaw + 0.5 * cmd.wz * dt;
        pose.position.x += dt * (std::cos(mid) * cmd.vx - std::sin(mid) * cmd.vy);
        pose.position.y += dt * (std::sin(mid) * cmd.vx + std::cos(mid) * cmd.vy);
        pose.yaw += dt * cmd.wz;
    }
    return true;
}
}  // namespace humanoid::g1
#endif  // G1_OMNI_COLLISION_HPP
