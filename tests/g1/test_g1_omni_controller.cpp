// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <stdexcept>
#include <vector>

#include "g1_omni_collision.hpp"
#include "g1_omni_tracking.hpp"

namespace {
using humanoid::g1::collisionFree;
using humanoid::g1::Command;
using humanoid::g1::distance;
using humanoid::g1::Point;
using humanoid::g1::Pose;
using humanoid::g1::preview;
using humanoid::g1::Settings;
using humanoid::g1::Tracker;

void check(bool ok, const char* message) {
    if (!ok) {
        throw std::runtime_error(message);
    }
}

void testTracking() {
    Settings cfg;
    Tracker tracker;
    const Pose origin{};
    size_t cursor = 0;
    const auto target = preview({{0, 0}, {0, 0}, {1, 0}, {1, 2}}, cursor, {0.5, 0.2}, 0.8);
    check(cursor == 1 && distance(target.target, {1, 0.3}) < 1e-6, "arc length around bend");
    auto follow = [&](Pose robot, Pose goal, double limit = 1.0) {
        size_t index = 0;
        const auto path = preview({{0, 0}, goal.position}, index, robot.position, cfg.lookahead);
        return tracker.compute(cfg, robot, path, goal, 0.15, 0.35, 0.05, limit);
    };
    const Pose ahead{{4, 0}, 0};
    auto cmd = follow(origin, ahead);
    check(cmd.vx == cfg.cruise_speed && cmd.vy == 0 && cmd.wz == 0, "straight ahead");
    for (int i = 0; i < 40; ++i) {
        const double phase = (i % 2 == 0) ? 1.0 : -1.0;
        cmd = follow({{0, 0.03 * phase}, 0.04 * phase}, ahead);
        check(cmd.vx > 0.4 && cmd.vy == 0 && cmd.wz == 0, "gait oscillations");
    }
    for (double sign : {-1.0, 1.0}) {
        tracker.reset();
        cmd = follow({{0, -sign * 0.2}, 0}, ahead, 0.21);
        check(cmd.vx > 0 && cmd.vy * sign > 0 && cmd.wz == 0, "parallel lateral correction");
        check(std::hypot(cmd.vx, cmd.vy) <= 0.210001, "planar speed limit");
        tracker.reset();
        cmd = follow(origin, {{0, 0.7 * sign}, 0});
        check(cmd.vx == 0 && cmd.vy == sign * cfg.lateral_speed && cmd.wz == 0, "sidestep");
        cmd = follow({{0.09, 0.51 * sign}, 0}, {{0, 0.7 * sign}, 0});
        check(cmd.vx < 0 && cmd.vx >= -cfg.strafe_drift_speed && sign * cmd.vy > 0 && cmd.wz == 0,
            "bounded forward drift compensation during lateral steps");
        cfg.strafe_drift_speed = 0;
        cmd = follow({{0.09, 0.51 * sign}, 0}, {{0, 0.7 * sign}, 0});
        check(cmd.vx == 0 && cmd.wz == 0, "disable drift compensation");
        cfg.strafe_drift_speed = 0.08;
        cmd = follow(origin, {{0.01, 0}, sign * 0.4});
        check(cmd.vx == 0 && cmd.vy == 0 && cmd.wz * sign >= 0.3, "final spin");
    }
    cmd = follow(origin, {{0.1, 0}, 0.2});
    check(cmd.vx == 0 && cmd.vy == 0 && cmd.wz == 0, "goal reached");
    cmd = follow(origin, {{0, 0}, 3.13});
    check(cmd.wz > 0, "start half-turn");
    cmd = follow({{0, 0}, -0.03}, {{0, 0}, 3.13});
    check(cmd.wz > 0, "consistent turn across yaw wrap");
    tracker.reset();
    cmd = follow(origin, {{-0.8, 0}, 0});
    check(cmd.vx == 0 && cmd.vy == 0 && std::abs(cmd.wz) >= 0.3, "turn to rear goal");
    tracker.reset();
    for (double angle : {1.0, 0.6, 0.4}) {
        cmd = follow({{0, 0}, angle}, ahead);
        check(cmd.vx == 0 && cmd.vy == 0 && cmd.wz <= -0.3, "spin hysteresis");
    }
    cmd = follow({{0, 0}, 0.25}, ahead);
    check(cmd.vx > 0, "resume walking");
    cursor = 0;
    const auto single = preview({{0, 1}}, cursor, {}, 0.8);
    check(single.at_end && single.target.y == 1, "single point plan");
}

void testCollision() {
    nav2_costmap_2d::Costmap2D map(200, 200, 0.02, -2.0, -2.0, 0);
    std::vector<geometry_msgs::msg::Point> footprint;
    for (auto point : std::vector<Point>{{-0.15, -0.25}, {-0.15, 0.25}, {0.15, 0.25}, {0.15, -0.25}}) {
        geometry_msgs::msg::Point p;
        p.x = point.x;
        p.y = point.y;
        footprint.push_back(p);
    }
    const Command forward{0.45, 0, 0}, left{0, 0.22, 0}, turn{0, 0, 0.65};
    check(collisionFree(map, footprint, {}, {0.3, 0.1, 0.3}, 1.0), "free curved motion");
    check(!collisionFree(map, footprint, {{1.5, 0}, 0}, forward, 1.0), "map edge");
    map.setCost(100, 120, nav2_costmap_2d::LETHAL_OBSTACLE);
    check(!collisionFree(map, footprint, {}, left, 1.0), "lateral obstacle");
    check(collisionFree(map, footprint, {}, forward, 1.0), "side obstacle clear of forward path");
    map.setCost(121, 100, nav2_costmap_2d::NO_INFORMATION);
    check(!collisionFree(map, footprint, {}, forward, 1.0), "unknown ahead");
    map.setCost(111, 94, nav2_costmap_2d::LETHAL_OBSTACLE);
    check(collisionFree(map, footprint, {}, {}, 1.0), "stationary footprint clear");
    check(!collisionFree(map, footprint, {}, turn, 1.0), "corner sweep while turning");
}
}  // namespace

int main() {
    testTracking();
    testCollision();
    return 0;
}
