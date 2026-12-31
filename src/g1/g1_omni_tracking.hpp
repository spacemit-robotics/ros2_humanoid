// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef G1_OMNI_TRACKING_HPP
#define G1_OMNI_TRACKING_HPP

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace humanoid::g1 {
struct Point {
    double x, y;
};

struct Pose {
    Point position;
    double yaw;
};

struct Command {
    double vx, vy, wz;
};

struct Settings {
    double cruise_speed = 0.45;
    double approach_speed = 0.25;
    double lateral_speed = 0.22;
    double strafe_drift_speed = 0.08;
    double max_yaw_rate = 0.65;
    double min_spin_rate = 0.30;
    double lookahead = 0.8;
    double strafe_distance = 1.5;
    double lateral_gain = 0.9;
    double lateral_deadband = 0.035;
    double yaw_gain = 1.1;
    double yaw_deadband = 0.10;
    double filter_time = 0.16;
    double spin_enter = 0.85;
    double spin_exit = 0.32;
    double slowdown_distance = 0.65;
    double collision_time = 1.0;
    double transform_tolerance = 0.2;
};

inline double wrap(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}

inline double distance(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

inline Point relativeTo(Point p, const Pose& robot) {
    const double dx = p.x - robot.position.x, dy = p.y - robot.position.y;
    const double c = std::cos(robot.yaw), s = std::sin(robot.yaw);
    return {c * dx + s * dy, c * dy - s * dx};
}

inline double deadband(double value, double width) {
    return std::copysign(std::max(0.0, std::abs(value) - width), value);
}

struct Preview {
    Point projection;
    Point target;
    bool at_end;
};

// Project onto segments, not waypoints. Theta* can return unevenly spaced points.
// Bound the search along the path to avoid jumping branches at a crossing.
inline Preview preview(const std::vector<Point>& path, size_t& cursor, Point robot, double lookahead) {
    double best = std::numeric_limits<double>::infinity();
    Point closest = path[cursor];
    double searched = 0.0;
    for (size_t i = cursor; i + 1 < path.size() && searched < 3.0; ++i) {
        const auto a = path[i], b = path[i + 1];
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double length = std::hypot(dx, dy);
        if (length < 1e-6) {
            continue;
        }
        const double fraction =
            std::clamp(((robot.x - a.x) * dx + (robot.y - a.y) * dy) / (length * length), 0.0, 1.0);
        const Point p{a.x + fraction * dx, a.y + fraction * dy};
        const double d = distance(robot, p);
        if (d < best) {
            best = d;
            closest = p;
            cursor = i;
        }
        searched += length;
    }

    auto start = closest;
    for (size_t i = cursor + 1; i < path.size(); ++i) {
        const auto end = path[i];
        const double length = distance(start, end);
        if (length > lookahead) {
            const double t = lookahead / length;
            return {closest, {start.x + t * (end.x - start.x), start.y + t * (end.y - start.y)}, false};
        }
        lookahead -= length;
        start = end;
    }
    return {closest, path.back(), true};
}

class Tracker {
public:
    void reset() { *this = Tracker{}; }

    Command compute(const Settings& cfg, const Pose& robot, const Preview& path, const Pose& goal,
        double xy_tolerance, double yaw_tolerance, double dt, double speed_limit) {
        if (dt <= 0.0 || dt > 0.5) {
            reset();
        }
        const Point end = relativeTo(goal.position, robot);
        const double remaining = std::hypot(end.x, end.y);
        const double goal_error = wrap(goal.yaw - robot.yaw);
        if (remaining <= xy_tolerance) {
            if (std::abs(goal_error) < yaw_tolerance) {
                reset();
                return {};
            }
            return spin(cfg, goal_error);
        }

        const auto target = relativeTo(path.target, robot);
        const auto origin = relativeTo(path.projection, robot);
        const double bearing = std::atan2(target.y, target.x);
        // Follow the path tangent independently of the pelvis-to-target vector. A
        // parallel offset should produce a side step, not a pair of opposing turns.
        double heading =
            distance(target, origin) > 1e-4 ? std::atan2(target.y - origin.y, target.x - origin.x) : bearing;
        // For short moves with the goal facing forward, preserve that facing.
        // Reject a shortcut across a bend. Allow small fore/aft gait drift when
        // stepping sideways and gradually turn only if the goal recedes behind us.
        const bool strafe = remaining <= cfg.strafe_distance && std::abs(goal_error) < cfg.spin_enter &&
            (path.at_end || std::abs(wrap(bearing - std::atan2(end.y, end.x))) < 0.2);
        if (strafe) {
            const double direction = std::atan2(target.y, target.x + 0.65 * xy_tolerance);
            heading = std::clamp(goal_error, direction - M_PI_2, direction + M_PI_2);
        } else if (target.x <= 0.0 || std::abs(wrap(heading - bearing)) > cfg.spin_enter) {
            heading = bearing;
        }

        const bool turn = std::abs(heading) > (spinning_ ? cfg.spin_exit : cfg.spin_enter);
        if (turn) {
            return spin(cfg, heading);
        }
        spinning_ = false;

        const double alpha = filtered_ ? dt / (cfg.filter_time + dt) : 1.0;
        lateral_ += alpha * (target.y - lateral_);
        yaw_ = wrap(yaw_ + alpha * wrap(heading - yaw_));
        filtered_ = true;

        const double scale = std::min(1.0, remaining / cfg.slowdown_distance);
        const double forward = std::max(cfg.approach_speed, cfg.cruise_speed * scale);
        Command cmd{};
        if (target.x > (strafe ? cfg.lateral_deadband : 0.0)) {
            cmd.vx = forward * std::cos(bearing);
        }
        cmd.vy = std::clamp(
            cfg.lateral_gain * deadband(lateral_, cfg.lateral_deadband), -cfg.lateral_speed, cfg.lateral_speed);
        // The stand policy also steps slightly forward during a lateral move.
        // Compensate only as part of a side step, never to follow a path backwards.
        if (strafe && target.x < -cfg.lateral_deadband && target.x >= -xy_tolerance &&
            std::abs(target.y) > std::abs(target.x) && cmd.vy * target.y > 0.0) {
            const double correction = cfg.lateral_gain * (-target.x - cfg.lateral_deadband);
            cmd.vx = -std::min({cfg.strafe_drift_speed, correction, std::abs(cmd.vy)});
        }
        cmd.wz = std::clamp(cfg.yaw_gain * deadband(yaw_, cfg.yaw_deadband), -cfg.max_yaw_rate, cfg.max_yaw_rate);
        // Avoid exceeding the gait's combined speed envelope or Nav2 speed zones.
        const double norm = std::hypot(cmd.vx / cfg.cruise_speed, cmd.vy / cfg.lateral_speed);
        const double divisor = std::max({1.0, norm, std::hypot(cmd.vx, cmd.vy) / speed_limit});
        cmd.vx /= divisor;
        cmd.vy /= divisor;
        return cmd;
    }

private:
    Command spin(const Settings& cfg, double error) {
        // Keep the direction stable around +/- pi while the pelvis sways.
        if (spinning_ && std::abs(error) > 3.0) {
            error = std::copysign(std::abs(error), yaw_);
        }
        spinning_ = true;
        filtered_ = false;
        yaw_ = error;
        const double rate = std::clamp(cfg.yaw_gain * std::abs(error), cfg.min_spin_rate, cfg.max_yaw_rate);
        return {0.0, 0.0, std::copysign(rate, error)};
    }

    bool spinning_ = false, filtered_ = false;
    double lateral_ = 0.0, yaw_ = 0.0;
};
}  // namespace humanoid::g1
#endif  // G1_OMNI_TRACKING_HPP
