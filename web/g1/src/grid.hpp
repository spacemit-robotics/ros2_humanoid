// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef GRID_HPP
#define GRID_HPP

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace g1_web {
using Json = nlohmann::json;

struct Invalid : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct Layer {
    Json meta;
    std::string bytes;
};

struct Grid {
    uint32_t width = 0, height = 0;
    double resolution = 0, x = 0, y = 0, yaw = 0;
    std::string frame = "map";
    std::vector<int8_t> cells;

    bool ValidSize() const;
    bool Free(double px, double py) const;
    Layer Render(const std::string& name) const;
};
}  // namespace g1_web
#endif
