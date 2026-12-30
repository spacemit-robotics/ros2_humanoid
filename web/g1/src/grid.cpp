// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "grid.hpp"

#include <png.h>
#include <array>
#include <cmath>

namespace g1_web {
bool Grid::ValidSize() const {
    return width && height && width <= 16384 && height <= 16384 && uint64_t(width) * height <= 16777216 &&
        resolution > 0 && resolution <= 10 && std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);
}

bool Grid::Free(double px, double py) const {
    double dx = px - x, dy = py - y;
    double u = (dx * cos(yaw) + dy * sin(yaw)) / resolution;
    double v = (dy * cos(yaw) - dx * sin(yaw)) / resolution;
    if (!(u >= 0 && u < width && v >= 0 && v < height)) return false;
    int cell = cells.at(size_t(v) * width + size_t(u));
    return cell >= 0 && cell < 50;
}

Layer Grid::Render(const std::string& name) const {
    if (!ValidSize() || cells.size() != size_t(width) * height) throw Invalid("栅格数据无效");
    // Row zero in ROS is at the bottom. Emit a north-up indexed PNG once per changed grid.
    std::vector<uint8_t> indices(cells.size());
    std::array<png_byte, 256 * 4> palette{};
    bool map = name == "map";
    for (int cost = 0; cost <= 100; ++cost) {
        png_byte* pixel = &palette[cost * 4];
        if (map) {
            bool wall = cost >= 50;
            pixel[0] = wall ? 44 : 255;
            pixel[1] = wall ? 60 : 255;
            pixel[2] = wall ? 80 : 255;
            pixel[3] = 255;
        } else if (cost > 0) {
            bool local = name == "local";
            pixel[0] = local ? 249 : 123;
            pixel[1] = local ? 125 : 86;
            pixel[2] = local ? 51 : 233;
            pixel[3] = cost == 100 ? 205 : 22 + cost * 1.28;
        }
    }
    for (uint32_t row = 0; row < height; ++row) {
        auto src = cells.begin() + (height - 1 - row) * width;
        std::copy_n(src, width, indices.begin() + row * width);
    }
    png_image image{};
    image.version = PNG_IMAGE_VERSION;
    image.width = width;
    image.height = height;
    image.format = PNG_FORMAT_RGBA_COLORMAP;
    image.colormap_entries = 256;
    image.flags = PNG_IMAGE_FLAG_FAST;
    png_alloc_size_t size = 0;
    auto write = [&](void* buffer) {
        if (!png_image_write_to_memory(&image, buffer, &size, 0, indices.data(), 0, palette.data())) {
            png_image_free(&image);
            throw Invalid("栅格编码失败");
        }
    };
    write(nullptr);
    std::string bytes(size, '\0');
    write(bytes.data());
    bytes.resize(size);
    png_image_free(&image);
    return {{{"w", width}, {"h", height}, {"res", resolution}, {"x", x}, {"y", y}, {"yaw", yaw}, {"frame", frame}},
        std::move(bytes)};
}
}  // namespace g1_web
