// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef STORAGE_HPP
#define STORAGE_HPP

#include <filesystem>  // NOLINT(build/c++17): the SDK uses C++17.
#include <functional>
#include <mutex>
#include <string>
#include "grid.hpp"

namespace g1_web {
namespace fs = std::filesystem;

class Log {
public:
    explicit Log(const fs::path& root);
    void Write(const std::string& message, const std::string& level = "INFO");
    Json List();
    std::string Read(int index);
    void ClearHistory();

private:
    std::mutex mutex_;
    fs::path root_;
    fs::path Path(int index) const;
};

class Library {
public:
    explicit Library(const fs::path& root);
    std::string Selected() const;
    Json List() const;
    Grid Preview(const std::string& name) const;
    void Change(const std::string& op, const std::string& name, const std::string& dest,
        const std::string& revision);
    std::string Prepare(const std::string& mode, const std::string& controller);
    std::string Controller() const;
    std::string MappingName() const;
    void Save(const std::string& working, const std::string& dest, const Grid& grid,
        const std::function<void()>& backup);
    void Purge(const std::string& name, const std::string& revision);

private:
    fs::path root_;
    fs::path Path(const std::string& name, bool trash = false) const;
};
}  // namespace g1_web
#endif
