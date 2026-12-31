// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef CONSOLE_HPP
#define CONSOLE_HPP

#include <atomic>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <thread>

#include "http.hpp"
#include "storage.hpp"

namespace g1_web {
class Console {
public:
    Console(const fs::path& root, const fs::path& assets, bool managed);
    ~Console();
    Response Handle(const Request& req);
    void Publish(const std::string& name, Layer layer);
    void Update(Json status, bool live_map);
    using Executor = std::function<void(const std::string&, const Json&, Grid*)>;
    void Process(const Executor& execute);
    bool Mapping();
    bool Manual();
    bool ControllerReady(const std::string& active);
    std::function<void()> backup;
    Log log;

private:
    void Preview();
    void Monitor();
    void Command(const std::string& op, const Json& body, Grid* snapshot = nullptr);
    Response Api(const std::string& op, const Json& body, const std::string& peer);
    Library maps_;
    std::string selected_, mapping_name_, controller_ = "rpp";
    std::map<std::string, Response> assets_;
    std::mutex data_, operations_, dispatch_, queue_;
    std::map<std::string, Layer> layers_;
    std::map<std::string, std::deque<Layer>> history_;
    Json state_ = Json::object();
    std::string stack_ = "external";
    std::function<void(const Executor&)> pending_;
    std::atomic<bool> stopping_{false};
    std::thread monitor_;
    uint64_t revision_ = 0;
};
}  // namespace g1_web
#endif
