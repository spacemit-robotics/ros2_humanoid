// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "console.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <future>
#include <utility>

namespace g1_web {
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;
namespace {
std::string ReadFile(const fs::path& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot read " + path.string());
    return {std::istreambuf_iterator<char>(file), {}};
}

Response Error(const std::string& message, int code) {
    return {Json{{"error", message}}.dump(), "application/json", code};
}

std::string StackState() {
    auto pipe = popen("systemctl --user show g1-navigation.service -p ActiveState --value", "r");
    if (!pipe) return "unknown";
    char result[64]{};
    bool ok = fgets(result, sizeof(result), pipe) != nullptr;
    if (pclose(pipe) != 0 || !ok) return "unknown";
    std::string state(result);
    return state.substr(0, state.find('\n'));
}
}  // namespace

Console::Console(const fs::path& root, const fs::path& assets, bool managed) : log(root), maps_(root) {
    assets_["/favicon.ico"] = {"", "image/x-icon", 204};
    assets_["/"] = {ReadFile(assets / "index.html"), "text/html; charset=utf-8"};
    assets_["/app.js"] = {ReadFile(assets / "app.js"), "text/javascript; charset=utf-8"};
    assets_["/teleop.js"] = {ReadFile(assets / "teleop.js"), "text/javascript; charset=utf-8"};
    assets_["/style.css"] = {ReadFile(assets / "style.css"), "text/css; charset=utf-8"};
    revision_ =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
            .count();
    Preview();
    if (managed) {
        mapping_name_ = maps_.MappingName();
        controller_ = maps_.Controller();
        stack_ = "unknown";
        monitor_ = std::thread([this] { Monitor(); });
    }
}

Console::~Console() {
    stopping_ = true;
    if (monitor_.joinable()) monitor_.join();
    log.Write("Web 服务关闭");
}

void Console::Monitor() {
    while (!stopping_) {
        auto state = StackState();
        {
            std::lock_guard<std::mutex> guard(data_);
            if (state != stack_) {
                stack_ = state;
                log.Write("导航服务 " + state, state == "failed" ? "ERROR" : "INFO");
            }
        }
        for (int i = 0; i < 20 && !stopping_; ++i) std::this_thread::sleep_for(100ms);
    }
}

void Console::Preview() {
    std::string name = maps_.Selected();
    Layer layer;
    try {
        if (!name.empty()) layer = maps_.Preview(name).Render("map");
    } catch (const std::exception& error) {
        log.Write(error.what(), "WARN");
    }
    std::lock_guard<std::mutex> guard(data_);
    selected_ = name;
    if (!layer.bytes.empty()) layer.meta["rev"] = ++revision_;
    layers_["preview"] = std::move(layer);
}

void Console::Publish(const std::string& name, Layer layer) {
    std::lock_guard<std::mutex> guard(data_);
    auto& previous = layers_[name];
    if (previous.bytes == layer.bytes && !layer.bytes.empty()) {
        layer.meta["rev"] = previous.meta.at("rev");
    } else {
        // A client may still be requesting the revision advertised in the preceding state response.
        // Keep at most four small frames per layer, shared by all browsers.
        if (!previous.bytes.empty() && previous.bytes.size() <= 512 * 1024) {
            auto& queue = history_[name];
            queue.push_front(std::move(previous));
            if (queue.size() > 4) queue.pop_back();
        }
        if (!layer.bytes.empty()) layer.meta["rev"] = ++revision_;
    }
    previous = std::move(layer);
}

void Console::Update(Json status, bool live_map) {
    std::lock_guard<std::mutex> guard(data_);
    state_ = std::move(status);
    state_["live"] = live_map;
}

// Run ROS commands on the single executor. An expired queued request must never move the robot later.
void Console::Command(const std::string& op, const Json& body, Grid* snapshot) {
    std::lock_guard<std::mutex> serial(dispatch_);
    std::promise<void> done;
    auto future = done.get_future();
    {
        std::lock_guard<std::mutex> guard(queue_);
        pending_ = [&](const auto& execute) {
            try {
                execute(op, body, snapshot);
                done.set_value();
            } catch (...) {
                done.set_exception(std::current_exception());
            }
        };
    }
    if (future.wait_for(2s) != std::future_status::ready) {
        std::lock_guard<std::mutex> guard(queue_);
        if (pending_) {
            pending_ = {};
            throw Invalid("ROS 执行器忙，指令未发送");
        }
    }
    future.get();
}

bool Console::Mapping() {
    std::lock_guard<std::mutex> guard(data_);
    return stack_ == "active" && !mapping_name_.empty();
}

bool Console::Manual() {
    std::lock_guard<std::mutex> guard(data_);
    return stack_ == "active" && mapping_name_.rfind("manual_", 0) == 0;
}

bool Console::ControllerReady(const std::string& active) {
    std::lock_guard<std::mutex> guard(data_);
    // External stacks are configured by their own launcher, independently of the Web preference.
    return stack_ != "active" || controller_ == active;
}

void Console::Process(const Executor& execute) {
    std::lock_guard<std::mutex> guard(queue_);
    if (pending_) {
        pending_(execute);
        pending_ = {};
    }
}

Response Console::Handle(const Request& req) {
    if (!req.post) {
        auto found = assets_.find(req.path);
        if (found != assets_.end()) return found->second;
        std::lock_guard<std::mutex> guard(data_);
        if (req.path == "/api/state") {
            Json snapshot = state_;
            snapshot["selected"] = selected_;
            snapshot["controller"] = controller_;
            snapshot["stack"] = stack_;
            bool mapping = !mapping_name_.empty() &&
                (stack_ == "active" || stack_ == "activating" || stack_ == "deactivating");
            snapshot["mode"] = !mapping ? "localization" :
                (mapping_name_.rfind("manual_", 0) == 0 ? "manual" : "mapping");
            snapshot["working"] = mapping ? mapping_name_ : "";
            Json meta = Json::object();
            for (const auto& [name, layer] : layers_) {
                if ((name == "preview" && (mapping || state_.value("live", false))) ||
                    (name == "map" && !state_.value("live", false)))
                    continue;
                if (!layer.bytes.empty()) meta[name] = layer.meta;
            }
            snapshot["layers"] = std::move(meta);
            return {snapshot.dump(-1, ' ', false, Json::error_handler_t::replace)};
        }
        if (req.path.rfind("/api/layer/", 0) == 0) {
            auto key = req.path.substr(11);
            auto name = key.substr(0, key.find('?'));
            auto item = layers_.find(name);
            if (item != layers_.end()) {
                auto matches = [&](const Layer& layer) {
                    return !layer.bytes.empty() && key == name + "?v=" + layer.meta.at("rev").dump();
                };
                std::string type = "image/png";
                if (name == "cloud") type = "application/octet-stream";
                if (name == "path") type = "application/json";
                if (matches(item->second)) return {item->second.bytes, type};
                for (const auto& frame : history_[name]) {
                    if (matches(frame)) return {frame.bytes, type};
                }
                return Error("图层已更新", 409);
            }
        }
        return Error("资源不存在", 404);
    }
    if (req.path.rfind("/api/", 0) != 0) return Error("资源不存在", 404);
    auto op = req.path.substr(5);
    try {
        auto body = Json::parse(req.body);
        if (!body.is_object()) throw Invalid("请求格式错误");
        return Api(op, body, req.peer);
    } catch (const Invalid& error) {
        log.Write(req.peer + " 操作未执行 · " + error.what(), "WARN");
        return Error(error.what(), 409);
    } catch (const Json::exception&) {
        return Error("参数格式错误", 400);
    } catch (const std::exception& error) {
        log.Write(error.what(), "ERROR");
        return Error("操作失败，请查看运行日志", 500);
    }
}

Response Console::Api(const std::string& op, const Json& body, const std::string& peer) {
    if (op == "logs") return {log.List().dump()};
    if (op == "log") return {log.Read(body.at("id")), "application/x-ndjson"};
    if (op == "clear") {
        log.ClearHistory();
        log.Write(peer + " 清理历史日志");
        return {"{}"};
    }
    // A running SQLite backup must never prevent an operator from stopping motion.
    if (op == "cancel" || op == "halt") {
        Command(op, body);
        if (op == "cancel") log.Write(peer + " 请求取消导航");
        return {"{}"};
    }
    std::unique_lock<std::mutex> serial(operations_, std::try_to_lock);
    if (!serial) throw Invalid("其他操作进行中，请稍后重试");
    if (op == "maps") return {maps_.List().dump()};
    if (op == "preview") return {maps_.Preview(body.at("name")).Render("map").bytes, "image/png"};
    if (op == "arm" || op == "drive") {
        if (!Manual() || body.at("working") != mapping_name_)
            throw Invalid("请先在建图页启动独立建图服务");
        // Arming reserves one press without publishing. A delayed HTTP response cannot start motion.
        if (op == "arm") {
            const auto lease = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            Command(op, {{"peer", peer}, {"lease", lease}, {"direction", body.at("direction")},
                {"speed", body.at("speed")}});
            return {Json{{"lease", lease}}.dump()};
        }
        Command(op, {{"peer", peer}, {"lease", body.at("lease")}});
    } else if (op == "save") {
        if (!Mapping()) throw Invalid("请先启动建图或边建图边导航");
        if (body.contains("working") && body.at("working") != mapping_name_)
            throw Invalid("建图会话已变化，请重新确认");
        const std::string name = body.at("name");
        Grid snapshot;
        Command("save", body, &snapshot);
        maps_.Save(mapping_name_, name, snapshot, backup);
        log.Write(peer + " 保存建图快照 " + mapping_name_ + " → " + name);
    } else if (op == "map") {
        const std::string action = body.at("action"), name = body.at("name");
        if (action != "backup") {
            Command("idle", body);
            std::lock_guard<std::mutex> guard(data_);
            if (stack_ != "inactive" && stack_ != "failed" && stack_ != "external")
                throw Invalid("请先停止导航服务");
        }
        auto dest = body.value("dest", "");
        if (action == "purge") {
            maps_.Purge(name, body.value("revision", ""));
        } else {
            if (action == "backup" && Mapping() && name == mapping_name_)
                throw Invalid("请使用保存地图功能保存正在建图的数据库");
            maps_.Change(action, name, dest, body.value("revision", ""));
        }
        if (action == "select" || action == "archive" || action == "restore") Preview();
        log.Write(peer + " 地图 " + action + " " + name + " " + dest);
    } else if (op == "start" || op == "stop") {
        bool start = op == "start";
        Command(start ? "idle" : "no_goal", body);
        {
            std::lock_guard<std::mutex> guard(data_);
            if (start ? (stack_ != "inactive" && stack_ != "failed") : stack_ != "active")
                throw Invalid("当前导航服务状态不支持此操作");
        }
        const auto mode = body.value("mode", "localization");
        const auto controller = body.value("controller", "rpp");
        std::string working;
        if (start) {
            if (mode == "manual" && body.contains("controller"))
                throw Invalid("独立建图不使用导航控制器");
            if (mode == "localization" && body.contains("selected") && body.at("selected") != maps_.Selected())
                throw Invalid("已选地图发生变化，请刷新后确认");
            working = maps_.Prepare(mode, controller);
        }
        int rc = std::system(start ? "systemctl --user start --no-block g1-navigation.service"
                                    : "systemctl --user stop --no-block g1-navigation.service");
        if (rc != 0) throw Invalid("无法控制 systemd 用户服务");
        std::lock_guard<std::mutex> guard(data_);
        if (start) {
            mapping_name_ = working;
            if (mode != "manual") controller_ = controller;
        }
        stack_ = start ? "activating" : "deactivating";
        auto name = mapping_name_.empty() ? selected_ : mapping_name_;
        auto service = mapping_name_.rfind("manual_", 0) == 0 ? "独立建图 " : "导航 [" + controller_ + "] ";
        log.Write(peer + (start ? " 启动" : " 停止") + service + name);
    } else if (op == "goal" || op == "initial") {
        {
            std::lock_guard<std::mutex> guard(data_);
            if (stack_ == "activating" || stack_ == "deactivating") throw Invalid("请等待导航服务切换完成");
        }
        Command(op, body);
        log.Write(peer + " " + op);
    } else {
        return Error("资源不存在", 404);
    }
    return {"{}"};
}
}  // namespace g1_web
