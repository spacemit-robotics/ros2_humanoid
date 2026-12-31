// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "storage.hpp"

#include <fcntl.h>
#include <sqlite3.h>
#include <sys/stat.h>
#include <zlib.h>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>

namespace g1_web {
namespace {
constexpr int kHistory = 5;
constexpr char kDefault[] = "g1_rgbd_map";
using Connection = std::unique_ptr<sqlite3, decltype(&sqlite3_close)>;
using Statement = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;

Connection Open(const fs::path& path, int mode = SQLITE_OPEN_READONLY) {
    sqlite3* db = nullptr;
    int rc = sqlite3_open_v2(path.c_str(), &db, mode, nullptr);
    Connection conn(db, sqlite3_close);
    if (rc != SQLITE_OK) throw Invalid("无法打开地图数据库");
    sqlite3_busy_timeout(db, 1000);
    return conn;
}

Statement Query(sqlite3* db, const char* sql) {
    sqlite3_stmt* raw = nullptr;
    int rc = sqlite3_prepare_v2(db, sql, -1, &raw, nullptr);
    Statement stmt(raw, sqlite3_finalize);
    if (rc != SQLITE_OK || sqlite3_step(raw) != SQLITE_ROW) throw Invalid("无效的 RTAB-Map 数据库");
    return stmt;
}

int Nodes(const fs::path& path) {
    auto db = Open(path);
    auto stmt = Query(db.get(), "SELECT count(*) FROM Node WHERE id>0 AND EXISTS(SELECT 1 FROM Admin)");
    int nodes = sqlite3_column_int(stmt.get(), 0);
    if (!nodes) throw Invalid("地图没有可用节点");
    return nodes;
}

Json Metadata(const fs::path& path) {
    struct stat info {};
    if (stat(path.c_str(), &info) != 0) throw Invalid("无法读取文件信息");
    auto revision = std::to_string(info.st_ino) + "-" + std::to_string(info.st_ctim.tv_sec) + "-" +
        std::to_string(info.st_ctim.tv_nsec);
    return {{"bytes", info.st_size}, {"time", info.st_mtime}, {"revision", revision}};
}

void Backup(const fs::path& source, const fs::path& target) {
    if (fs::space(target.parent_path()).available < fs::file_size(source) + 256 * 1024 * 1024)
        throw Invalid("磁盘空间不足");
    auto from = Open(source);
    auto to = Open(target, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE);
    auto backup = sqlite3_backup_init(to.get(), "main", from.get(), "main");
    if (!backup) throw Invalid("无法创建备份");
    int rc = sqlite3_backup_step(backup, -1);
    int finish = sqlite3_backup_finish(backup);
    if (rc != SQLITE_DONE || finish != SQLITE_OK) throw Invalid("备份未完成，请检查磁盘和数据库占用");
}

bool ValidName(const std::string& name) {
    if (name.empty() || name.size() > 80) return false;
    for (unsigned char c : name) {
        if (!(std::isalnum(c) || c == '-' || c == '_' || c >= 128)) return false;
    }
    return true;
}
void WriteName(const fs::path& path, const std::string& name) {
    auto temp = path.string() + ".tmp";
    std::ofstream file(temp);
    file << name << '\n';
    file.close();
    if (!file) throw Invalid("导航配置写入失败");
    fs::rename(temp, path);
}

void Move(const fs::path& source, const fs::path& target) {
    if (renameat2(AT_FDCWD, source.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE) != 0)
        throw Invalid("移动地图失败，请检查名称冲突或目录权限");
}

void CheckClosed(const fs::path& path) {
    for (auto suffix : {"-wal", "-journal", "-shm"}) {
        if (fs::exists(path.string() + suffix)) throw Invalid("数据库仍在使用中");
    }
}

// The backup service can flush the graph before the shutdown-only optimized grid is written.
// Store the aligned live grid in the snapshot, leaving the running database untouched.
void StorePreview(const fs::path& path, const Grid& grid) {
    if (!grid.ValidSize() || grid.cells.size() != size_t(grid.width) * grid.height ||
        grid.frame != "map" || std::abs(grid.yaw) > 1e-6) throw Invalid("当前栅格无法保存");
    auto db = Open(path, SQLITE_OPEN_READWRITE);
    uLongf size = compressBound(grid.cells.size());
    std::vector<Bytef> data(size + 12);
    if (compress2(data.data(), &size, reinterpret_cast<const Bytef*>(grid.cells.data()),
            grid.cells.size(), Z_BEST_SPEED) != Z_OK) throw Invalid("压缩栅格失败");
    uint32_t shape[] = {grid.height, grid.width, 1};
    std::memcpy(data.data() + size, shape, sizeof(shape));
    sqlite3_stmt* raw = nullptr;
    const char* sql = "UPDATE Admin SET opt_map=?,opt_map_x_min=?,opt_map_y_min=?,opt_map_resolution=?";
    int rc = sqlite3_prepare_v2(db.get(), sql, -1, &raw, nullptr);
    Statement stmt(raw, sqlite3_finalize);
    if (rc != SQLITE_OK || sqlite3_bind_blob(raw, 1, data.data(), size + 12, SQLITE_STATIC) != SQLITE_OK ||
        sqlite3_bind_double(raw, 2, grid.x) != SQLITE_OK || sqlite3_bind_double(raw, 3, grid.y) != SQLITE_OK ||
        sqlite3_bind_double(raw, 4, grid.resolution) != SQLITE_OK || sqlite3_step(raw) != SQLITE_DONE ||
        sqlite3_changes(db.get()) != 1) throw Invalid("保存栅格失败");
}

}  // namespace

Log::Log(const fs::path& root) : root_(root / "logs") {
    fs::create_directories(root_);
}

fs::path Log::Path(int index) const {
    if (index < 0 || index > kHistory) throw Invalid("日志编号错误");
    return root_ / ("navigation-" + std::to_string(index) + ".jsonl");
}

void Log::Write(const std::string& message, const std::string& level) {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
        if (fs::exists(Path(0)) && fs::file_size(Path(0)) >= 512 * 1024) {
            for (int i = kHistory; i > 0; --i) {
                if (fs::exists(Path(i - 1))) fs::rename(Path(i - 1), Path(i));
            }
        }
        Json record{{"time", std::time(nullptr)}, {"level", level}, {"message", message}};
        auto line = record.dump(-1, ' ', false, Json::error_handler_t::replace);
        std::clog << line << std::endl;
        std::ofstream stream(Path(0), std::ios::app);
        if (!(stream << line << std::endl)) std::cerr << "Cannot write G1 log" << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "G1 log: " << error.what() << std::endl;
    }
}

Json Log::List() {
    std::lock_guard<std::mutex> lock(mutex_);
    Json files = Json::array();
    for (int i = 0; i <= kHistory; ++i) {
        if (!fs::exists(Path(i))) continue;
        Json entry = Metadata(Path(i));
        entry["id"] = i;
        files.push_back(entry);
    }
    return files;
}

std::string Log::Read(int index) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ifstream file(Path(index));
    if (!file) throw Invalid("日志文件不存在");
    return {std::istreambuf_iterator<char>(file), {}};
}

void Log::ClearHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (int i = 1; i <= kHistory; ++i) fs::remove(Path(i));
}

Library::Library(const fs::path& root) : root_(root) {
    fs::create_directories(root / "maps");
    fs::create_directories(root / "trash");
}

fs::path Library::Path(const std::string& name, bool trash) const {
    if (!ValidName(name)) throw Invalid("地图名称仅支持文字、数字、短横线和下划线");
    fs::path dir = !trash && name == kDefault ? root_.parent_path() : root_ / (trash ? "trash" : "maps");
    auto path = dir / (name + ".db");
    if (fs::is_symlink(path)) throw Invalid("不支持地图软链接");
    return path;
}

std::string Library::Selected() const {
    std::string name;
    if (!std::getline(std::ifstream(root_ / "selected"), name)) name = kDefault;
    if (name.empty() || !fs::is_regular_file(Path(name))) return {};
    return name;
}

std::string Library::MappingName() const {
    std::string name;
    std::getline(std::ifstream(root_ / "mapping"), name);
    if (!name.empty() && (!ValidName(name) ||
                            (name.rfind("slam_", 0) != 0 && name.rfind("manual_", 0) != 0)))
        throw Invalid("建图配置无效");
    return name;
}

std::string Library::Controller() const {
    std::string profile;
    std::getline(std::ifstream(root_ / "controller"), profile);
    return profile == "omni" ? "omni" : "rpp";
}

std::string Library::Prepare(const std::string& mode, const std::string& controller) {
    if (controller != "rpp" && controller != "omni") throw Invalid("未知导航控制器");
    std::string name;
    if (mode == "mapping" || mode == "manual") {
        if (fs::space(root_).available < 256 * 1024 * 1024) throw Invalid("磁盘空间不足");
        auto seconds = std::time(nullptr);
        std::tm tm{};
        localtime_r(&seconds, &tm);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
        const std::string base = (mode == "manual" ? "manual_" : "slam_") + std::string(stamp);
        name = base;
        for (unsigned int n = 1; fs::exists(Path(name)) || fs::exists(Path(name, true)); ++n) {
            name = base + "_" + std::to_string(n);
        }
        CheckClosed(Path(name));
    } else if (mode == "localization") {
        auto selected = Selected();
        if (selected.empty()) throw Invalid("请先选用已有地图");
        Nodes(Path(selected));
    } else {
        throw Invalid("未知导航模式");
    }
    WriteName(root_ / "mapping", name);
    if (mode != "manual") WriteName(root_ / "controller", controller);
    return name;
}

void Library::Save(const std::string& working, const std::string& dest, const Grid& grid,
    const std::function<void()>& backup) {
    auto source = Path(working);
    auto target = Path(dest);
    if (working != MappingName() || !fs::is_regular_file(source)) throw Invalid("当前建图数据库尚未就绪");
    if (dest == kDefault || fs::exists(target) || fs::exists(Path(dest, true)))
        throw Invalid("名称已占用，请换一个名称");
    CheckClosed(target);
    if (fs::space(root_).available < fs::file_size(source) + 256 * 1024 * 1024)
        throw Invalid("磁盘空间不足");
    fs::path snapshot(source.string() + ".back");
    if (fs::is_symlink(snapshot)) throw Invalid("快照路径无效");
    const auto before = fs::exists(snapshot) ? Metadata(snapshot)["revision"] : Json(nullptr);
    backup();
    if (!fs::is_regular_file(snapshot) || fs::is_symlink(snapshot) || Metadata(snapshot)["revision"] == before)
        throw Invalid("RTAB-Map 未生成新快照，请检查服务日志");
    Nodes(snapshot);
    {
        auto db = Open(snapshot);
        auto stmt = Query(db.get(), "PRAGMA quick_check");
        if (std::string(reinterpret_cast<const char*>(sqlite3_column_text(stmt.get(), 0))) != "ok")
            throw Invalid("快照完整性检查失败");
    }
    StorePreview(snapshot, grid);
    Move(snapshot, target);
}

void Library::Purge(const std::string& name, const std::string& revision) {
    // Permanent deletion can only target the exact trash entry the browser displayed.
    auto path = Path(name, true);
    if (!fs::is_regular_file(path) || Metadata(path)["revision"] != revision)
        throw Invalid("回收站记录已变化，请刷新后重试");
    CheckClosed(path);
    if (!fs::remove(path)) throw Invalid("回收站记录不存在");
}

Json Library::List() const {
    Json files = Json::array();
    auto add = [&](const std::string& name, bool trash) {
        if (!ValidName(name)) return;
        auto path = Path(name, trash);
        if (!fs::is_regular_file(path)) return;
        Json entry = Metadata(path);
        entry.update({{"name", name}, {"trash", trash}, {"builtin", name == kDefault}});
        try {
            entry["nodes"] = Nodes(path);
        } catch (const Invalid&) {
            entry["nodes"] = 0;
        }
        if (entry["nodes"] != 0) {
            try {
                auto db = Open(path);
                auto stmt = Query(db.get(), "SELECT EXISTS(SELECT 1 FROM Word)");
                entry["dictionary"] = sqlite3_column_int(stmt.get(), 0) != 0;
            } catch (const Invalid&) {
                entry["dictionary"] = nullptr;
            }
        }
        files.push_back(entry);
    };
    add(kDefault, false);
    for (bool trash : {false, true}) {
        for (auto& file : fs::directory_iterator(root_ / (trash ? "trash" : "maps"))) {
            if (file.is_symlink() || file.path().extension() != ".db" || (!trash && file.path().stem() == kDefault)) continue;
            add(file.path().stem(), trash);
        }
    }
    return {{"selected", Selected()}, {"files", files}, {"available", fs::space(root_).available}};
}

Grid Library::Preview(const std::string& name) const {
    auto db = Open(Path(name));
    auto stmt = Query(db.get(), "SELECT opt_map,opt_map_x_min,opt_map_y_min,opt_map_resolution FROM Admin");
    auto raw = stmt.get();
    int length = sqlite3_column_bytes(raw, 0);
    auto data = static_cast<const Bytef*>(sqlite3_column_blob(raw, 0));
    if (!data || length <= 12) throw Invalid("数据库未保存二维栅格预览");
    // RTAB-Map 0.22 compressData appends rows, columns and OpenCV type after zlib data.
    uint32_t shape[3];
    std::memcpy(shape, data + length - 12, 12);
    Grid grid;
    grid.height = shape[0];
    grid.width = shape[1];
    grid.x = sqlite3_column_double(raw, 1);
    grid.y = sqlite3_column_double(raw, 2);
    grid.resolution = sqlite3_column_double(raw, 3);
    if (shape[2] != 1 || !grid.ValidSize()) throw Invalid("不支持该地图的栅格格式");
    uLongf size = size_t(grid.width) * grid.height;
    grid.cells.resize(size);
    if (uncompress(reinterpret_cast<Bytef*>(grid.cells.data()), &size, data, length - 12) != Z_OK ||
        size != grid.cells.size())
        throw Invalid("地图栅格解压失败");
    return grid;
}

void Library::Change(const std::string& op, const std::string& name, const std::string& dest,
    const std::string& revision) {
    auto source = Path(name, op == "restore");
    if (!fs::is_regular_file(source)) throw Invalid("地图不存在");
    if (op != "backup" && !revision.empty() && Metadata(source)["revision"] != revision)
        throw Invalid("地图已变化，请刷新后重试");
    if (op == "select") {
        Nodes(source);
        WriteName(root_ / "selected", name);
        return;
    }
    if (op == "archive" || op == "restore") {
        auto target = Path(name, op == "archive");
        CheckClosed(source);
        CheckClosed(target);
        if (fs::exists(target)) throw Invalid("目标位置已有同名地图");
        const bool deselect = op == "archive" && name == Selected();
        Move(source, target);
        if (deselect) WriteName(root_ / "selected", "");
        return;
    }
    if (op != "rename" && op != "backup") throw Invalid("未知地图操作");
    if (op == "rename" && (name == kDefault || name == Selected()))
        throw Invalid("默认地图和已选地图不能改名");
    auto target = Path(dest);
    if (dest == kDefault || fs::exists(target) || fs::exists(Path(dest, true)))
        throw Invalid("名称已占用，请换一个名称");
    CheckClosed(target);
    if (op == "backup") {
        Nodes(source);
        auto temp = root_ / "maps" / ".backup.tmp";
        fs::remove(temp);
        try {
            Backup(source, temp);
            Nodes(temp);
            Move(temp, target);
        } catch (...) {
            fs::remove(temp);
            throw;
        }
    } else {
        CheckClosed(source);
        Move(source, target);
    }
}
}  // namespace g1_web
