// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef HTTP_HPP
#define HTTP_HPP

#include <functional>
#include <memory>
#include <string>

namespace g1_web {
struct Request {
    std::string path, body, peer;
    bool post;
};

struct Response {
    std::string body;
    std::string type = "application/json; charset=utf-8";
    int status = 200;
};

class Http {
public:
    using Handler = std::function<Response(const Request&)>;
    Http(int port, Handler handler);
    ~Http();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace g1_web
#endif
