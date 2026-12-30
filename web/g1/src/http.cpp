// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "http.hpp"

#include <utility>
#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <zlib.h>
#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

namespace g1_web {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using Tcp = net::ip::tcp;
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;

namespace {
class Session : public std::enable_shared_from_this<Session> {
public:
    Session(Tcp::socket socket, const Http::Handler& handler, std::atomic<int>& connections)
        : stream_(std::move(socket)), handler_(handler), connections_(connections) {
        ++connections_;
    }

    ~Session() { --connections_; }

    void Read() {
        parser_.emplace();
        parser_->header_limit(8192);
        parser_->body_limit(4096);
        stream_.expires_after(10s);
        http::async_read(stream_, buffer_, *parser_, [self = shared_from_this()](auto error, size_t) {
            if (!error) self->Dispatch();
        });
    }

private:
    void Dispatch() {
        const auto& req = parser_->get();
        Response result;
        try {
            auto host = req[http::field::host];
            auto origin = req[http::field::origin];
            bool post = req.method() == http::verb::post;
            if (post &&
                ((!origin.empty() && std::string(origin) != "http://" + std::string(host)) ||
                    req[http::field::content_type] != "application/json")) {
                result = {R"({"error":"请从控制台提交操作"})", "application/json", 403};
            } else if (!post && req.method() != http::verb::get) {
                result = {"{}", "application/json", 405};
            } else {
                result = handler_({std::string(req.target()), req.body(),
                    stream_.socket().remote_endpoint().address().to_string(), post});
            }
        } catch (const std::exception&) {
            result = {R"({"error":"服务暂时不可用"})", "application/json", 500};
        }

        reply_ = {};
        reply_.version(req.version());
        reply_.result(result.status);
        reply_.keep_alive(req.keep_alive() && ++requests_ < 256);
        reply_.set(http::field::content_type, result.type);
        reply_.set(http::field::cache_control, "no-store");
        reply_.set("X-Content-Type-Options", "nosniff");
        reply_.set("Content-Security-Policy",
            "default-src 'self'; img-src 'self' blob:; "
            "frame-ancestors 'none'; base-uri 'none'; object-src 'none'");
        if (result.body.size() > 512 && result.type != "image/png" &&
            req[http::field::accept_encoding].find("deflate") != beast::string_view::npos) {
            uLongf size = compressBound(result.body.size());
            std::string data(size, '\0');
            if (compress2(reinterpret_cast<Bytef*>(data.data()), &size,
                    reinterpret_cast<const Bytef*>(result.body.data()), result.body.size(),
                    Z_BEST_SPEED) == Z_OK &&
                size < result.body.size()) {
                data.resize(size);
                result.body = std::move(data);
                reply_.set(http::field::content_encoding, "deflate");
            }
        }
        reply_.body() = std::move(result.body);
        reply_.prepare_payload();
        stream_.expires_after(12s);
        http::async_write(stream_, reply_, [self = shared_from_this()](auto error, size_t) {
            if (!error && self->reply_.keep_alive()) self->Read();
        });
    }

    beast::tcp_stream stream_;
    const Http::Handler& handler_;
    std::atomic<int>& connections_;
    beast::flat_buffer buffer_;
    boost::optional<http::request_parser<http::string_body>> parser_;
    http::response<http::string_body> reply_;
    int requests_ = 0;
};
}  // namespace

struct Http::Impl {
    Handler handler;
    std::atomic<int> connections{0};
    net::io_context context;
    Tcp::acceptor acceptor;
    std::vector<std::thread> workers;

    Impl(int port, Handler fn) : handler(std::move(fn)), acceptor(context, Tcp::endpoint(Tcp::v4(), port)) {
        Accept();
        for (int i = 0; i < 4; ++i) workers.emplace_back([this] { context.run(); });
    }

    void Accept() {
        acceptor.async_accept(net::make_strand(context), [this](auto error, Tcp::socket socket) {
            if (!error && connections < 96) {
                std::make_shared<Session>(std::move(socket), handler, connections)->Read();
            }
            if (acceptor.is_open()) Accept();
        });
    }

    ~Impl() {
        context.stop();
        for (auto& worker : workers) worker.join();
    }
};

Http::Http(int port, Handler fn) : impl_(std::make_unique<Impl>(port, std::move(fn))) {
}
Http::~Http() = default;
}  // namespace g1_web
