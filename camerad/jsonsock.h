// roadsense newline-delimited JSON publisher over a Unix stream socket.
//
// Header-only, single-threaded (call everything from one thread). Contract
// (docs/ARCHITECTURE.md): any number of clients connect to <rundir>/<name>.sock
// and receive the messages in order, one JSON object per line. Nothing is
// ever blocking: unsent lines are queued per client. A client whose queue
// exceeds 1 MiB loses the oldest queued lines, whole ones, never a part of a
// line (dropped_lines()): a reader that falls behind gets the newest messages
// over a connection that stays up, instead of a stream cut inside a line and
// a megabyte of stale frames lost with it (2 December 2026: chris-integrator
// behind its input; three times 7-8 s without `road`). A line published with
// publish_keep() (an event, not a sample: `calib`) is never dropped. Bytes
// received from clients are discarded.
//
//   roadsense::JsonLineServer srv;
//   srv.listen("/run/roadsense/camerad.sock");
//   srv.publish("{\"type\":\"camera\",...}");   // newline appended if missing
//   srv.service();                              // accept/flush when idle
#pragma once

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iterator>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace roadsense {

class JsonLineServer {
public:
    static constexpr size_t kMaxBacklog = 1u << 20;  // 1 MiB

    JsonLineServer() = default;
    JsonLineServer(const JsonLineServer &) = delete;
    JsonLineServer &operator=(const JsonLineServer &) = delete;
    ~JsonLineServer() { close(); }

    bool listen(const std::string &path, std::string *err = nullptr) {
        close();
        sockaddr_un addr{};
        if (path.size() >= sizeof(addr.sun_path)) return fail(err, "socket path too long", ENAMETOOLONG);
        fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) return fail(err, "socket", errno);
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
        unlink(path.c_str());  // stale socket from a previous run
        if (bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 || ::listen(fd_, 16) != 0) {
            int e = errno;
            ::close(fd_);
            fd_ = -1;
            return fail(err, "bind/listen " + path, e);
        }
        path_ = path;
        return true;
    }

    // Closes all clients and the listening socket and unlinks the socket path.
    void close() {
        for (auto &c : clients_) ::close(c.fd);
        clients_.clear();
        if (fd_ >= 0) {
            ::close(fd_);
            unlink(path_.c_str());
        }
        fd_ = -1;
    }

    int fd() const { return fd_; }
    size_t client_count() const { return clients_.size(); }
    uint64_t disconnected_slow() const { return slow_drops_; }
    // Lines dropped from the queues of clients that did not read fast enough.
    uint64_t dropped_lines() const { return dropped_lines_; }

    // Accept new clients, flush queued data, reap closed clients.
    void service() {
        accept_all();
        for (size_t i = 0; i < clients_.size();) {
            if (!drain_input(clients_[i]) || !flush(clients_[i])) {
                drop(i);
                continue;
            }
            ++i;
        }
    }

    void publish(const std::string &line) {
        service();
        if (clients_.empty()) return;
        send_all(line, false);
    }

    // A line that no client may lose for backlog (an event such as `calib`).
    void publish_keep(const std::string &line) {
        service();
        if (clients_.empty()) return;
        send_all(line, true);
    }

private:
    // One queued line (newline included). `keep`: an event (calib): never dropped for backlog.
    struct Line {
        std::string s;
        bool keep;
    };
    struct Client {
        int fd;
        std::deque<Line> q;  // whole lines; the first may be partly on the wire
        size_t off = 0;      // bytes of q.front() already sent
        size_t bytes = 0;    // queued bytes not sent yet
    };

    static bool fail(std::string *err, const std::string &what, int e) {
        if (err) *err = what + ": " + strerror(e);
        return false;
    }

    void accept_all() {
        if (fd_ < 0) return;
        for (;;) {
            int c = accept4(fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (c < 0) return;  // EAGAIN or transient error
            clients_.push_back(Client{c, {}, 0, 0});
        }
    }

    // Reads and discards client input; false if the peer closed.
    static bool drain_input(Client &c) {
        char buf[512];
        for (;;) {
            ssize_t n = recv(c.fd, buf, sizeof(buf), MSG_DONTWAIT);
            if (n > 0) continue;
            if (n == 0) return false;
            return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
        }
    }

    static void enqueue(Client &c, const std::string &line, bool keep) {
        Line l{line, keep};
        if (l.s.empty() || l.s.back() != '\n') l.s.push_back('\n');
        c.bytes += l.s.size();
        c.q.push_back(std::move(l));
    }

    // Sends as much queued data as the kernel takes; false on a dead peer.
    static bool flush(Client &c) {
        while (!c.q.empty()) {
            const std::string &s = c.q.front().s;
            ssize_t n = send(c.fd, s.data() + c.off, s.size() - c.off, MSG_DONTWAIT | MSG_NOSIGNAL);
            if (n > 0) {
                c.off += size_t(n);
                c.bytes -= size_t(n);
                if (c.off == s.size()) {
                    c.q.pop_front();
                    c.off = 0;
                }
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            if (n < 0 && errno == EINTR) continue;
            return false;
        }
        return true;
    }

    // Over the limit: the oldest whole lines that are not on the wire yet go, never a part of a line. The line
    // being sent is finished, `keep` lines and the newest line stay. Returns the number of lines dropped.
    static size_t shed(Client &c) {
        size_t n = 0;
        auto it = c.q.begin();
        if (c.off > 0 && it != c.q.end()) ++it;
        while (c.bytes > kMaxBacklog && it != c.q.end()) {
            if (it->keep || std::next(it) == c.q.end()) {
                ++it;
                continue;
            }
            c.bytes -= it->s.size();
            it = c.q.erase(it);
            ++n;
        }
        return n;
    }

    // One line to every client. A client that does not read fast enough loses its oldest queued lines, whole
    // ones (counted); it is disconnected only when dead, or when the lines that may not be dropped alone
    // exceed twice the limit (a client that reads nothing at all).
    void send_all(const std::string &line, bool keep) {
        for (size_t i = 0; i < clients_.size();) {
            Client &c = clients_[i];
            enqueue(c, line, keep);
            if (!flush(c)) {
                drop(i);
                continue;
            }
            dropped_lines_ += shed(c);
            if (c.bytes > 2 * kMaxBacklog) {
                ++slow_drops_;
                drop(i);
                continue;
            }
            ++i;
        }
    }

    void drop(size_t i) {
        ::close(clients_[i].fd);
        clients_[i] = std::move(clients_.back());
        clients_.pop_back();
    }

    int fd_ = -1;
    std::string path_;
    std::vector<Client> clients_;
    uint64_t slow_drops_ = 0;
    uint64_t dropped_lines_ = 0;
};

}  // namespace roadsense
