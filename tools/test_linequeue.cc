// The patched line servers against a reader that falls behind: no cut line, the connection stays, the newest arrive.
#include "camerad/jsonsock.h"
#include "modeld/json_server.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

static int connect_to(const std::string &path) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    std::snprintf(a.sun_path, sizeof(a.sun_path), "%s", path.c_str());
    assert(connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) == 0);
    return fd;
}

static std::string line(int seq, size_t bytes) {
    std::string s = "{\"type\":\"road\",\"seq\":" + std::to_string(seq) + ",\"pad\":\"";
    s.append(bytes, 'x');
    return s + "\"}";
}

// Reads everything the server sends while it is serviced; returns the lines.
template <class S> static std::vector<std::string> read_all(S &srv, int fd) {
    std::string got;
    char buf[65536];
    for (int idle = 0; idle < 50;) {
        srv.service();
        ssize_t n = recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
        if (n > 0) {
            got.append(buf, size_t(n));
            idle = 0;
        } else if (n == 0) {
            break;
        } else {
            ++idle;
            usleep(1000);
        }
    }
    std::vector<std::string> lines;
    size_t i = 0;
    for (;;) {
        size_t j = got.find('\n', i);
        if (j == std::string::npos) break;
        lines.push_back(got.substr(i, j - i));
        i = j + 1;
    }
    assert(i == got.size());  // nothing after the last newline: no cut line
    return lines;
}

template <class S> static void run(const char *name, bool greeting) {
    std::string path = std::string("/tmp/linequeue-test-") + std::to_string(getpid()) + ".sock";
    S srv;
    assert(srv.listen(path));
    int fd = connect_to(path);
    srv.service();
    assert(srv.client_count() == 1);
    // a reader that takes nothing while 2000 lines of 15 kB are published (30 MB; a `calib` in the middle)
    for (int k = 0; k < 2000; ++k) {
        if (k == 1000) srv.publish_keep("{\"type\":\"calib\",\"seq\":1}");
        srv.publish(line(k, 15000));
    }
    assert(srv.client_count() == 1);        // the connection is still there
    assert(srv.disconnected_slow() == 0);
    assert(srv.dropped_lines() > 1500);
    std::vector<std::string> lines = read_all(srv, fd);
    int last = -1, calib = 0;
    for (const std::string &l : lines) {
        assert(l.front() == '{' && l.back() == '}');   // every line whole
        if (l.find("\"calib\"") != std::string::npos) {
            ++calib;
            continue;
        }
        assert(l.size() == line(0, 15000).size() - 1 + std::to_string(std::stoi(l.substr(21))).size());
        int seq = std::stoi(l.substr(21));
        assert(seq > last);                              // in order
        last = seq;
    }
    assert(last == 1999);                               // the newest arrived
    assert(calib == 1);                                 // the event was not dropped
    // caught up: the next line arrives at once, nothing more is dropped
    uint64_t d = srv.dropped_lines();
    srv.publish(line(2000, 15000));
    lines = read_all(srv, fd);
    assert(lines.size() == 1 && srv.dropped_lines() == d);
    std::printf("%s: ok (%zu lines dropped whole, connection kept, greeting %d)\n", name, size_t(d), int(greeting));
    close(fd);
}

int main() {
    run<roadsense::JsonLineServer>("camerad/jsonsock.h JsonLineServer", false);
#ifndef ONLY_JSONLINE
    run<roadsense::GreetingJsonServer>("modeld/json_server.h GreetingJsonServer", true);
#endif
    return 0;
}
