#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>

// 各支程式（開發板程式、回放程式、假 server）共用的 UDP socket。只用在有 main 的程式，函式庫不用
// （CODING_STANDARDS A-1）。第三份綁 port 的程式出現時抽出來（M2 04 review S3、R2-S1）
namespace dev_board::program {

// 非阻塞、close-on-exec 的 UDP socket。不能複製
class UdpSocket {
public:
    // 只送：不綁 port，系統挑一個
    UdpSocket() : fd_(open()) {}

    // 綁 port（所有介面）收資料。失敗時丟 std::runtime_error，訊息是「bind <name> UDP port <port>: <原因>」
    UdpSocket(int port, const std::string& name) : fd_(open()) {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<std::uint16_t>(port));
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
            const std::string reason = std::strerror(errno);
            close(fd_);
            throw std::runtime_error("bind " + name + " UDP port " + std::to_string(port) + ": " + reason);
        }
    }

    ~UdpSocket() { close(fd_); }
    UdpSocket(const UdpSocket&) = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    int fd() const { return fd_; }

private:
    static int open() {
        const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
        return fd;
    }

    int fd_;
};

// 一個固定的目的地。UDP 送不出去就算了（§9.1，PX4 也是），但印出來：一直送不出去時每秒會有幾十則，
// 所以失敗時只印一次，送成功之後再失敗才再印（M2 04 review A1）
class UdpDestination {
public:
    // host 是 load_config 已經確認過的 IPv4 位址（A-6）。name 印在錯誤訊息裡：「sendto <name>: <原因>」
    UdpDestination(const std::string& host, int port, std::string name) : name_(std::move(name)) {
        address_.sin_family = AF_INET;
        address_.sin_port = htons(static_cast<std::uint16_t>(port));
        inet_pton(AF_INET, host.c_str(), &address_.sin_addr);
    }

    void send(const UdpSocket& socket, const std::uint8_t* data, std::size_t size) {
        const ssize_t sent =
            sendto(socket.fd(), data, size, 0, reinterpret_cast<const sockaddr*>(&address_), sizeof(address_));
        if (sent < 0 && !failing_) {
            std::fprintf(stderr, "sendto %s: %s\n", name_.c_str(), std::strerror(errno));
        }
        failing_ = sent < 0;
    }

private:
    std::string name_;
    sockaddr_in address_{};
    bool failing_ = false;
};

}  // namespace dev_board::program
