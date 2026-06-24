#ifndef AGV_BRIDGE__UDP_SOCKET_HPP_
#define AGV_BRIDGE__UDP_SOCKET_HPP_   

/**
 * UDP Socket Helper Class
 *
 * Class ini mempermudah penggunaan UDP socket di Linux
 * Menyediakan fungsi-fungsi dasar: bind, send, receive
 */

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <string>
#include <stdexcept>

namespace udp_helper {

class UdpSocket {
public:
    /**
     * Constructor
     */
    UdpSocket() : socket_fd_(-1), is_bound_(false) {}

    /**
     * Destructor - otomatis close socket
     */
    ~UdpSocket() {
        close();
    }

    /**
     * Buat socket UDP
     * @return true jika berhasil
     */
    bool create() {
        socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (socket_fd_ < 0) {
            return false;
        }
        return true;
    }

    /**
     * Bind socket ke IP dan port tertentu (untuk receive)
     * @param ip IP address untuk bind (contoh: "0.0.0.0" untuk semua interface)
     * @param port Port number untuk listen
     * @return true jika berhasil
     */
    bool bind(const std::string& ip, uint16_t port) {
        if (socket_fd_ < 0) {
            throw std::runtime_error("Socket belum dibuat. Panggil create() dulu!");
        }

        // Setup address structure
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);

        // Convert IP string ke binary
        if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
            return false;
        }

        // Bind socket
        if (::bind(socket_fd_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            return false;
        }

        is_bound_ = true;
        return true;
    }

    /**
     * Kirim data via UDP
     * @param data Pointer ke data yang akan dikirim
     * @param length Panjang data dalam bytes
     * @param dest_ip IP tujuan
     * @param dest_port Port tujuan
     * @return Jumlah bytes yang terkirim, -1 jika error
     */
    ssize_t sendTo(const char* data, size_t length,
                   const std::string& dest_ip, uint16_t dest_port) {
        if (socket_fd_ < 0) {
            throw std::runtime_error("Socket belum dibuat. Panggil create() dulu!");
        }

        // Setup destination address
        struct sockaddr_in dest_addr;
        memset(&dest_addr, 0, sizeof(dest_addr));
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(dest_port);

        if (inet_pton(AF_INET, dest_ip.c_str(), &dest_addr.sin_addr) <= 0) {
            return -1;
        }

        // Send data
        return sendto(socket_fd_, data, length, 0,
                     (struct sockaddr*)&dest_addr, sizeof(dest_addr));
    }

    /**
     * Terima data dari UDP
     * @param buffer Buffer untuk menyimpan data
     * @param buffer_size Ukuran buffer
     * @param timeout_ms Timeout dalam milidetik (0 = blocking)
     * @return Jumlah bytes yang diterima, -1 jika error, 0 jika timeout
     */
    ssize_t receiveFrom(char* buffer, size_t buffer_size, int timeout_ms = 0) {
        if (socket_fd_ < 0) {
            throw std::runtime_error("Socket belum dibuat. Panggil create() dulu!");
        }
        if (!is_bound_) {
            throw std::runtime_error("Socket belum di-bind. Panggil bind() dulu!");
        }

        // Setup timeout jika diminta
        if (timeout_ms > 0) {
            fd_set readfds;
            struct timeval tv;

            FD_ZERO(&readfds);
            FD_SET(socket_fd_, &readfds);

            tv.tv_sec = timeout_ms / 1000;
            tv.tv_usec = (timeout_ms % 1000) * 1000;

            int ret = select(socket_fd_ + 1, &readfds, NULL, NULL, &tv);
            if (ret == 0) {
                return 0; // Timeout
            }
            if (ret < 0) {
                return -1; // Error
            }
        }

        // Receive data
        struct sockaddr_in src_addr;
        socklen_t src_len = sizeof(src_addr);
        return recvfrom(socket_fd_, buffer, buffer_size, 0,
                       (struct sockaddr*)&src_addr, &src_len);
    }

    /**
     * Close socket
     */
    void close() {
        if (socket_fd_ >= 0) {
            ::close(socket_fd_);
            socket_fd_ = -1;
            is_bound_ = false;
        }
    }

    /**
     * Cek apakah socket valid
     */
    bool isValid() const {
        return socket_fd_ >= 0;
    }

    /**
     * Get socket file descriptor
     */
    int getSocketFd() const {
        return socket_fd_;
    }

private:
    int socket_fd_;      // File descriptor untuk socket
    bool is_bound_;      // Flag apakah sudah di-bind
};

} // namespace udp_helper

#endif // AGV_BRIDGE__UDP_SOCKET_HPP_
