#ifndef __NATIVE_SOCKETCAN_HPP__
#define __NATIVE_SOCKETCAN_HPP__

#include <string>
#include <cstdint>
#include <stdexcept>
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

namespace native_socketcan
{
    // CAN Frame Type
    enum class FrameType : uint8_t
    {
        DATA = 0,
        ERROR = 1,
        REMOTE = 2
    };

    // CAN ID Type
    enum CanIdType : uint8_t
    {
        StandardFrame = 0,
        ExtendedFrame = 1
    };

    // CAN ID class
    class CanId
    {
    public:
        CanId() : id_(0), frame_type_(FrameType::DATA), id_type_(StandardFrame) {}

        CanId(uint32_t id, uint8_t rtr, FrameType frame_type, CanIdType id_type)
            : id_(id), frame_type_(frame_type), id_type_(id_type)
        {
            (void)rtr; // Unused for now
        }

        uint32_t identifier() const { return id_; }
        FrameType frame_type() const { return frame_type_; }
        CanIdType id_type() const { return id_type_; }
        uint8_t length() const { return length_; }
        void set_length(uint8_t len) { length_ = len; }

        uint32_t get_raw_id() const
        {
            uint32_t raw_id = id_;
            if (id_type_ == ExtendedFrame)
            {
                raw_id |= CAN_EFF_FLAG;
            }
            if (frame_type_ == FrameType::REMOTE)
            {
                raw_id |= CAN_RTR_FLAG;
            }
            return raw_id;
        }

    private:
        uint32_t id_;
        FrameType frame_type_;
        CanIdType id_type_;
        uint8_t length_ = 0;
    };

    // Exception classes
    class SocketCanException : public std::runtime_error
    {
    public:
        explicit SocketCanException(const std::string &msg) : std::runtime_error(msg) {}
    };

    class SocketCanTimeout : public SocketCanException
    {
    public:
        explicit SocketCanTimeout(const std::string &msg) : SocketCanException(msg) {}
    };

    // CAN Sender
    class CanSender
    {
    public:
        explicit CanSender(const std::string &interface, bool enable_canfd = false)
            : interface_(interface), enable_canfd_(enable_canfd), socket_fd_(-1)
        {
            open_socket();
        }

        ~CanSender()
        {
            if (socket_fd_ >= 0)
            {
                close(socket_fd_);
            }
        }

        // Standard CAN send
        void send(const uint8_t *data, size_t len, const CanId &can_id)
        {
            struct can_frame frame;
            std::memset(&frame, 0, sizeof(frame));

            frame.can_id = can_id.get_raw_id();
            frame.can_dlc = len > 8 ? 8 : len;
            std::memcpy(frame.data, data, frame.can_dlc);

            ssize_t nbytes = write(socket_fd_, &frame, sizeof(frame));
            if (nbytes != sizeof(frame))
            {
                throw SocketCanException("Failed to send CAN frame: " + std::string(strerror(errno)));
            }
        }

        // CANFD send
        void send_fd(const uint8_t *data, size_t len, const CanId &can_id)
        {
            if (!enable_canfd_)
            {
                throw SocketCanException("CANFD not enabled");
            }

            struct canfd_frame frame;
            std::memset(&frame, 0, sizeof(frame));

            frame.can_id = can_id.get_raw_id();
            frame.len = len > 64 ? 64 : len;
            frame.flags = 0;//CANFD_BRS
            std::memcpy(frame.data, data, frame.len);

            ssize_t nbytes = write(socket_fd_, &frame, sizeof(frame));
            if (nbytes != sizeof(frame))
            {
                throw SocketCanException("Failed to send CANFD frame: " + std::string(strerror(errno)));
            }
        }

    private:
        void open_socket()
        {
            socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
            if (socket_fd_ < 0)
            {
                throw SocketCanException("Failed to create socket: " + std::string(strerror(errno)));
            }

            // Enable CANFD if requested
            if (enable_canfd_)
            {
                int enable = 1;
                if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0)
                {
                    close(socket_fd_);
                    throw SocketCanException("Failed to enable CANFD: " + std::string(strerror(errno)));
                }
            }

            // Bind to interface
            struct ifreq ifr;
            std::memset(&ifr, 0, sizeof(ifr));
            std::strncpy(ifr.ifr_name, interface_.c_str(), IFNAMSIZ - 1);

            if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0)
            {
                close(socket_fd_);
                throw SocketCanException("Failed to get interface index for '" + interface_ + "': " + std::string(strerror(errno)));
            }

            struct sockaddr_can addr;
            std::memset(&addr, 0, sizeof(addr));
            addr.can_family = AF_CAN;
            addr.can_ifindex = ifr.ifr_ifindex;

            if (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
            {
                close(socket_fd_);
                throw SocketCanException("Failed to bind socket to interface '" + interface_ + "': " + std::string(strerror(errno)));
            }
        }

        std::string interface_;
        bool enable_canfd_;
        int socket_fd_;
    };

    // CAN Receiver
    class CanReceiver
    {
    public:
        explicit CanReceiver(const std::string &interface, bool enable_canfd = false)
            : interface_(interface), enable_canfd_(enable_canfd), socket_fd_(-1)
        {
            open_socket();
        }

        ~CanReceiver()
        {
            if (socket_fd_ >= 0)
            {
                close(socket_fd_);
            }
        }

        // Standard CAN receive
        CanId receive(uint8_t *data, int timeout_ms = -1)
        {
            // For non-blocking sockets with timeout_ms=0, try read directly
            // For blocking or timeout > 0, use select to wait
            if (timeout_ms > 0 && !wait_for_data(timeout_ms))
            {
                throw SocketCanTimeout("Receive timeout");
            }

            struct can_frame frame;
            ssize_t nbytes = read(socket_fd_, &frame, sizeof(frame));

            if (nbytes < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    throw SocketCanTimeout("Resource temporarily unavailable");
                }
                throw SocketCanException("Failed to receive CAN frame: " + std::string(strerror(errno)));
            }

            if (nbytes != sizeof(frame))
            {
                throw SocketCanException("Incomplete CAN frame received");
            }

            std::memcpy(data, frame.data, frame.can_dlc);

            CanId can_id = parse_can_id(frame.can_id);
            can_id.set_length(frame.can_dlc);
            return can_id;
        }

        // CANFD receive
        CanId receive_fd(uint8_t *data, int timeout_ms = -1)
        {
            if (!enable_canfd_)
            {
                throw SocketCanException("CANFD not enabled");
            }

            // For non-blocking sockets with timeout_ms=0, try read directly
            // For blocking or timeout > 0, use select to wait
            if (timeout_ms > 0 && !wait_for_data(timeout_ms))
            {
                throw SocketCanTimeout("Receive timeout");
            }

            struct canfd_frame frame;
            std::memset(&frame, 0, sizeof(frame));

            ssize_t nbytes = read(socket_fd_, &frame, sizeof(frame));

            if (nbytes < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    throw SocketCanTimeout("Resource temporarily unavailable");
                }
                throw SocketCanException("Failed to receive CANFD frame: " + std::string(strerror(errno)));
            }

            if (nbytes < 8)
            {
                throw SocketCanException("Incomplete CANFD frame received: " + std::to_string(nbytes) + " bytes");
            }

            std::memcpy(data, frame.data, frame.len);

            CanId can_id = parse_can_id(frame.can_id);
            can_id.set_length(frame.len);
            return can_id;
        }

        int get_native_handle() const { return socket_fd_; }

        // Set CAN filters - mask=0 accepts all frames
        void set_filters(uint32_t filter_mask = 0x00000000)
        {
            struct can_filter rfilter;
            rfilter.can_id = 0x00000000;
            rfilter.can_mask = filter_mask;

            if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter)) < 0)
            {
                throw SocketCanException("Failed to set CAN filter: " + std::string(strerror(errno)));
            }
        }

    private:
        void open_socket()
        {
            socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
            if (socket_fd_ < 0)
            {
                throw SocketCanException("Failed to create socket: " + std::string(strerror(errno)));
            }

            // Enable CANFD if requested
            if (enable_canfd_)
            {
                int enable = 1;
                if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0)
                {
                    close(socket_fd_);
                    throw SocketCanException("Failed to enable CANFD: " + std::string(strerror(errno)));
                }
            }

            // Bind to interface
            struct ifreq ifr;
            std::memset(&ifr, 0, sizeof(ifr));
            std::strncpy(ifr.ifr_name, interface_.c_str(), IFNAMSIZ - 1);

            if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0)
            {
                close(socket_fd_);
                throw SocketCanException("Failed to get interface index for '" + interface_ + "': " + std::string(strerror(errno)));
            }

            struct sockaddr_can addr;
            std::memset(&addr, 0, sizeof(addr));
            addr.can_family = AF_CAN;
            addr.can_ifindex = ifr.ifr_ifindex;

            if (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
            {
                close(socket_fd_);
                throw SocketCanException("Failed to bind socket to interface '" + interface_ + "': " + std::string(strerror(errno)));
            }
        }

        bool wait_for_data(int timeout_ms)
        {
            fd_set read_fds;
            FD_ZERO(&read_fds);
            FD_SET(socket_fd_, &read_fds);

            struct timeval tv;
            tv.tv_sec = timeout_ms / 1000;
            tv.tv_usec = (timeout_ms % 1000) * 1000;

            int ret = select(socket_fd_ + 1, &read_fds, nullptr, nullptr, &tv);
            if (ret < 0)
            {
                throw SocketCanException("Select failed: " + std::string(strerror(errno)));
            }
            return ret > 0;
        }

        CanId parse_can_id(uint32_t raw_id)
        {
            // Check frame type flags
            CanIdType id_type = (raw_id & CAN_EFF_FLAG) ? ExtendedFrame : StandardFrame;
            FrameType frame_type = (raw_id & CAN_RTR_FLAG) ? FrameType::REMOTE : FrameType::DATA;

            // Extract actual ID by removing flags
            uint32_t id;
            if (id_type == ExtendedFrame)
            {
                id = raw_id & CAN_EFF_MASK;  // 29-bit extended frame mask: 0x1FFFFFFF
            }
            else
            {
                id = raw_id & CAN_SFF_MASK;  // 11-bit standard frame mask: 0x7FF
            }

            return CanId(id, 0, frame_type, id_type);
        }

        std::string interface_;
        bool enable_canfd_;
        int socket_fd_;
    };

} // namespace native_socketcan

#endif // __NATIVE_SOCKETCAN_HPP__
