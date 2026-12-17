#ifndef DIFFDRIVE_ESP32__ESP32_COMMS_HPP
#define DIFFDRIVE_ESP32__ESP32_COMMS_HPP

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

class ArduinoComms
{
public:
  ArduinoComms() = default;
  ~ArduinoComms() { disconnect(); }

  // host = IP ESP32, port = TCP port (vd 8888). Ném exception nếu lần đầu thất bại.
  void connect(const std::string &host, int32_t port, int32_t timeout_ms)
  {
    host_ = host;
    port_ = port;
    timeout_ms_ = timeout_ms;
    std::string err;
    if (!try_connect(err))
      throw std::runtime_error(err);
  }

  void disconnect()
  {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
    rx_buf_.clear();
  }

  bool connected() const { return fd_ >= 0; }

  std::string send_msg(const std::string &msg_to_send, bool print_output = true)
  {
    std::string response;

    // Tự reconnect (tối đa mỗi 2 giây)
    if (fd_ < 0)
    {
      auto now = std::chrono::steady_clock::now();
      if (now - last_retry_ < std::chrono::seconds(2)) return response;
      last_retry_ = now;
      std::string err;
      if (!try_connect(err))
      {
        std::cerr << "Reconnect failed: " << err << std::endl;
        return response;
      }
      std::cout << "Reconnected to " << host_ << ":" << port_ << std::endl;
    }

    // Xả dữ liệu cũ (phản hồi đến trễ) để khỏi lệch cặp lệnh/phản hồi
    rx_buf_.clear();
    {
      char tmp[256];
      while (::recv(fd_, tmp, sizeof(tmp), MSG_DONTWAIT) > 0) {}
    }

    // Gửi hết
    size_t sent = 0;
    while (sent < msg_to_send.size())
    {
      ssize_t n = ::send(fd_, msg_to_send.data() + sent, msg_to_send.size() - sent, MSG_NOSIGNAL);
      if (n <= 0)
      {
        std::cerr << "send failed, closing socket" << std::endl;
        disconnect();
        return response;
      }
      sent += n;
    }

    // Đọc tới '\n' có timeout
    while (true)
    {
      size_t pos = rx_buf_.find('\n');
      if (pos != std::string::npos)
      {
        response = rx_buf_.substr(0, pos + 1);
        rx_buf_.erase(0, pos + 1);
        break;
      }

      pollfd pfd{fd_, POLLIN, 0};
      int r = ::poll(&pfd, 1, timeout_ms_);
      if (r == 0)
      {
        std::cerr << "Read timed out, using partial data" << std::endl;
        response = rx_buf_;
        rx_buf_.clear();
        break;
      }
      if (r < 0)
      {
        if (errno == EINTR) continue;
        disconnect();
        break;
      }

      char buf[256];
      ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
      if (n <= 0)
      {
        std::cerr << "Connection closed by ESP32" << std::endl;
        disconnect();
        break;
      }
      rx_buf_.append(buf, n);
    }

    if (print_output)
    {
      std::string d = msg_to_send;
      d.erase(std::remove(d.begin(), d.end(), '\r'), d.end());
      std::cout << "Sent: " << d << "  Recv: " << response << std::endl;
    }
    return response;
  }

  void send_empty_msg()
  {
    send_msg("\r");
  }

  void read_encoder_values(int64_t &val_1, int64_t &val_2)
  {
    std::string response = send_msg("e\r", true); // neu dung encoder bo false

    std::string delimiter = " ";
    size_t del_pos = response.find(delimiter);

    if (del_pos == std::string::npos)
    {
      std::cerr << "Invalid encoder response : " << response << std::endl;
      return;
    }

    try
    {
      std::string token_1 = response.substr(0, del_pos);

      if (token_1.empty())
      {
        std::cerr << "Invalid encoder response, first token is empty: " << response << std::endl;
        return;
      }

      if (response.length() <= (del_pos + delimiter.length()))
      {
        std::cerr << "Invalid encoder response, second token is missing: " << response << std::endl;
        return;
      }

      std::string token_2 = response.substr(del_pos + delimiter.length());
      token_2.erase(std::remove(token_2.begin(), token_2.end(), '\r'), token_2.end());

      val_1 = std::atoll(token_1.c_str());
      val_2 = std::atoll(token_2.c_str());
      // std::cout << "Encoder Counts: " << val_1 << " " << val_2 << std::endl;
    }
    catch (const std::exception &e)
    {
      static int error_count = 0;
      if (error_count++ % 50 == 0)
      {
        std::cerr << "[Comms Error] Parsing failed: " << e.what()
                  << " | Raw Response: " << response << std::endl;
      }
    }
    catch (...)
    {
      std::cerr << "[Comms Error] Unknown critical failure in parsing." << std::endl;
    }
  }

  void set_motor_values(float val_1, float val_2)
  {
    std::stringstream ss;
    ss << "m " << val_1 << " " << val_2 << "\r";
    send_msg(ss.str());
  }

  void set_pid_values_l(float k_p, float k_i, float k_d)
  {
    std::stringstream ss;
    ss << "l " << k_p << " " << k_i << " " << k_d << "\r";
    send_msg(ss.str());
  }

  void set_pid_values_r(float k_p, float k_i, float k_d)
  {
    std::stringstream ss;
    ss << "n " << k_p << " " << k_i << " " << k_d << "\r";
    send_msg(ss.str());
  }

private:
  bool try_connect(std::string &err)
  {
    disconnect();

    addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host_.c_str(), std::to_string(port_).c_str(), &hints, &res) != 0)
    {
      err = "Cannot resolve " + host_;
      return false;
    }

    fd_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd_ < 0)
    {
      freeaddrinfo(res);
      err = "socket() failed";
      return false;
    }

    // SO_SNDTIMEO cũng áp dụng cho connect() trên Linux
    timeval tv{};
    tv.tv_sec = timeout_ms_ / 1000;
    tv.tv_usec = (timeout_ms_ % 1000) * 1000;
    setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    if (::connect(fd_, res->ai_addr, res->ai_addrlen) != 0)
    {
      err = std::string("connect() failed: ") + strerror(errno);
      freeaddrinfo(res);
      disconnect();
      return false;
    }
    freeaddrinfo(res);

    int one = 1;
    setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));  // tắt Nagle
    return true;
  }

  int fd_ = -1;
  int timeout_ms_ = 200;
  int32_t port_ = 8888;
  std::string host_;
  std::string rx_buf_;
  std::chrono::steady_clock::time_point last_retry_{};
};

#endif // DIFFDRIVE_ESP32__ESP32_COMMS_HPP