#pragma once

#include <asio/io_context.hpp>
#include <asio/serial_port.hpp>

#include <string>
#include <string_view>

namespace rp2350_steering
{

std::string find_steering_port();

class SerialLink
{
public:
  void open(const std::string & device);
  bool is_open() const;
  void close() noexcept;
  void write(std::string_view frame);
  std::string read_available();

private:
  asio::io_context io_;
  asio::serial_port port_{io_};
};

}  // namespace rp2350_steering
