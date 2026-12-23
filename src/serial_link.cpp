#include "serial_link.hpp"

#include <asio/write.hpp>
#include <libserialport.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/ioctl.h>
#include <termios.h>
#endif

#include <array>
#include <cerrno>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <system_error>

namespace rp2350_steering
{
namespace
{
using namespace std::chrono_literals;

// Run one operation on the ROS executor thread. Drain a cancellation before
// returning because both the operation's buffer and completion state are local.
template<class Start>
std::size_t transfer(
  asio::io_context & io, asio::serial_port & port,
  std::chrono::milliseconds timeout, Start start)
{
  bool complete = false;
  asio::error_code result;
  std::size_t transferred = 0;
  io.restart();
  start([&](const asio::error_code & error, std::size_t size) {
    result = error;
    transferred = size;
    complete = true;
  });
  io.run_for(timeout);
  if (!complete) {
    asio::error_code cancel_error;
    port.cancel(cancel_error);
    if (cancel_error) {
      asio::error_code close_error;
      port.close(close_error);
    }
    io.restart();
    io.run();
    if (!cancel_error && result == asio::error::operation_aborted) {
      return transferred;
    }
  }
  if (result) {
    throw std::system_error(result);
  }
  return transferred;
}

void prepare_usb_cdc(asio::serial_port::native_handle_type handle)
{
#ifdef _WIN32
  if (!EscapeCommFunction(handle, SETDTR) || !PurgeComm(handle, PURGE_RXCLEAR)) {
    throw std::system_error(GetLastError(), std::system_category(), "Prepare USB CDC port");
  }
#else
  // Pico SDK USB CDC uses DTR to determine whether the host has connected.
  int dtr = TIOCM_DTR;
  if (ioctl(handle, TIOCMBIS, &dtr) < 0 && errno != ENOTTY && errno != EINVAL) {
    throw std::system_error(errno, std::generic_category(), "Set DTR");
  }
  if (tcflush(handle, TCIFLUSH) < 0) {
    throw std::system_error(errno, std::generic_category(), "Flush serial input");
  }
#endif
}
}  // namespace

std::string find_steering_port()
{
  sp_port ** ports = nullptr;
  if (sp_list_ports(&ports) != SP_OK) {
    throw std::runtime_error("Unable to enumerate USB CDC ports");
  }
  const std::unique_ptr<sp_port *, decltype(&sp_free_port_list)> port_list(
    ports, sp_free_port_list);

  std::string selected;
  for (auto port = port_list.get(); *port != nullptr; ++port) {
    int vid = 0;
    int pid = 0;
    if (sp_get_port_usb_vid_pid(*port, &vid, &pid) != SP_OK || vid != 0x2e8a || pid != 0x0009) {
      continue;
    }
    if (!selected.empty()) {
      throw std::runtime_error("Multiple Pico CDC ports found. Set serial_port explicitly.");
    }
    selected = sp_get_port_name(*port);
  }
  if (selected.empty()) {
    throw std::runtime_error("No RP2350 steering USB CDC port found");
  }
  return selected;
}

void SerialLink::open(const std::string & device)
{
  port_.open(device);
  using Options = asio::serial_port_base;
  port_.set_option(Options::baud_rate(115200));
  port_.set_option(Options::character_size(8));
  port_.set_option(Options::parity(Options::parity::none));
  port_.set_option(Options::stop_bits(Options::stop_bits::one));
  port_.set_option(Options::flow_control(Options::flow_control::none));
  prepare_usb_cdc(port_.native_handle());
}

bool SerialLink::is_open() const
{
  return port_.is_open();
}

void SerialLink::close() noexcept
{
  asio::error_code error;
  port_.close(error);
}

void SerialLink::write(std::string_view frame)
{
  const auto size = transfer(io_, port_, 20ms, [&](auto handler) {
    asio::async_write(port_, asio::buffer(frame.data(), frame.size()), handler);
  });
  if (size != frame.size()) {
    throw std::runtime_error("Incomplete steering frame");
  }
}

std::string SerialLink::read_available()
{
  std::array<char, 64> buffer{};
  const auto size = transfer(io_, port_, 1ms, [&](auto handler) {
    port_.async_read_some(asio::buffer(buffer), handler);
  });
  return std::string(buffer.data(), size);
}

}  // namespace rp2350_steering
