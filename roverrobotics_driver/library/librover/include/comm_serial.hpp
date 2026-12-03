#pragma once
#include "comm_base.hpp"

namespace RoverRobotics {
class CommSerial;
}
class RoverRobotics::CommSerial : public RoverRobotics::CommBase {
 public:
  /*
   * @brief Constructor For Serial Communication
   * This contructor accepts a serial device path, a callback function for
   * reading from the serial device and a std::vector<uint32_t> for settings.
   * Callback funcion is automatically started as a thread inside this
   * contructor
   *
   * @param device the device path
   * @param callbackfunction
   * @param settings
   */
  CommSerial(const char *device, std::function<void(std::vector<uint8_t>)>,
             std::vector<uint8_t>);
  /*
   * @brief Stops and joins the read thread, then closes the port
   */
  ~CommSerial();
  /*
   * @brief Write data to Serial Device
   * by accepting a vector of unsigned int 32 and convert it to a byte stream
   * @param msg message to convert and write to device
   */
  void write_to_device(std::vector<uint8_t> msg);
  /*
   * @brief Read data from Serial Device
   * by reading the current device buffer then convert to a vector of unsigned
   * int 32. Waits at most POLL_MS_ per pass, so it never blocks shutdown, and
   * reopens the port after a hard error (USB unplug).
   * @param callback to process the unsigned int 32.
   */
  void read_device_loop(std::function<void(std::vector<uint8_t>)>);
  /*
   * @brief Check if Serial device is still connected by check the state of the
   * file descriptor
   * @return bool file descriptor state
   */
  bool is_connected();
  /* the port is open (false after a hang-up until it is reopened) */
  bool port_open() const { return serial_port_ >= 0; }
  /* times the port was closed after a hang-up or read error (USB unplug) */
  unsigned long port_losses() const { return port_losses_; }

 private:
  /* open and configure the port; -1 on failure */
  int open_port();
  void close_port();
  std::mutex serial_write_mutex_;
  std::string device_;
  int baud_;
  int read_size_;
  std::atomic<int> serial_port_{-1};
  std::atomic<bool> is_connected_;
  std::atomic<bool> running_{true};
  std::atomic<unsigned long> port_losses_{0};
  std::thread serial_read_thread_;
  const int TIMEOUT_MS_ = 1000; //1 sec timeout
  const int POLL_MS_ = 100;
  const int REOPEN_MS_ = 500;
  /* longest a write waits for room in a full output buffer, in total */
  const int WRITE_WAIT_MS_ = 20;
};
