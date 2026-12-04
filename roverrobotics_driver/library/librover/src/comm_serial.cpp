#include "comm_serial.hpp"

#include <poll.h>

namespace RoverRobotics {
CommSerial::CommSerial(const char *device,
                       std::function<void(std::vector<uint8_t>)> parsefunction,
                       std::vector<uint8_t> setting) {
  device_ = device;
  baud_ =
      (setting[0] << 24) + (setting[1] << 16) + (setting[2] << 8) + setting[3];
  read_size_ = (int)setting[4];
  serial_port_ = open_port();
  if (serial_port_ < 0) {
    throw(-1);
    return;
  }
  is_connected_ = false;
  serial_read_thread_ = std::thread(
      [this, parsefunction]() { this->read_device_loop(parsefunction); });
}

CommSerial::~CommSerial() {
  running_ = false;
  if (serial_read_thread_.joinable()) serial_read_thread_.join();
  close_port();
}

int CommSerial::open_port() {
  // open serial port at specified port. Non-blocking so a full output buffer
  // can never stall a writer (and with it shutdown); reads wait in poll().
  int fd = open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    return -1;
  }

  struct termios tty;
  if (tcgetattr(fd, &tty) != 0) {
    std::cerr << "error";
    close(fd);
    return -1;
  }
  tty.c_cflag &= ~PARENB;  // Clear parity bit, disabling parity (most common)
  tty.c_cflag &= ~CSTOPB;  // Clear stop field, only one stop bit used in
                           // communication (most common)
  tty.c_cflag &= ~CSIZE;   // Clear all bits that set the data size tty.c_cflag
  tty.c_cflag |= CS8;      // |= CS8; // 8 bits per byte (most common)

  tty.c_cflag &=
      ~CRTSCTS;  // Disable RTS/CTS hardware flow control (most common)
  tty.c_cflag |=
      CREAD | CLOCAL;  // Turn on READ & ignore ctrl lines (CLOCAL = 1)

  tty.c_lflag &= ~ICANON;
  tty.c_lflag &= ~ECHO;    // Disable echo
  tty.c_lflag &= ~ECHOE;   // Disable erasure
  tty.c_lflag &= ~ECHONL;  // Disable new-line echo
  tty.c_lflag &= ~ISIG;    // Disable interpretation of INTR, QUIT and SUSP
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);  // Turn off s/w flow ctrl
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR |
                   ICRNL);  // Disable any special handling of received bytes

  tty.c_oflag &= ~OPOST;  // Prevent special interpretation of output bytes
                          // (e.g. newline chars)
  tty.c_oflag &=
      ~ONLCR;  // Prevent conversion of newline to carriage return/line feed

  tty.c_cc[VTIME] = 0;  // remove wait time
  tty.c_cc[VMIN] = 0;   // never wait for a byte count; poll() does the waiting

  // Set in/out baud rate
  cfsetispeed(&tty, baud_);
  cfsetospeed(&tty, baud_);
  // Save tty settings, also checking for error
  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    std::cerr << "error saving tty settings";
    close(fd);
    return -1;
  }
  return fd;
}

void CommSerial::close_port() {
  int fd;
  {
    // only the handover is under the lock: close() on a tty can wait for
    // unsent output, and the writer must never wait behind that
    std::lock_guard<std::mutex> lock(serial_write_mutex_);
    fd = serial_port_.exchange(-1);
  }
  if (fd >= 0) {
    tcflush(fd, TCOFLUSH);  // nothing left for close() to drain
    close(fd);
  }
}

static SerialWriteResult serial_write_some(int fd, const uint8_t *data, size_t len,
                                           int wait_ms, size_t &done);

SerialWriteResult serial_write_all(int fd, const uint8_t *data, size_t len, int wait_ms) {
  size_t done = 0;
  const SerialWriteResult r = serial_write_some(fd, data, len, wait_ms, done);
  // part of the frame is queued: discard the unsent output, so the next frame
  // does not follow a fragment of this one
  if (r != SerialWriteResult::OK && done > 0 && done < len) tcflush(fd, TCOFLUSH);
  return r;
}

static SerialWriteResult serial_write_some(int fd, const uint8_t *data, size_t len,
                                           int wait_ms, size_t &done) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(wait_ms);
  done = 0;
  while (done < len) {
    ssize_t n = write(fd, data + done, len - done);
    if (n > 0) {
      done += n;
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return SerialWriteResult::ERROR;
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                          deadline - std::chrono::steady_clock::now())
                          .count();
    if (left <= 0) return SerialWriteResult::TIMEOUT;
    struct pollfd pfd = {fd, POLLOUT, 0};
    const int ready = poll(&pfd, 1, static_cast<int>(left));
    if (ready == 0) return SerialWriteResult::TIMEOUT;
    if (ready < 0) return SerialWriteResult::ERROR;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return SerialWriteResult::ERROR;
  }
  return SerialWriteResult::OK;
}

void CommSerial::write_to_device(std::vector<uint8_t> msg) {
  std::lock_guard<std::mutex> lock(serial_write_mutex_);
  const int fd = serial_port_;
  // port closed after a hang-up: not counted here (port_open() / port_losses())
  if (fd < 0) return;
  // never blocks: the fd is O_NONBLOCK and a full output buffer gets at most
  // WRITE_WAIT_MS_ in total, after which the rest of the message is dropped
  // and counted
  switch (serial_write_all(fd, msg.data(), msg.size(), WRITE_WAIT_MS_)) {
    case SerialWriteResult::OK:
      break;
    case SerialWriteResult::ERROR:
      tx_write_errors_++;
      tx_dropped_++;
      break;
    case SerialWriteResult::TIMEOUT:
      tx_dropped_++;
      break;
  }
}

void CommSerial::read_device_loop(
    std::function<void(std::vector<uint8_t>)> parsefunction) {
  auto time_last = std::chrono::steady_clock::now();
  auto last_reopen = time_last;
  std::vector<uint8_t> read_buf(read_size_);
  while (running_) {
    auto time_now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(time_now -
                                                              time_last)
            .count() > TIMEOUT_MS_) {
      is_connected_ = false;
    }
    int fd = serial_port_;
    if (fd < 0) {
      // port lost: retry the open at a slow rate instead of spinning
      std::this_thread::sleep_for(std::chrono::milliseconds(POLL_MS_));
      if (std::chrono::steady_clock::now() - last_reopen >=
          std::chrono::milliseconds(REOPEN_MS_)) {
        last_reopen = std::chrono::steady_clock::now();
        int new_fd = open_port();
        if (new_fd >= 0) {
          std::lock_guard<std::mutex> lock(serial_write_mutex_);
          serial_port_ = new_fd;
          std::cerr << "serial port " << device_ << " reopened" << std::endl;
        }
      }
      continue;
    }
    struct pollfd pfd = {fd, POLLIN, 0};
    int ready = poll(&pfd, 1, POLL_MS_);
    if (ready < 0) {
      if (errno != EINTR)
        std::this_thread::sleep_for(std::chrono::milliseconds(POLL_MS_));
      continue;
    }
    if (ready == 0) continue;  // timeout: nothing to read
    int num_bytes = -1;
    const char *reason = "hang-up";
    if (pfd.revents & POLLIN) {
      num_bytes = read(fd, read_buf.data(), read_size_);
      if (num_bytes < 0 && (errno == EAGAIN || errno == EINTR)) continue;
      if (num_bytes < 0) reason = strerror(errno);
    }
    if (num_bytes <= 0) {
      // hang-up, error, or EOF: the device went away. Close it and let the
      // loop above reopen it once it is back.
      std::cerr << "serial port " << device_ << " lost: " << reason
                << std::endl;
      close_port();
      port_losses_++;
      is_connected_ = false;
      last_reopen = std::chrono::steady_clock::now();
      continue;
    }
    is_connected_ = true;
    time_last = std::chrono::steady_clock::now();
    parsefunction(std::vector<uint8_t>(read_buf.begin(),
                                       read_buf.begin() + num_bytes));
  }
}

bool CommSerial::is_connected() { return (is_connected_); }

}  // namespace RoverRobotics
