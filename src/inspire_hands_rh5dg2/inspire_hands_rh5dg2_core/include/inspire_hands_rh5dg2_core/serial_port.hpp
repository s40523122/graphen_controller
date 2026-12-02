#ifndef INSPIRE_HANDS_RH5DG2_CORE__SERIAL_PORT_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__SERIAL_PORT_HPP_

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace inspire_hands_rh5dg2 {

// termios serial port 的 RAII 包裝：raw 模式、8N1、無流量控制。
// read() 以 poll() 等待資料並帶逾時。非 thread-safe：由 HandDriver 的單一 thread 使用。
class SerialPort {
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // baudrate 必須通過 is_supported_baudrate()；失敗時回傳 false，原因見 last_error()
  bool open(const std::string & device, int baudrate);
  void close();
  bool is_open() const {return fd_ >= 0;}

  // 回傳讀到的 byte 數；逾時回傳 0；錯誤回傳 -1
  ssize_t read(uint8_t * buffer, size_t size, int timeout_ms);

  // 寫入全部資料；失敗回傳 false
  bool write_all(const uint8_t * data, size_t size);

  // 丟棄尚未讀取的輸入（送出新請求前清掉前一次逾時後才到的回應）
  void flush_input();

  const std::string & last_error() const {return last_error_;}

private:
  int fd_{-1};
  std::string last_error_;
};

}  // namespace inspire_hands_rh5dg2

#endif  // INSPIRE_HANDS_RH5DG2_CORE__SERIAL_PORT_HPP_
