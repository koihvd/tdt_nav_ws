#ifndef SENTINEL_BRIDGE__SEASKY_HPP_
#define SENTINEL_BRIDGE__SEASKY_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace sentinel_bridge
{
namespace seasky
{

// ---- 协议常量, 与 WDU-Y-Crane-Sentry 的 seasky_protocol.h 对齐 ----
constexpr uint8_t kSof = 0xA5;
constexpr uint16_t kCmdAim = 0x0001;       // 上位机 -> MCU: 自瞄 (2 floats)
constexpr uint16_t kCmdFeedback = 0x0002;  // MCU -> 上位机: 姿态+底盘速度 (6 floats)
constexpr uint16_t kCmdChassis = 0x0003;   // 上位机 -> MCU: 底盘速度 (3 floats)
constexpr uint16_t kCmdGimbal = 0x0004;    // MCU -> 上位机: 云台相对底盘角度 (1 float, flags bit0 有效)
constexpr size_t kOffsetByte = 8;          // 帧头4 + cmd_id2 + flags2
constexpr uint16_t kMaxDataLen = 66;

// CRC8: SHT75 表, 多项式 0x31, 初值 0x00, 不反射, 无最终异或
inline uint8_t crc8(const uint8_t * p, size_t n)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < n; ++i) {
    crc ^= p[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1) ^ 0x31U)
                          : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

// CRC16: 反射多项式 0xA001 (即 0x8005 的反向), 初值 0xFFFF, 无最终异或
inline uint16_t crc16(const uint8_t * p, size_t n)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(p[i]);
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001U)
                       : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

/**
 * @brief 组帧。与固件的 get_protocol_send_data() 逐字节一致。
 *
 * 布局:
 *   [0]     0xA5
 *   [1..2]  data_length = 4*n + 2   (小端, 不含 cmd_id)
 *   [3]     crc8([0..2])
 *   [4..5]  cmd_id (小端)
 *   [6..7]  flags  (小端)
 *   [8..]   n 个 float (小端)
 *   [末2]   crc16(前面全部) (小端)
 */
inline std::vector<uint8_t> buildFrame(
  uint16_t cmd_id, uint16_t flags,
  const float * data, uint8_t float_count)
{
  const uint16_t data_len = static_cast<uint16_t>(float_count * 4U + 2U);
  std::vector<uint8_t> f(kOffsetByte + data_len, 0);

  f[0] = kSof;
  f[1] = static_cast<uint8_t>(data_len & 0xFFU);
  f[2] = static_cast<uint8_t>((data_len >> 8) & 0xFFU);
  f[3] = crc8(f.data(), 3);

  f[4] = static_cast<uint8_t>(cmd_id & 0xFFU);
  f[5] = static_cast<uint8_t>((cmd_id >> 8) & 0xFFU);
  f[6] = static_cast<uint8_t>(flags & 0xFFU);
  f[7] = static_cast<uint8_t>((flags >> 8) & 0xFFU);

  if (float_count > 0) {
    std::memcpy(f.data() + 8, data, static_cast<size_t>(float_count) * 4U);
  }

  const uint16_t c = crc16(f.data(), f.size() - 2U);
  f[f.size() - 2U] = static_cast<uint8_t>(c & 0xFFU);
  f[f.size() - 1U] = static_cast<uint8_t>((c >> 8) & 0xFFU);
  return f;
}

struct Frame
{
  uint16_t cmd_id{0};
  uint16_t flags{0};
  std::vector<float> data;
};

/**
 * @brief 流式解析器。串口数据会粘包/断包, 这里是"扫描 + 校验 + 回退一格"的写法。
 */
class Parser
{
public:
  void feed(const uint8_t * p, size_t n)
  {
    buf_.insert(buf_.end(), p, p + n);
    if (buf_.size() > 8192) {          // 防止垃圾数据把内存吃光
      buf_.erase(buf_.begin(), buf_.end() - 1024);
    }
  }

  bool next(Frame & out)
  {
    while (true) {
      // 1) 找帧头
      size_t i = 0;
      while (i < buf_.size() && buf_[i] != kSof) {
        ++i;
      }
      if (i > 0) {
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(i));
      }
      if (buf_.size() < kOffsetByte) {
        return false;
      }

      // 2) 读长度并做范围检查
      const uint16_t data_len = static_cast<uint16_t>(
        buf_[1] | (static_cast<uint16_t>(buf_[2]) << 8));
      if (data_len < 2 || data_len > kMaxDataLen) {
        buf_.erase(buf_.begin());      // 假帧头, 丢掉一格继续
        continue;
      }
      const size_t total = kOffsetByte + data_len;
      if (buf_.size() < total) {
        return false;                  // 还没收全
      }

      // 3) 两段校验
      const bool crc8_ok = (crc8(buf_.data(), 3) == buf_[3]);
      const uint16_t expect = crc16(buf_.data(), total - 2U);
      const uint16_t got = static_cast<uint16_t>(
        buf_[total - 2U] | (static_cast<uint16_t>(buf_[total - 1U]) << 8));
      if (!crc8_ok || expect != got) {
        ++crc_errors_;
        buf_.erase(buf_.begin());
        continue;
      }

      // 4) 解包
      out.cmd_id = static_cast<uint16_t>(
        buf_[4] | (static_cast<uint16_t>(buf_[5]) << 8));
      out.flags = static_cast<uint16_t>(
        buf_[6] | (static_cast<uint16_t>(buf_[7]) << 8));
      const size_t n_float = (data_len - 2U) / 4U;
      out.data.resize(n_float);
      if (n_float > 0) {
        std::memcpy(out.data.data(), buf_.data() + 8, n_float * 4U);
      }
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(total));
      return true;
    }
  }

  uint32_t crcErrors() const {return crc_errors_;}
  void resetErrors() {crc_errors_ = 0;}

private:
  std::vector<uint8_t> buf_;
  uint32_t crc_errors_{0};
};

}  // namespace seasky
}  // namespace sentinel_bridge

#endif  // SENTINEL_BRIDGE__SEASKY_HPP_
