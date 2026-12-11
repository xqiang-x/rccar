#pragma once
#include <string>

namespace rc {
namespace ws {

// 握手：从 HTTP 请求头提取 Sec-WebSocket-Key；生成 101 响应
bool parseHandshakeKey(const std::string& http, std::string& key);
std::string handshakeResponse(const std::string& key);

enum class FrameType { TEXT, BINARY, CLOSE, PING, PONG, OTHER };

// 返回消耗的字节数；0=数据不完整；-1=协议错误
int decodeFrame(const std::string& buf, FrameType& type, std::string& payload);
std::string encodeFrame(FrameType type, const std::string& payload);
inline std::string encodeText(const std::string& payload) {
  return encodeFrame(FrameType::TEXT, payload);
}

}  // namespace ws
}  // namespace rc