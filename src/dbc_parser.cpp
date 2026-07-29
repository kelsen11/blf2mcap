#include "dbc_parser.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <sstream>
#include <iostream>

namespace can_parser {

DbcParser::DbcParser() = default;

DbcParser::~DbcParser() = default;

bool DbcParser::parse(const std::string& filepath) {
  std::ifstream file(filepath);
  if (!file.is_open()) {
    std::cerr << "Failed to open DBC file: " << filepath << std::endl;
    return false;
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return parseContent(buffer.str());
}

bool DbcParser::parseContent(const std::string& content) {
  messages_.clear();
  insertion_order_.clear();

  std::istringstream stream(content);
  std::string line;
  uint32_t current_msg_id = 0;

  while (std::getline(stream, line)) {
    trim(line);
    removeComment(line);

    if (line.empty()) continue;

    // Check for message definition: BO_ <id> <name>:
    if (line.rfind("BO_ ", 0) == 0) {
      uint32_t new_id = 0;
      if (parseMessageLine(line, new_id)) {
        current_msg_id = new_id;
        insertion_order_.push_back(new_id);
      }
    }
    // Check for signal definition: SG_ <name> :
    else if (line.rfind("SG_ ", 0) == 0 && current_msg_id != 0) {
      parseSignalLine(line, current_msg_id);
    }
  }

  return !messages_.empty();
}

const Message* DbcParser::getMessage(uint32_t can_id) const {
  auto it = messages_.find(can_id);
  if (it != messages_.end()) {
    return &it->second;
  }
  return nullptr;
}

std::vector<uint32_t> DbcParser::getKnownIds() const {
  std::vector<uint32_t> ids;
  ids.reserve(messages_.size());
  for (const auto& kv : messages_) {
    ids.push_back(kv.first);
  }
  return ids;
}

std::vector<std::string> DbcParser::getSignalNames(uint32_t can_id) const {
  auto it = messages_.find(can_id);
  if (it == messages_.end()) {
    return {};
  }
  std::vector<std::string> names;
  names.reserve(it->second.signals.size());
  for (const auto& sig : it->second.signals) {
    names.push_back(sig.name);
  }
  return names;
}

bool DbcParser::decode(uint32_t can_id, const uint8_t* data, uint8_t dlc,
                       std::map<std::string, double>& out_signals) const {
  const Message* msg = getMessage(can_id);
  if (!msg) {
    return false;
  }

  for (const auto& signal : msg->signals) {
    out_signals[signal.name] = signal.decode(data, dlc);
  }
  return true;
}

bool DbcParser::isKnownId(uint32_t can_id) const {
  return messages_.find(can_id) != messages_.end();
}

void DbcParser::trim(std::string& str) {
  // Trim leading/trailing whitespace
  str.erase(str.begin(),
            std::find_if(str.begin(), str.end(), [](unsigned char ch) {
              return !std::isspace(ch);
            }));
  str.erase(std::find_if(str.rbegin(), str.rend(),
                          [](unsigned char ch) { return !std::isspace(ch); })
                .base(),
            str.end());
}

void DbcParser::removeComment(std::string& line) {
  // Remove DBC comments (// or ;)
  auto pos = line.find(';');
  if (pos != std::string::npos) {
    line = line.substr(0, pos);
  }
  pos = line.find("//");
  if (pos != std::string::npos) {
    line = line.substr(0, pos);
  }
  trim(line);
}

bool DbcParser::parseMessageLine(const std::string& line, uint32_t& out_id) {
  // Format: BO_ <id> <name>:
  // Example: BO_ 256 VehicleSpeed: 8 Vector__XXX
  std::istringstream iss(line);
  std::string token;

  if (!(iss >> token) || token != "BO_") return false;
  if (!(iss >> token)) return false;

  uint32_t msg_id = parseHexOrDec(token);
  if (!(iss >> token)) return false;  // message name

  std::string msg_name = token;
  // Remove trailing colon if present
  if (!msg_name.empty() && msg_name.back() == ':') {
    msg_name.pop_back();
  }

  // Get DLC (number of bytes)
  uint8_t dlc = 8;
  iss >> dlc;  // Try to read DLC

  Message msg;
  msg.id = msg_id;
  msg.name = msg_name;
  msg.dlc = dlc;
  msg.is_extended_id = (msg_id > 0x7FF);

  messages_[msg_id] = msg;
  out_id = msg_id;
  return true;
}

bool DbcParser::parseSignalLine(const std::string& line, uint32_t msg_id) {
  // Format: SG_ <name> : <start>|<length>@<byte_order><sign> ( <factor> , <offset> ) [ <min> | <max> ] "<unit>" <receivers>
  //
  // Examples:
  // SG_ VehicleSpeed : 0|16@1+ (0.01,0) [0|655.35] "kmh"
  // SG_ MotorTorque : 8|16@1- (0.1,0) [-1000|1000] "Nm"  Motor
  // SG_ Signal1 M1 : 16|8@1+ (1,0) [0|1] "" Node1,Node2

  auto it = messages_.find(msg_id);
  if (it == messages_.end()) return false;

  std::istringstream iss(line);
  std::string token;

  if (!(iss >> token) || token != "SG_") return false;
  if (!(iss >> token)) return false;

  Signal signal;
  signal.name = token;

  // Skip multiplexer indicator if present (M1, M2, etc.)
  std::string next_token;
  while (iss >> next_token) {
    if (next_token == ":") break;
    if (next_token[0] == 'M' && next_token.size() > 1 && std::isdigit(next_token[1])) {
      // Multiplexed signal, skip
      continue;
    }
    // Unexpected token before colon - treat as part of signal name? Skip for now.
    // Reset and try again - the token might be the definition start
    // Re-read the rest by putting back the token
  }

  // Read the main definition: <start>|<length>@<byte_order><sign>
  if (!(iss >> token)) return false;

  // Parse start|length@byte_order+sign format
  size_t bar_pos = token.find('|');
  size_t at_pos = token.find('@');
  if (bar_pos == std::string::npos || at_pos == std::string::npos) {
    // Fallback: try <start>@<order><sign> format (no length)
    if (at_pos != std::string::npos) {
      signal.start_bit = static_cast<uint8_t>(std::stoi(token.substr(0, at_pos)));
      signal.length = 8;  // default
    } else {
      return false;
    }
  } else {
    signal.start_bit = static_cast<uint8_t>(std::stoi(token.substr(0, bar_pos)));
    signal.length = static_cast<uint8_t>(std::stoi(token.substr(bar_pos + 1, at_pos - bar_pos - 1)));
  }

  std::string byte_order_sign = token.substr(at_pos + 1);
  if (byte_order_sign.empty()) return false;

  // Last char is sign: + for unsigned, - for signed
  char sign_char = byte_order_sign.back();
  byte_order_sign.pop_back();
  signal.is_signed = (sign_char == '-');

  // Rest is byte order: 1 = little-endian (Intel), 0 = big-endian (Motorola)
  signal.is_big_endian = (byte_order_sign != "1");

  // Parse (factor, offset)
  if (!(iss >> token)) return false;
  // token should be like "(0.01,0)" or "(1,0)"
  size_t lpar = token.find('(');
  size_t comma = token.find(',');
  size_t rpar = token.find(')');
  if (lpar == std::string::npos || comma == std::string::npos ||
      rpar == std::string::npos) {
    // Fallback: try to find it in next token
    iss >> token;
    lpar = token.find('(');
    comma = token.find(',');
    rpar = token.find(')');
  }

  if (lpar != std::string::npos && comma != std::string::npos &&
      rpar != std::string::npos) {
    std::string factor_str = token.substr(lpar + 1, comma - lpar - 1);
    std::string offset_str = token.substr(comma + 1, rpar - comma - 1);
    signal.factor = std::stod(factor_str);
    signal.offset = std::stod(offset_str);
  } else {
    signal.factor = 1.0;
    signal.offset = 0.0;
  }

  // Parse [min | max]
  if (!(iss >> token)) return false;
  size_t lbrack = token.find('[');
  size_t pipe = token.find('|');
  size_t rbrack = token.find(']');
  if (lbrack == std::string::npos || pipe == std::string::npos ||
      rbrack == std::string::npos) {
    iss >> token;
    lbrack = token.find('[');
    pipe = token.find('|');
    rbrack = token.find(']');
  }

  if (lbrack != std::string::npos && pipe != std::string::npos &&
      rbrack != std::string::npos) {
    std::string min_str = token.substr(lbrack + 1, pipe - lbrack - 1);
    std::string max_str = token.substr(pipe + 1, rbrack - pipe - 1);
    signal.min_value = std::stod(min_str);
    signal.max_value = std::stod(max_str);
  } else {
    signal.min_value = 0;
    signal.max_value = 0;
  }

  // Parse "unit" - skip until we find a quoted token
  while (iss >> token) {
    size_t lquote = token.find('"');
    if (lquote != std::string::npos) {
      size_t rquote = token.find('"', lquote + 1);
      if (rquote != std::string::npos) {
        signal.unit = token.substr(lquote + 1, rquote - lquote - 1);
      }
      break;
    }
  }

  it->second.signals.push_back(signal);
  return true;
}

uint8_t DbcParser::charToHex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0;
}

uint64_t DbcParser::parseHexOrDec(const std::string& s) {
  if (s.empty()) return 0;
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    // Hex
    uint64_t val = 0;
    for (size_t i = 2; i < s.size(); ++i) {
      val = (val << 4) | charToHex(s[i]);
    }
    return val;
  }
  return std::stoull(s);
}

double Signal::decode(const uint8_t* data, uint8_t dlc) const {
  // Extract raw value from CAN data
  // DBC start_bit is the bit position from byte 0 (LSB of byte 0 = bit 0)
  // For Intel byte order (is_big_endian = false):
  //   start_bit is the LSB position of the signal
  // For Motorola byte order (is_big_endian = true):
  //   start_bit is the MSB position of the signal (counted from LSB of byte 0)

  if (length == 0 || length > 64) return 0;

  uint64_t raw_value = 0;

  if (!is_big_endian) {
    // Intel (little-endian) byte order
    // start_bit is LSB position, signals are stored LSB first
    if (start_bit / 8 >= dlc) return 0;

    for (uint8_t i = 0; i < length; ++i) {
      uint16_t bit_pos = static_cast<uint16_t>(start_bit) + i;
      if (bit_pos >= 64) break;
      uint8_t src_byte_idx = bit_pos / 8;
      uint8_t src_bit_idx = bit_pos % 8;
      if (src_byte_idx >= dlc) break;

      bool bit = (data[src_byte_idx] >> src_bit_idx) & 1;
      if (bit) {
        raw_value |= (1ULL << i);
      }
    }
  } else {
    // Motorola (big-endian) byte order
    // start_bit is the MSB position. In DBC, this is the position of the MSB
    // counted from the start of byte 0 in "sae" notation.
    //
    // DBC uses the "sae" Motorola convention:
    //   start_bit represents the bit position of the MSB when counting
    //   sequentially from the LSB of byte 0.
    //   Bits are read MSB-first.
    //
    // For length up to 8: signal stays within one byte
    // For longer: crosses byte boundaries with decreasing byte index

    if (start_bit >= 64) return 0;

    // We need to read 'length' bits starting at MSB at start_bit
    // In sae Motorola, byte_idx for bit position p is p / 8
    // and bit_idx within byte is 7 - (p % 8) for MSB-first reading
    // The signal continues with decreasing byte indices.

    uint8_t current_bit = start_bit;
    uint8_t bit_in_byte = start_bit % 8;  // 0-7
    int8_t byte_idx = start_bit / 8;       // 0-7

    for (uint8_t i = 0; i < length && i < 64; ++i) {
      if (byte_idx < 0 || byte_idx >= dlc) break;

      bool bit = (data[byte_idx] >> bit_in_byte) & 1;
      if (bit) {
        raw_value |= (1ULL << i);
      }

      // Move to next bit (in Motorola order, go to lower bit within byte,
      // then move to next lower byte)
      if (bit_in_byte == 0) {
        bit_in_byte = 7;
        byte_idx--;
      } else {
        bit_in_byte--;
      }
    }
  }

  // Apply factor and offset
  double result = static_cast<double>(raw_value) * factor + offset;

  // Handle signed values (sign-extend before applying factor)
  if (is_signed && length > 0) {
    uint64_t sign_bit = 1ULL << (length - 1);
    if (raw_value & sign_bit) {
      // Sign-extend to 64-bit signed
      uint64_t mask = ~((1ULL << length) - 1);
      int64_t signed_value = static_cast<int64_t>(raw_value | mask);
      result = static_cast<double>(signed_value) * factor + offset;
    }
  }

  return result;
}

void Signal::encode(double value, uint8_t* data, uint8_t& dlc) const {
  // Encoding not implemented in this basic version
  (void)value;
  (void)data;
  (void)dlc;
}

}  // namespace can_parser
