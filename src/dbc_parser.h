#ifndef DBC_PARSER_H
#define DBC_PARSER_H

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace can_parser {

// Signal definition from DBC
struct Signal {
  std::string name;
  uint8_t start_bit;
  uint8_t length;
  bool is_big_endian;  // false = Intel (little-endian), true = Motorola (big-endian)
  bool is_signed;
  double factor;
  double offset;
  double min_value;
  double max_value;
  std::string unit;

  double decode(const uint8_t* data, uint8_t dlc) const;
  void encode(double value, uint8_t* data, uint8_t& dlc) const;
};

// Message definition from DBC
struct Message {
  uint32_t id;
  std::string name;
  uint8_t dlc;
  std::vector<Signal> signals;

  bool is_extended_id;
};

// DBC file parser
class DbcParser {
 public:
  DbcParser();
  ~DbcParser();

  // Parse DBC file
  bool parse(const std::string& filepath);

  // Parse DBC content from string
  bool parseContent(const std::string& content);

  // Get message by CAN ID
  const Message* getMessage(uint32_t can_id) const;

  // Get all known message IDs
  std::vector<uint32_t> getKnownIds() const;

  // Get signal names for a CAN ID (used to build per-channel MCAP schemas).
  // Returns the list of signal names, or empty if the ID is unknown.
  std::vector<std::string> getSignalNames(uint32_t can_id) const;

  // Decode raw CAN data using DBC definition
  // Returns true if decoding was successful
  bool decode(uint32_t can_id, const uint8_t* data, uint8_t dlc,
              std::map<std::string, double>& out_signals) const;

  // Check if CAN ID is known
  bool isKnownId(uint32_t can_id) const;

 private:
  std::unordered_map<uint32_t, Message> messages_;
  std::vector<uint32_t> insertion_order_;  // Track insertion order for SG_ parsing

  // Internal parsing helpers
  void trim(std::string& str);
  void removeComment(std::string& line);
  bool parseMessageLine(const std::string& line, uint32_t& out_id);
  bool parseSignalLine(const std::string& line, uint32_t msg_id);
  static uint8_t charToHex(char c);
  static uint64_t parseHexOrDec(const std::string& s);
};

}  // namespace can_parser

#endif  // DBC_PARSER_H
