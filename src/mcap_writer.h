#ifndef MCAP_WRITER_H
#define MCAP_WRITER_H

#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace can_mcap {

// CAN message data for writing to MCAP
struct CanFrame {
  uint32_t can_id;
  uint8_t channel;
  bool is_extended;
  bool is_fd;
  bool is_tx;
  bool is_rtr;
  uint8_t dlc;
  const uint8_t* data;
  uint64_t timestamp_ns;
  std::string message_name;
  std::map<std::string, double> signals;
};

// MCAP writer for CAN data - direct MCAP file writer
// Creates channels per CAN ID depending on options:
//   /can/<message_name>/<can_id_hex>/raw     : raw CAN data        (only if --with-raw)
//   /can/<message_name>/<can_id_hex>/decoded : decoded signal values (only if --with-raw is off, default)
//
// The writer can be configured before any channel is registered to skip
// creating raw channels (default), or to keep both.
//
// Output structure (per MCAP spec) to make the file properly indexed:
//   [ Magic ]
//   [ Header ]
//   [ Schema records (raw, decoded) ]   - duplicated again in summary
//   [ Channel records ]                 - duplicated again in summary
//   [ Chunk record containing all messages ]
//   [ DataEnd ]
//   [ Summary: Statistics + duplicate Schemas + duplicate Channels + ChunkIndex ]
//   [ SummaryOffset: empty (no extra groups) ]
//   [ Footer (with summary_start, summary_offset_start) ]
//   [ Magic ]
class McapWriter {
 public:
  McapWriter();
  ~McapWriter();

  // Open MCAP file for writing
  bool open(const std::string& filepath,
            const std::string& compression = "none");

  // Configure whether raw CAN frames will be written. When false (default)
  // registerCanId() will only create the decoded channel; writeRawFrame() is
  // still allowed and will lazily register the raw channel on demand.
  void setWithRaw(bool with_raw) { enable_raw_ = with_raw; }

  // Close the MCAP file
  void close();

  // Register a CAN message ID with its name and optional signal names.
  // If signal_names is provided and non-empty, a per-channel schema with those
  // signals as explicit properties is created for the decoded channel, enabling
  // Lichtblick/Foxglove to recognize each signal as a plottable field.
  void registerCanId(uint32_t can_id, const std::string& message_name,
                     bool is_extended = false,
                     const std::vector<std::string>& signal_names = {});

  // Register only the raw channel for a CAN ID. Used by writeRawFrame() when the
  // raw channel hasn't been created yet (lazy registration for --with-raw mode).
  void registerRawChannel(uint32_t can_id, const std::string& message_name,
                          bool is_extended);

  // Write a raw CAN frame (no signal decoding)
  bool writeRawFrame(const CanFrame& frame);

  // Write a decoded CAN frame with signal values
  bool writeDecodedFrame(const CanFrame& frame);

  // Get statistics
  uint64_t getMessageCount() const { return message_count_; }
  uint64_t getErrorCount() const { return error_count_; }
  uint16_t getChannelCount() const {
    return static_cast<uint16_t>(raw_channels_.size() + decoded_channels_.size());
  }

  // Check if file is open
  bool isOpen() const { return file_.is_open(); }

 private:
  struct ChannelInfo {
    uint16_t id;
    uint16_t schema_id;  // which schema this channel uses
    std::string topic;
    std::string summary_body;
    std::vector<std::pair<uint64_t, uint64_t>> message_index;
  };

  struct SchemaInfo {
    uint16_t id;
    std::string name;
    std::string summary_body;
  };

  // Serialize a CAN frame (raw) to JSON
  std::string serializeRawToJson(const CanFrame& frame);

  // Serialize decoded signals to JSON (flat object)
  std::string serializeDecodedToJson(const CanFrame& frame);

  // Write a single MCAP record (opcode + length + body) to the chunk buffer.
  // Returns the offset of the body start within the chunk buffer.
  size_t writeRecordToChunk(uint8_t opcode, const std::string& body);

  // Write a Message record into the in-memory chunk buffer
  bool writeMessageToChunk(ChannelInfo& channel, uint64_t log_time,
                           uint64_t publish_time, const std::string& data);

  // Write a string with prefix length (helper for record bodies)
  void writeStringBody(const std::string& s, std::string& body);

  // Write a map of key-value pairs (helper for record bodies).
  // Per MCAP spec, the prefix is the total byte size of all entries,
  // NOT the entry count. (See mcap.ksy `map_str_str`.)
  void writeMetadataBody(const std::unordered_map<std::string, std::string>& map,
                         std::string& body);

  // Low-level binary write helpers (for direct file writes)
  void writeUint64(uint64_t value);
  void writeUint32(uint32_t value);
  void writeUint16(uint16_t value);
  void writeUint8(uint8_t value);

  // Write a magic header/footer (8 bytes)
  void writeMagic();

  // Build the raw_schema summary body (id + name + encoding + data)
  std::string buildSchemaBody(uint16_t id, const std::string& name,
                              const std::string& encoding, const std::string& data);

  // Build a channel summary body (id + schema_id + topic + encoding + metadata)
  std::string buildChannelBody(uint16_t id, uint16_t schema_id,
                               const std::string& topic, const std::string& encoding,
                               const std::unordered_map<std::string, std::string>& metadata);

  // Build a per-channel decoded schema body (id + name + encoding + data).
  // The JSON lists the fixed fields and every DBC signal name as an explicit
  // "properties" entry so Lichtblick/Foxglove can show each signal as a field.
  std::string buildDecodedSchemaBody(
      uint16_t id, uint32_t can_id, const std::string& message_name,
      const std::vector<std::string>& signal_names);

  std::ofstream file_;
  std::unordered_map<uint32_t, ChannelInfo> raw_channels_;
  std::unordered_map<uint32_t, ChannelInfo> decoded_channels_;
  // Per-CAN-ID decoded schemas. Each decoded channel gets its own schema so
  // Lichtblick can see each signal as an explicit field (via schema properties).
  std::unordered_map<uint32_t, SchemaInfo> decoded_schemas_;
  // Shared raw schema (all raw channels share the same schema).
  SchemaInfo raw_schema_info_;

  // If true, registerCanId() will create both raw and decoded channels and
  // writeRawFrame() can be used. If false (default), only decoded channels
  // are created eagerly and writeRawFrame() will lazily create the raw
  // channel on demand.
  bool enable_raw_ = false;

  uint16_t next_channel_id_;
  uint16_t next_schema_id_;

  // All message records (and any in-chunk inner records) accumulate here
  std::string chunk_records_;

  // For computing chunk statistics (start/end times) and summary CRC
  uint64_t chunk_message_start_time_;
  uint64_t chunk_message_end_time_;

  uint64_t message_count_;
  uint64_t error_count_;
  std::string compression_;
};

}  // namespace can_mcap

#endif  // MCAP_WRITER_H