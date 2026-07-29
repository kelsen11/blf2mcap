#include "mcap_writer.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <unordered_set>

namespace can_mcap {

// MCAP magic bytes
constexpr uint8_t MCAP_MAGIC[] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};

// MCAP OpCodes
constexpr uint8_t OP_HEADER = 0x01;
constexpr uint8_t OP_FOOTER = 0x02;
constexpr uint8_t OP_SCHEMA = 0x03;
constexpr uint8_t OP_CHANNEL = 0x04;
constexpr uint8_t OP_MESSAGE = 0x05;
constexpr uint8_t OP_CHUNK = 0x06;
constexpr uint8_t OP_MESSAGE_INDEX = 0x07;
constexpr uint8_t OP_CHUNK_INDEX = 0x08;
constexpr uint8_t OP_STATISTICS = 0x0B;
constexpr uint8_t OP_SUMMARY_OFFSET = 0x0E;
constexpr uint8_t OP_DATA_END = 0x0F;

// Append 4-byte little-endian uint32
static inline void appendUint32(std::string& s, uint32_t v) {
  s.push_back(static_cast<char>(v & 0xFF));
  s.push_back(static_cast<char>((v >> 8) & 0xFF));
  s.push_back(static_cast<char>((v >> 16) & 0xFF));
  s.push_back(static_cast<char>((v >> 24) & 0xFF));
}

static inline void appendUint16(std::string& s, uint16_t v) {
  s.push_back(static_cast<char>(v & 0xFF));
  s.push_back(static_cast<char>((v >> 8) & 0xFF));
}

static inline void appendUint64(std::string& s, uint64_t v) {
  for (int i = 0; i < 8; ++i) {
    s.push_back(static_cast<char>((v >> (i * 8)) & 0xFF));
  }
}

static inline void appendString(std::string& s, const std::string& v) {
  appendUint32(s, static_cast<uint32_t>(v.size()));
  s.append(v);
}

// CRC-32 (IEEE 802.3) implementation, used for chunk CRC and summary CRC.
static uint32_t crc32_update(uint32_t crc, const uint8_t* data, size_t length) {
  static uint32_t table[256];
  static bool table_initialized = false;
  if (!table_initialized) {
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k) {
        c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
      }
      table[i] = c;
    }
    table_initialized = true;
  }
  crc = ~crc;
  for (size_t i = 0; i < length; ++i) {
    crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

McapWriter::McapWriter()
    : next_channel_id_(0),
      next_schema_id_(0),
      chunk_message_start_time_(0),
      chunk_message_end_time_(0),
      message_count_(0),
      error_count_(0) {
  // Raw schema is built once; per-channel decoded schemas are built lazily in
  // registerCanId() when signal names are known.
  raw_schema_info_.id = next_schema_id_++;
  // Initialize time range to detect first/last message
  chunk_message_start_time_ = UINT64_MAX;
  chunk_message_end_time_ = 0;
}

McapWriter::~McapWriter() { close(); }

bool McapWriter::open(const std::string& filepath,
                      const std::string& compression) {
  close();

  file_.open(filepath, std::ios::binary | std::ios::out | std::ios::trunc);
  if (!file_.is_open()) {
    std::cerr << "Failed to open MCAP file: " << filepath << std::endl;
    return false;
  }

  compression_ = compression;

  // Write magic
  writeMagic();

  // Write Header
  {
    std::string body;
    appendString(body, "");             // profile
    appendString(body, "blf2mcap 1.0"); // library
    writeUint8(OP_HEADER);
    writeUint64(static_cast<uint64_t>(body.size()));
    file_.write(body.data(), static_cast<std::streamsize>(body.size()));
  }

  // Write Schemas to the data section.
  // Raw schemas: each CAN ID that has raw frames shares the same "can_raw" schema.
  // Decoded schemas: each CAN ID gets its own schema so Lichtblick can show every
  // DBC signal as an explicit field (via schema properties).
  // Only the raw schema is written here; decoded schemas are written lazily in
  // registerCanId() when signal names are known.
  const std::string raw_schema_json = R"JSON(
  {
    "type": "object",
    "title": "can_raw",
    "description": "Raw CAN frame from a BLF file.",
    "properties": {
      "can_id": {"type": "integer"},
      "message_name": {"type": "string"},
      "channel": {"type": "integer"},
      "is_extended": {"type": "boolean"},
      "is_fd": {"type": "boolean"},
      "is_tx": {"type": "boolean"},
      "is_rtr": {"type": "boolean"},
      "dlc": {"type": "integer"},
      "data": {"type": "string", "description": "Hex payload"},
      "timestamp_ns": {"type": "integer", "description": "Unix epoch nanoseconds"}
    }
  }
  )JSON";

  raw_schema_info_.name = "can_raw";

  // Schema body: id(u16) + name(prefixed_str) + encoding(prefixed_str) +
  //              len_data(u32) + data(bytes)
  raw_schema_info_.summary_body = buildSchemaBody(
      raw_schema_info_.id, raw_schema_info_.name, "jsonschema", raw_schema_json);

  // Write the raw schema to the data section (duplicated in summary too).
  writeUint8(OP_SCHEMA);
  writeUint64(static_cast<uint64_t>(raw_schema_info_.summary_body.size()));
  file_.write(raw_schema_info_.summary_body.data(),
              static_cast<std::streamsize>(raw_schema_info_.summary_body.size()));

  return true;
}

void McapWriter::close() {
  if (!file_.is_open()) {
    raw_channels_.clear();
    decoded_channels_.clear();
    chunk_records_.clear();
    return;
  }

  // Build the chunk's records bytes: message records first, then per-channel
  // MessageIndex records (which the McapIndexedReader uses to seek to messages
  // by time/channel without scanning the whole chunk).
  //
  // For each channel C with messages, we emit one MessageIndex record at the
  // end of the chunk records, and remember the (file_offset, channel_id) pair
  // so the ChunkIndex's `message_index_offsets` map can point at it. The
  // offsets in the map are absolute file offsets (per the Go reference writer
  // and the JS reader implementation). The actual entries inside each
  // MessageIndex record are (log_time, offset_of_message_within_chunk_records).
  struct MessageIndexLocation {
    uint16_t channel_id;
    uint64_t file_offset;  // absolute file offset where the MessageIndex record starts
  };
  std::vector<MessageIndexLocation> message_index_locations;

  // NOTE: We do NOT yet know the chunk's final file offset, so we record the
  // position of the chunk start as `chunk_offset` (computed below) and use
  // that to convert per-message offsets in chunk records into absolute file
  // offsets. The MessageIndex records themselves are written *into* the chunk
  // records, so their file offsets are `chunk_offset + offset_in_chunk_records`.

  // Track the offset of each message record within the chunk's records so we
  // can build the MessageIndexMap entries later. We already populate this when
  // messages are written (via channel.message_index).

  // First, we need to know the size of the message_index region so we can
  // compute the chunk's MessageIndexLength. Plan:
  //   1. Reserve space for all MessageIndex records by computing their sizes
  //   2. Write them at the end of chunk_records_
  //   3. After we know the chunk_offset, we can compute the per-channel
  //      message_index offsets as file offsets.

  // Pre-compute the size of each MessageIndex record (1 + 8 + 2 + 4 + n*16).
  // We need this to compute the chunk's MessageIndexLength.
  auto mi_record_size = [](size_t n) {
    return 1 + 8 + 2 + 4 + n * (8 + 8);
  };

  // Sort each channel's message_index by log_time and write the MessageIndex
  // records at the end of the chunk's records payload.
  std::vector<std::pair<uint16_t, size_t>> mi_channel_sizes;  // (channel_id, body_size)
  for (const auto& kv : raw_channels_) {
    if (!kv.second.message_index.empty()) {
      mi_channel_sizes.emplace_back(kv.second.id, kv.second.message_index.size());
    }
  }
  for (const auto& kv : decoded_channels_) {
    if (!kv.second.message_index.empty()) {
      mi_channel_sizes.emplace_back(kv.second.id, kv.second.message_index.size());
    }
  }

  // Now write the MessageIndex records into chunk_records_ and remember the
  // offset-in-chunk-records of each one.
  struct MILoc {
    uint16_t channel_id;
    uint64_t offset_in_chunk_records;
    size_t body_n_entries;
  };
  std::vector<MILoc> mi_locs;
  auto write_mi_for = [&](ChannelInfo& info) {
    if (info.message_index.empty()) return;
    auto sorted = info.message_index;
    std::sort(sorted.begin(), sorted.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });

    std::string mi_body;
    appendUint16(mi_body, info.id);
    const uint32_t entries_byte_size = static_cast<uint32_t>(
        sorted.size() * (8 /*log_time*/ + 8 /*offset*/));
    appendUint32(mi_body, entries_byte_size);
    for (const auto& entry : sorted) {
      appendUint64(mi_body, entry.first);  // log_time
      appendUint64(mi_body, entry.second); // offset within chunk records
    }
    const uint64_t mi_offset = static_cast<uint64_t>(chunk_records_.size());
    writeRecordToChunk(OP_MESSAGE_INDEX, mi_body);
    mi_locs.push_back({info.id, mi_offset, sorted.size()});
  };
  for (auto& kv : raw_channels_) write_mi_for(kv.second);
  for (auto& kv : decoded_channels_) write_mi_for(kv.second);

  // Now build the chunk record itself.
  // Chunk body: message_start_time(u64) + message_end_time(u64) +
  //             uncompressed_size(u64) + uncompressed_crc32(u32) +
  //             compression(prefixed_str) + len_records(u64) + records(bytes)
  //
  // We use the empty compression string ("") for uncompressed data. The
  // `records` field contains a stream of normal records (op + len + body).

  const uint64_t records_size = static_cast<uint64_t>(chunk_records_.size());
  const uint32_t records_crc = records_size > 0
                                   ? crc32_update(0, reinterpret_cast<const uint8_t*>(chunk_records_.data()),
                                                  records_size)
                                   : 0u;

  std::string chunk_body;
  appendUint64(chunk_body, chunk_message_start_time_);
  appendUint64(chunk_body, chunk_message_end_time_);
  appendUint64(chunk_body, records_size);
  appendUint32(chunk_body, records_crc);
  appendString(chunk_body, ""); // compression: none
  appendUint64(chunk_body, records_size);
  chunk_body.append(chunk_records_);

  // Record the offset of the chunk so the chunk index can point to it.
  const uint64_t chunk_offset = static_cast<uint64_t>(file_.tellp());
  const uint64_t chunk_length =
      1 /*op*/ + 8 /*len*/ + static_cast<uint64_t>(chunk_body.size());

  writeUint8(OP_CHUNK);
  writeUint64(static_cast<uint64_t>(chunk_body.size()));
  file_.write(chunk_body.data(), static_cast<std::streamsize>(chunk_body.size()));

  // ---- DataEnd record ----
  // body: data_section_crc(u32)
  // Per spec, this 13-byte record must appear immediately before the summary
  // section. The CRC is over the entire data section (header through chunk
  // records); we set it to 0 to skip CRC validation (which is allowed).
  writeUint8(OP_DATA_END);
  static constexpr uint64_t data_end_body_size = 4;
  writeUint64(data_end_body_size);
  static constexpr uint32_t data_end_crc = 0;
  file_.write(reinterpret_cast<const char*>(&data_end_crc), 4);

  // ---- Summary section ----
  const uint64_t summary_start = static_cast<uint64_t>(file_.tellp());

  // We compute the summary CRC incrementally as we write each summary record.
  // CRC scope (per spec): everything from summary_start up through the end of
  // the summary_offset_start field in the footer record (excluding the
  // summary_crc field itself).
  uint32_t summary_crc = 0;

  // 1) Statistics record
  // body: message_count(u64) + schema_count(u16) + channel_count(u32) +
  //       attachment_count(u32) + metadata_count(u32) + chunk_count(u32) +
  //       message_start_time(u64) + message_end_time(u64) +
  //       channel_message_counts (map<u16,u64>)
  std::string stats_body;
  appendUint64(stats_body, message_count_);
  appendUint16(stats_body, static_cast<uint16_t>(1 + decoded_schemas_.size()));  // raw + per-channel decoded
  appendUint32(stats_body, static_cast<uint32_t>(raw_channels_.size() +
                                                 decoded_channels_.size()));
  appendUint32(stats_body, 0); // attachment_count
  appendUint32(stats_body, 0); // metadata_count
  appendUint32(stats_body, 1); // chunk_count
  appendUint64(stats_body, chunk_message_start_time_);
  appendUint64(stats_body, chunk_message_end_time_);
  // channel_message_counts: empty map (total bytes = 0)
  appendUint32(stats_body, 0);

  writeUint8(OP_STATISTICS);
  writeUint64(static_cast<uint64_t>(stats_body.size()));
  file_.write(stats_body.data(), static_cast<std::streamsize>(stats_body.size()));
  // Op + length + body all participate in the CRC.
  summary_crc = crc32_update(summary_crc, &OP_STATISTICS, 1);
  const uint64_t stats_len = static_cast<uint64_t>(stats_body.size());
  summary_crc = crc32_update(
      summary_crc, reinterpret_cast<const uint8_t*>(&stats_len), 8);
  summary_crc = crc32_update(summary_crc,
                             reinterpret_cast<const uint8_t*>(stats_body.data()),
                             stats_body.size());

  // 2) Duplicate Schema records — raw schema first, then all per-channel decoded schemas.
  std::vector<const SchemaInfo*> all_schemas;
  all_schemas.push_back(&raw_schema_info_);
  for (const auto& kv : decoded_schemas_) {
    all_schemas.push_back(&kv.second);
  }
  for (const auto* si : all_schemas) {
    writeUint8(OP_SCHEMA);
    writeUint64(static_cast<uint64_t>(si->summary_body.size()));
    file_.write(si->summary_body.data(),
                static_cast<std::streamsize>(si->summary_body.size()));
    summary_crc = crc32_update(summary_crc, &OP_SCHEMA, 1);
    const uint64_t schema_len = static_cast<uint64_t>(si->summary_body.size());
    summary_crc = crc32_update(
        summary_crc, reinterpret_cast<const uint8_t*>(&schema_len), 8);
    summary_crc = crc32_update(
        summary_crc, reinterpret_cast<const uint8_t*>(si->summary_body.data()),
        si->summary_body.size());
  }

  // 3) Duplicate Channel records
  for (const auto& kv : raw_channels_) {
    const auto& info = kv.second;
    writeUint8(OP_CHANNEL);
    writeUint64(static_cast<uint64_t>(info.summary_body.size()));
    file_.write(info.summary_body.data(),
                static_cast<std::streamsize>(info.summary_body.size()));
    summary_crc = crc32_update(summary_crc, &OP_CHANNEL, 1);
    const uint64_t ch_len = static_cast<uint64_t>(info.summary_body.size());
    summary_crc = crc32_update(
        summary_crc, reinterpret_cast<const uint8_t*>(&ch_len), 8);
    summary_crc = crc32_update(
        summary_crc,
        reinterpret_cast<const uint8_t*>(info.summary_body.data()),
        info.summary_body.size());
  }
  for (const auto& kv : decoded_channels_) {
    const auto& info = kv.second;
    writeUint8(OP_CHANNEL);
    writeUint64(static_cast<uint64_t>(info.summary_body.size()));
    file_.write(info.summary_body.data(),
                static_cast<std::streamsize>(info.summary_body.size()));
    summary_crc = crc32_update(summary_crc, &OP_CHANNEL, 1);
    const uint64_t ch_len = static_cast<uint64_t>(info.summary_body.size());
    summary_crc = crc32_update(
        summary_crc, reinterpret_cast<const uint8_t*>(&ch_len), 8);
    summary_crc = crc32_update(
        summary_crc,
        reinterpret_cast<const uint8_t*>(info.summary_body.data()),
        info.summary_body.size());
  }

  // 4) ChunkIndex record
  // body: message_start_time(u64) + message_end_time(u64) +
  //       chunk_start_offset(u64) + chunk_length(u64) +
  //       message_index_offsets (map<u16,u64>) +
  //       message_index_length(u64) +
  //       compression(prefixed_str) + compressed_size(u64) + uncompressed_size(u64)
  //
  // message_index_offsets maps channel_id -> absolute file offset of its
  // MessageIndex record (per the Go reference writer). Per MCAP spec, the
  // map prefix is the total byte size of the entries (NOT the count).
  std::string chunk_idx_body;
  appendUint64(chunk_idx_body, chunk_message_start_time_);
  appendUint64(chunk_idx_body, chunk_message_end_time_);
  appendUint64(chunk_idx_body, chunk_offset);
  appendUint64(chunk_idx_body, chunk_length);

  // Build the message_index_offsets map body (channel_id -> file offset).
  // records_start = file offset of the chunk's records payload (after the chunk
  // record header: 1 op + 8 length + 40 body-without-records = 49 bytes).
  const uint64_t records_start_in_file = chunk_offset + 49;
  std::string mio_body;
  uint64_t total_message_index_bytes = 0;
  for (const auto& loc : mi_locs) {
    const uint64_t file_offset = records_start_in_file + loc.offset_in_chunk_records;
    appendUint16(mio_body, loc.channel_id);
    appendUint64(mio_body, file_offset);
    // Each MessageIndex record: 1 (op) + 8 (len) + body.
    // body = 2 (channel_id) + 4 (entries_byte_size) + n * 16 (each entry: 8 timestamp + 8 offset).
    total_message_index_bytes += 1 + 8 + (2 + 4 + loc.body_n_entries * 16);
  }
  appendUint32(chunk_idx_body, static_cast<uint32_t>(mio_body.size()));
  chunk_idx_body.append(mio_body);

  appendUint64(chunk_idx_body, total_message_index_bytes);
  appendString(chunk_idx_body, ""); // compression: none
  appendUint64(chunk_idx_body, records_size); // compressed_size (== uncompressed)
  appendUint64(chunk_idx_body, records_size); // uncompressed_size

  writeUint8(OP_CHUNK_INDEX);
  writeUint64(static_cast<uint64_t>(chunk_idx_body.size()));
  file_.write(chunk_idx_body.data(),
              static_cast<std::streamsize>(chunk_idx_body.size()));
  summary_crc = crc32_update(summary_crc, &OP_CHUNK_INDEX, 1);
  const uint64_t chunk_idx_len = static_cast<uint64_t>(chunk_idx_body.size());
  summary_crc = crc32_update(
      summary_crc, reinterpret_cast<const uint8_t*>(&chunk_idx_len), 8);
  summary_crc = crc32_update(
      summary_crc, reinterpret_cast<const uint8_t*>(chunk_idx_body.data()),
      chunk_idx_body.size());

  // ---- SummaryOffset section ----
  // No additional groups (no metadata index, attachment index, etc.) - leave empty.
  const uint64_t summary_offset_start = static_cast<uint64_t>(file_.tellp());

  // ---- Footer ----
  // body: summary_start(u64) + summary_offset_start(u64) + summary_crc(u32)
  // Add op + length + body-prefix (16 bytes) to the CRC *before* writing them.
  // The summary_crc field itself (last 4 bytes) is NOT in the CRC scope.
  static constexpr uint64_t footer_body_size = 8 + 8 + 4;
  const uint8_t op_footer = OP_FOOTER;
  summary_crc = crc32_update(summary_crc, &op_footer, 1);
  const uint64_t footer_len_le = footer_body_size;
  summary_crc = crc32_update(
      summary_crc, reinterpret_cast<const uint8_t*>(&footer_len_le), 8);

  // Now build the 16-byte prefix that goes into the body (summary_start +
  // summary_offset_start) and accumulate CRC for those bytes too.
  uint8_t footer_prefix[16];
  {
    uint64_t v = summary_start;
    for (int i = 0; i < 8; ++i) footer_prefix[i] = (v >> (i * 8)) & 0xFF;
    v = summary_offset_start;
    for (int i = 0; i < 8; ++i) footer_prefix[8 + i] = (v >> (i * 8)) & 0xFF;
  }
  summary_crc = crc32_update(summary_crc, footer_prefix, 16);

  // Write the footer record: op + length + prefix + crc
  writeUint8(OP_FOOTER);
  writeUint64(footer_body_size);
  file_.write(reinterpret_cast<const char*>(footer_prefix), 16);
  file_.write(reinterpret_cast<const char*>(&summary_crc), 4);

  // Final magic
  writeMagic();

  file_.close();
  raw_channels_.clear();
  decoded_channels_.clear();
  chunk_records_.clear();
  chunk_message_start_time_ = UINT64_MAX;
  chunk_message_end_time_ = 0;
}

void McapWriter::writeMagic() {
  file_.write(reinterpret_cast<const char*>(MCAP_MAGIC), sizeof(MCAP_MAGIC));
}

void McapWriter::registerCanId(uint32_t can_id, const std::string& message_name,
                                bool is_extended,
                                const std::vector<std::string>& signal_names) {
  // Skip if both channels already registered
  const bool have_raw = raw_channels_.find(can_id) != raw_channels_.end();
  const bool have_decoded = decoded_channels_.find(can_id) != decoded_channels_.end();
  if (have_raw && have_decoded) return;

  // Sanitize message name for topic path safety.
  std::string safe_name;
  safe_name.reserve(message_name.size());
  for (char ch : message_name) {
    if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_') {
      safe_name.push_back(ch);
    } else if (ch == ' ' || ch == '-' || ch == '.') {
      safe_name.push_back('_');
    } else {
      safe_name.push_back('_');
    }
  }
  if (safe_name.empty()) {
    safe_name = "Unknown";
  }

  // Build the topic prefix /can/<message_name>/<ID_HEX>/
  std::stringstream topic_ss;
  topic_ss << "/can/" << safe_name << "/";
  if (is_extended || can_id > 0x7FFu) {
    topic_ss << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
             << (can_id & 0xFFFFFFFFu);
  } else {
    topic_ss << std::uppercase << std::hex << std::setw(3) << std::setfill('0')
             << (can_id & 0xFFFu);
  }
  std::string base_topic = topic_ss.str();

  std::unordered_map<std::string, std::string> metadata;
  std::stringstream id_ss;
  id_ss << std::dec << can_id;
  metadata["can_id"] = id_ss.str();
  metadata["message_name"] = message_name;
  metadata["is_extended"] = is_extended ? "true" : "false";
  std::stringstream hex_ss;
  hex_ss << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
         << (can_id & 0xFFFFFFFFu);
  metadata["can_id_hex"] = hex_ss.str();

  // Build / write the raw channel if enabled.
  if (enable_raw_ && !have_raw) {
    ChannelInfo raw_info;
    raw_info.id = next_channel_id_++;
    raw_info.schema_id = raw_schema_info_.id;
    raw_info.topic = base_topic + "/raw";
    raw_info.summary_body = buildChannelBody(raw_info.id, raw_info.schema_id,
                                            raw_info.topic, "json", metadata);
    raw_channels_[can_id] = std::move(raw_info);
    writeUint8(OP_CHANNEL);
    writeUint64(static_cast<uint64_t>(raw_channels_[can_id].summary_body.size()));
    file_.write(raw_channels_[can_id].summary_body.data(),
                static_cast<std::streamsize>(raw_channels_[can_id].summary_body.size()));
  }

  // Build / write the decoded channel with a per-channel schema that lists every
  // DBC signal name as an explicit JSON Schema property. This is what makes
  // Lichtblick/Foxglove show each signal as a separate field in the plot panel.
  if (!have_decoded) {
    // Assign a new schema ID and build its body.
    SchemaInfo dec_schema;
    dec_schema.id = next_schema_id_++;
    dec_schema.name = safe_name + "_decoded";
    dec_schema.summary_body = buildDecodedSchemaBody(
        dec_schema.id, can_id, message_name, signal_names);
    decoded_schemas_[can_id] = std::move(dec_schema);

    // Write the schema to the data section so the chunk can reference it.
    writeUint8(OP_SCHEMA);
    writeUint64(static_cast<uint64_t>(decoded_schemas_[can_id].summary_body.size()));
    file_.write(decoded_schemas_[can_id].summary_body.data(),
                static_cast<std::streamsize>(decoded_schemas_[can_id].summary_body.size()));

    // Create and write the decoded channel.
    ChannelInfo decoded_info;
    decoded_info.id = next_channel_id_++;
    decoded_info.schema_id = decoded_schemas_[can_id].id;
    decoded_info.topic = base_topic + "/decoded";
    decoded_info.summary_body = buildChannelBody(decoded_info.id, decoded_info.schema_id,
                                               decoded_info.topic, "json", metadata);
    decoded_channels_[can_id] = std::move(decoded_info);
    writeUint8(OP_CHANNEL);
    writeUint64(static_cast<uint64_t>(decoded_channels_[can_id].summary_body.size()));
    file_.write(decoded_channels_[can_id].summary_body.data(),
                static_cast<std::streamsize>(decoded_channels_[can_id].summary_body.size()));
  }
}

size_t McapWriter::writeRecordToChunk(uint8_t opcode, const std::string& body) {
  const size_t body_offset = chunk_records_.size();
  chunk_records_.push_back(static_cast<char>(opcode));
  appendUint64(chunk_records_, static_cast<uint64_t>(body.size()));
  chunk_records_.append(body);
  return body_offset;
}

std::string McapWriter::serializeRawToJson(const CanFrame& frame) {
  std::stringstream ss;
  ss << "{\"can_id\":" << frame.can_id
     << ",\"message_name\":\"" << frame.message_name << "\""
     << ",\"channel\":" << static_cast<int>(frame.channel)
     << ",\"is_extended\":" << (frame.is_extended ? "true" : "false")
     << ",\"is_fd\":" << (frame.is_fd ? "true" : "false")
     << ",\"is_tx\":" << (frame.is_tx ? "true" : "false")
     << ",\"is_rtr\":" << (frame.is_rtr ? "true" : "false")
     << ",\"dlc\":" << static_cast<int>(frame.dlc)
     << ",\"data\":\"";
  if (frame.data && frame.dlc > 0) {
    ss << std::hex << std::setfill('0');
    for (uint8_t i = 0; i < frame.dlc; ++i) {
      ss << std::setw(2) << static_cast<int>(frame.data[i]);
    }
    ss << std::dec;
  }
  ss << "\",\"timestamp_ns\":" << frame.timestamp_ns << "}";
  return ss.str();
}

std::string McapWriter::serializeDecodedToJson(const CanFrame& frame) {
  // Reserved top-level keys — signals with these names are skipped to avoid
  // clobbering the fixed fields of the decoded schema.
  static const std::unordered_set<std::string> reserved = {
      "can_id", "message_name", "channel", "dlc",
      "raw_data", "timestamp_ns", "signals"};

  std::stringstream ss;
  ss << "{\"can_id\":" << frame.can_id
     << ",\"message_name\":\"" << frame.message_name << "\""
     << ",\"channel\":" << static_cast<int>(frame.channel)
     << ",\"dlc\":" << static_cast<int>(frame.dlc)
     << ",\"raw_data\":\"";
  if (frame.data && frame.dlc > 0) {
    ss << std::hex << std::setfill('0');
    for (uint8_t i = 0; i < frame.dlc; ++i) {
      ss << std::setw(2) << static_cast<int>(frame.data[i]);
    }
    ss << std::dec;
  }
  ss << "\",\"timestamp_ns\":" << frame.timestamp_ns;

  // Flatten each signal into the top-level object so each one appears as an
  // independent field in Lichtblick/Foxglove's message panel.
  // Every signal gets a comma since they all follow the timestamp_ns field.
  for (const auto& sig : frame.signals) {
    if (reserved.find(sig.first) != reserved.end()) continue;
    ss << ",\"" << sig.first << "\":" << std::fixed << sig.second;
  }
  ss << "}";
  return ss.str();
}

bool McapWriter::writeRawFrame(const CanFrame& frame) {
  if (!file_.is_open()) {
    error_count_++;
    return false;
  }

  auto it = raw_channels_.find(frame.can_id);
  if (it == raw_channels_.end()) {
    registerRawChannel(frame.can_id, frame.message_name, frame.is_extended);
    it = raw_channels_.find(frame.can_id);
    if (it == raw_channels_.end()) {
      error_count_++;
      return false;
    }
  }

  std::string json_str = serializeRawToJson(frame);
  return writeMessageToChunk(it->second, frame.timestamp_ns,
                             frame.timestamp_ns, json_str);
}

void McapWriter::registerRawChannel(uint32_t can_id, const std::string& message_name,
                                    bool is_extended) {
  if (raw_channels_.find(can_id) != raw_channels_.end()) return;

  std::string safe_name;
  safe_name.reserve(message_name.size());
  for (char ch : message_name) {
    if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_') {
      safe_name.push_back(ch);
    } else if (ch == ' ' || ch == '-' || ch == '.') {
      safe_name.push_back('_');
    } else {
      safe_name.push_back('_');
    }
  }
  if (safe_name.empty()) safe_name = "Unknown";

  std::stringstream topic_ss;
  topic_ss << "/can/" << safe_name << "/";
  if (is_extended || can_id > 0x7FFu) {
    topic_ss << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
             << (can_id & 0xFFFFFFFFu);
  } else {
    topic_ss << std::uppercase << std::hex << std::setw(3) << std::setfill('0')
             << (can_id & 0xFFFu);
  }
  std::string topic = topic_ss.str() + "/raw";

  std::unordered_map<std::string, std::string> metadata;
  std::stringstream id_ss;
  id_ss << std::dec << can_id;
  metadata["can_id"] = id_ss.str();
  metadata["message_name"] = message_name;
  metadata["is_extended"] = is_extended ? "true" : "false";
  std::stringstream hex_ss;
  hex_ss << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
         << (can_id & 0xFFFFFFFFu);
  metadata["can_id_hex"] = hex_ss.str();

  ChannelInfo info;
  info.id = next_channel_id_++;
  info.schema_id = raw_schema_info_.id;
  info.topic = std::move(topic);
  info.summary_body = buildChannelBody(info.id, info.schema_id,
                                       info.topic, "json", metadata);
  raw_channels_[can_id] = std::move(info);
  writeUint8(OP_CHANNEL);
  writeUint64(static_cast<uint64_t>(raw_channels_[can_id].summary_body.size()));
  file_.write(raw_channels_[can_id].summary_body.data(),
              static_cast<std::streamsize>(raw_channels_[can_id].summary_body.size()));
}

bool McapWriter::writeDecodedFrame(const CanFrame& frame) {
  if (!file_.is_open()) {
    error_count_++;
    return false;
  }

  auto it = decoded_channels_.find(frame.can_id);
  if (it == decoded_channels_.end()) {
    // Silently skip — caller must pre-register with registerCanId() before
    // writing any decoded frame.
    error_count_++;
    return false;
  }

  std::string json_str = serializeDecodedToJson(frame);
  return writeMessageToChunk(it->second, frame.timestamp_ns,
                             frame.timestamp_ns, json_str);
}

bool McapWriter::writeMessageToChunk(ChannelInfo& channel, uint64_t log_time,
                                      uint64_t publish_time,
                                      const std::string& data) {
  std::string body;
  appendUint16(body, channel.id);
  appendUint32(body, static_cast<uint32_t>(message_count_ & 0xFFFFFFFF));
  appendUint64(body, log_time);
  appendUint64(body, publish_time);
  body.append(data);

  // Record offset within the chunk's records where this message will live, so
  // the message index can point back to it.
  const uint64_t offset_in_chunk = static_cast<uint64_t>(chunk_records_.size());
  writeRecordToChunk(OP_MESSAGE, body);
  channel.message_index.emplace_back(log_time, offset_in_chunk);

  if (log_time < chunk_message_start_time_) {
    chunk_message_start_time_ = log_time;
  }
  if (log_time > chunk_message_end_time_) {
    chunk_message_end_time_ = log_time;
  }
  message_count_++;
  return true;
}

void McapWriter::writeStringBody(const std::string& s, std::string& body) {
  appendString(body, s);
}

void McapWriter::writeMetadataBody(
    const std::unordered_map<std::string, std::string>& map, std::string& body) {
  // Map<string,string> per MCAP spec:
  //   total_byte_size(u32) + concatenated entries
  // Each entry: key_len(u32) + key(bytes) + val_len(u32) + val(bytes)
  // The prefix is the total BYTE size of the concatenated entries, NOT the count.
  uint32_t entries_bytes = 0;
  for (const auto& kv : map) {
    entries_bytes += 4 + static_cast<uint32_t>(kv.first.size());
    entries_bytes += 4 + static_cast<uint32_t>(kv.second.size());
  }
  appendUint32(body, entries_bytes);
  for (const auto& kv : map) {
    appendString(body, kv.first);
    appendString(body, kv.second);
  }
}

std::string McapWriter::buildSchemaBody(uint16_t id, const std::string& name,
                                         const std::string& encoding,
                                         const std::string& data) {
  std::string body;
  appendUint16(body, id);
  appendString(body, name);
  appendString(body, encoding);
  appendUint32(body, static_cast<uint32_t>(data.size()));
  body.append(data);
  return body;
}

std::string McapWriter::buildChannelBody(
    uint16_t id, uint16_t schema_id, const std::string& topic,
    const std::string& encoding,
    const std::unordered_map<std::string, std::string>& metadata) {
  std::string body;
  appendUint16(body, id);
  appendUint16(body, schema_id);
  appendString(body, topic);
  appendString(body, encoding);
  writeMetadataBody(metadata, body);
  return body;
}

std::string McapWriter::buildDecodedSchemaBody(
    uint16_t id, uint32_t can_id, const std::string& message_name,
    const std::vector<std::string>& signal_names) {
  // Build a JSON Schema that explicitly declares every DBC signal as a top-level
  // property. This is what enables Lichtblick / Foxglove to show each signal as
  // an independent plottable field (rather than hiding them under "additionalProperties").
  //
  // The schema structure:
  // {
  //   "type": "object",
  //   "properties": {
  //     "can_id": {"type": "integer"},
  //     "message_name": {"type": "string"},
  //     "channel": {"type": "integer"},
  //     "dlc": {"type": "integer"},
  //     "raw_data": {"type": "string"},
  //     "timestamp_ns": {"type": "integer"},
  //     <signal_name_1>: {"type": "number"},
  //     <signal_name_2>: {"type": "number"},
  //     ...
  //   },
  //   "required": ["can_id", "message_name", "channel", "dlc", "timestamp_ns"]
  // }

  std::string json;
  json.reserve(4096);
  json = "{\"type\":\"object\",\"properties\":{"
         "\"can_id\":{\"type\":\"integer\",\"description\":\"CAN arbitration ID (decimal)\"},"
         "\"message_name\":{\"type\":\"string\",\"description\":\"DBC message name\"},"
         "\"channel\":{\"type\":\"integer\",\"description\":\"CAN channel index\"},"
         "\"dlc\":{\"type\":\"integer\",\"description\":\"Data length (bytes)\"},"
         "\"raw_data\":{\"type\":\"string\",\"description\":\"Hex payload\"},"
         "\"timestamp_ns\":{\"type\":\"integer\",\"description\":\"Unix epoch nanoseconds\"}";

  for (const auto& sig : signal_names) {
    json += ",\"" + sig + "\":{\"type\":\"number\",\"description\":\"Physical value (raw * factor + offset)\"}";
  }

  json += "},\"required\":[\"can_id\",\"message_name\",\"channel\",\"dlc\",\"timestamp_ns\"]}";

  std::string body;
  std::stringstream name_ss;
  name_ss << "can_" << can_id << "_decoded";
  return buildSchemaBody(id, name_ss.str(), "jsonschema", json);
}

void McapWriter::writeUint64(uint64_t value) {
  file_.write(reinterpret_cast<const char*>(&value), 8);
}

void McapWriter::writeUint32(uint32_t value) {
  file_.write(reinterpret_cast<const char*>(&value), 4);
}

void McapWriter::writeUint16(uint16_t value) {
  file_.write(reinterpret_cast<const char*>(&value), 2);
}

void McapWriter::writeUint8(uint8_t value) {
  file_.write(reinterpret_cast<const char*>(&value), 1);
}

}  // namespace can_mcap