#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <cstdlib>

#include "blf_reader.h"
#include "dbc_parser.h"
#include "mcap_writer.h"

void printUsage(const char* program_name) {
  std::cout << "Usage: " << program_name << " [options]\n"
            << "\n"
            << "Convert Vector BLF files to MCAP format with DBC signal decoding.\n"
            << "\n"
            << "Options:\n"
            << "  --blf <file>        Input BLF file path (required)\n"
            << "  --dbc <file>        Input DBC file path (optional)\n"
            << "  --out <file>        Output MCAP file path (required)\n"
            << "  --with-raw          Also write the raw CAN frame topic\n"
            << "                      (default: decoded signal topic only)\n"
            << "  --raw-only          Only write raw CAN messages (no DBC decoding)\n"
            << "                      implies --no-decoded\n"
            << "  --no-decoded        Don't write decoded signal messages\n"
            << "  --compression <alg> Compression algorithm: lz4, zstd, none (default: lz4)\n"
            << "  --help              Show this help message\n"
            << "\n"
            << "Topic format produced:\n"
            << "  /can/<MSG_NAME>/<CAN_ID_HEX>/decoded   JSON with all parsed signals\n"
            << "  /can/<MSG_NAME>/<CAN_ID_HEX>/raw       JSON with the raw CAN frame\n"
            << "\n"
            << "Example:\n"
            << "  " << program_name << " --blf input.blf --dbc config.dbc --out output.mcap\n"
            << "  " << program_name
            << " --blf input.blf --dbc config.dbc --out output.mcap --with-raw\n"
            << std::endl;
}

struct Options {
  std::string blf_path;
  std::string dbc_path;
  std::string out_path;
  bool with_raw = false;    // default: only decoded
  bool raw_only = false;
  bool no_decoded = false;
  std::string compression = "lz4";
};

bool parseArgs(int argc, char* argv[], Options& opts) {
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];

    if (arg == "--help" || arg == "-h") {
      return false;
    } else if (arg == "--blf" && i + 1 < argc) {
      opts.blf_path = argv[++i];
    } else if (arg == "--dbc" && i + 1 < argc) {
      opts.dbc_path = argv[++i];
    } else if (arg == "--out" && i + 1 < argc) {
      opts.out_path = argv[++i];
    } else if (arg == "--with-raw") {
      opts.with_raw = true;
    } else if (arg == "--raw-only") {
      opts.raw_only = true;
      opts.no_decoded = true;
    } else if (arg == "--no-decoded") {
      opts.no_decoded = true;
    } else if (arg == "--compression" && i + 1 < argc) {
      opts.compression = argv[++i];
    } else {
      std::cerr << "Unknown option: " << arg << std::endl;
      return false;
    }
  }

  if (opts.blf_path.empty()) {
    std::cerr << "Error: --blf is required" << std::endl;
    return false;
  }

  if (opts.out_path.empty()) {
    std::cerr << "Error: --out is required" << std::endl;
    return false;
  }

  return true;
}

int main(int argc, char* argv[]) {
  Options opts;
  if (!parseArgs(argc, argv, opts)) {
    printUsage(argv[0]);
    return 1;
  }

  std::cout << "=== BLF to MCAP Converter ===" << std::endl;
  std::cout << "Input BLF:  " << opts.blf_path << std::endl;
  std::cout << "Input DBC:  " << (opts.dbc_path.empty() ? "(none)" : opts.dbc_path) << std::endl;
  std::cout << "Output MCAP: " << opts.out_path << std::endl;
  std::cout << "Compression: " << opts.compression << std::endl;
  std::cout << "Topics: "
            << (opts.no_decoded ? std::string("(none)")
                                : std::string("/decoded "))
            << (opts.with_raw || opts.raw_only ? "+ /raw" : "")
            << std::endl;
  std::cout << std::endl;

  // Parse DBC file if provided
  auto dbc_parser = std::make_unique<can_parser::DbcParser>();
  if (!opts.dbc_path.empty()) {
    std::cout << "Parsing DBC file..." << std::endl;
    if (!dbc_parser->parse(opts.dbc_path)) {
      std::cerr << "Warning: Failed to parse DBC file, continuing without DBC" << std::endl;
      dbc_parser.reset();
    } else {
      auto ids = dbc_parser->getKnownIds();
      std::cout << "Loaded " << ids.size() << " CAN message definitions from DBC" << std::endl;
    }
  }

  // Open BLF file
  std::cout << "Opening BLF file..." << std::endl;
  auto blf_reader = std::make_unique<blf_reader::BlfReader>();
  if (!blf_reader->open(opts.blf_path)) {
    std::cerr << "Error: Failed to open BLF file: " << blf_reader->getError() << std::endl;
    return 1;
  }

  // Open MCAP output file
  std::cout << "Creating MCAP file..." << std::endl;
  auto mcap_writer = std::make_unique<can_mcap::McapWriter>();
  if (!mcap_writer->open(opts.out_path, opts.compression)) {
    std::cerr << "Error: Failed to create MCAP file" << std::endl;
    return 1;
  }
  mcap_writer->setWithRaw(opts.with_raw || opts.raw_only);

  // Process messages
  std::cout << "Processing messages..." << std::endl;

  uint64_t total_messages = 0;
  uint64_t decoded_messages = 0;
  uint64_t unknown_messages = 0;
  int last_progress = -1;
  auto start_time = std::chrono::high_resolution_clock::now();

  auto can_callback = [&](uint32_t can_id, uint8_t channel, bool is_extended,
                          bool is_fd, bool is_tx, bool is_rtr, uint8_t dlc,
                          const uint8_t* data, uint64_t timestamp_ns) {
    total_messages++;

    // Get message name and signal names from DBC if available.
    // We need signal names BEFORE decoding to build the per-channel schema.
    std::string msg_name;
    std::vector<std::string> sig_names;
    if (dbc_parser) {
      const auto* msg = dbc_parser->getMessage(can_id);
      if (msg) {
        msg_name = msg->name;
        sig_names = dbc_parser->getSignalNames(can_id);
      }
    }
    if (msg_name.empty()) {
      msg_name = "Unknown";
      unknown_messages++;
    }

    // Register channel before writing — this creates the per-channel schema
    // with all DBC signal names as explicit JSON Schema properties.
    mcap_writer->registerCanId(can_id, msg_name, is_extended, sig_names);

    // Decode signals if DBC is available
    std::map<std::string, double> signals;
    if (dbc_parser && !opts.no_decoded) {
      if (dbc_parser->decode(can_id, data, dlc, signals)) {
        if (!signals.empty()) {
          decoded_messages++;
        }
      }
    }

    // Create CAN frame
    can_mcap::CanFrame frame;
    frame.can_id = can_id;
    frame.channel = channel;
    frame.is_extended = is_extended;
    frame.is_fd = is_fd;
    frame.is_tx = is_tx;
    frame.is_rtr = is_rtr;
    frame.dlc = dlc;
    frame.data = data;
    frame.timestamp_ns = timestamp_ns;
    frame.message_name = msg_name;
    frame.signals = std::move(signals);

    // Write raw frame only if --with-raw (or --raw-only) was specified.
    if (opts.with_raw || opts.raw_only) {
      mcap_writer->writeRawFrame(frame);
    }

    // Write decoded frame when --no-decoded is not set.
    // For unknown IDs (no DBC match), we still write the decoded channel so the
    // fixed fields (can_id, raw_data, timestamp_ns, etc.) are accessible.
    if (!opts.no_decoded) {
      mcap_writer->writeDecodedFrame(frame);
    }
  };

  if (!blf_reader->readAllWithProgress(can_callback, 
      [&last_progress, &total_messages](double progress) {
    int p = static_cast<int>(progress);
    if (p >= last_progress + 10 || p == 100) {
      last_progress = (p / 10) * 10;
      std::cout << "\rProgress: " << last_progress << "%"
                << " (" << total_messages << " messages)" << std::flush;
    }
  })) {
    std::cerr << "\nError: Failed to read BLF file" << std::endl;
    return 1;
  }

  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

  std::cout << "\n\n=== Conversion Complete ===" << std::endl;
  std::cout << "Total messages:      " << total_messages << std::endl;
  if (dbc_parser) {
    std::cout << "Decoded messages:     " << decoded_messages << std::endl;
    std::cout << "Unknown CAN IDs:      " << unknown_messages << std::endl;
  }
  std::cout << "Channels created:     " << mcap_writer->getChannelCount() << std::endl;
  std::cout << "Write errors:         " << mcap_writer->getErrorCount() << std::endl;
  std::cout << "Processing time:      " << duration.count() << " ms" << std::endl;
  std::cout << "Throughput:           "
            << (total_messages * 1000.0 / std::max(static_cast<long long>(duration.count()), 1LL))
            << " msg/sec" << std::endl;
  std::cout << "\nMCAP file: " << opts.out_path << std::endl;

  // Cleanup
  mcap_writer->close();
  blf_reader->close();

  return 0;
}
