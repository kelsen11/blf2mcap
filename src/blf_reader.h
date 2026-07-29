#ifndef BLF_READER_H
#define BLF_READER_H

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Vector/BLF.h>

namespace blf_reader {

// Callback for each CAN message
using CanMessageCallback = std::function<void(
    uint32_t can_id, uint8_t channel, bool is_extended, bool is_fd,
    bool is_tx, bool is_rtr, uint8_t dlc, const uint8_t* data,
    uint64_t timestamp_ns)>;

// BLF file reader
class BlfReader {
 public:
  BlfReader();
  ~BlfReader();

  // Open BLF file for reading
  bool open(const std::string& filepath);

  // Close the file
  void close();

  // Read all messages and call callback for each
  bool readAll(const CanMessageCallback& callback);

  // Read messages with progress callback (called periodically with percentage)
  using ProgressCallback = std::function<void(double percentage)>;
  bool readAllWithProgress(const CanMessageCallback& callback,
                           const ProgressCallback& progress_callback);

  // Get file statistics
  uint64_t getEstimatedMessageCount() const;
  uint64_t getMeasurementStartTime() const;
  uint64_t getMeasurementEndTime() const;
  uint64_t getBaseTimeNs() const;

  // Check if file is open
  bool isOpen() const { return file_ != nullptr; }

  // Get error message
  const std::string& getError() const { return error_; }

 private:
  std::unique_ptr<Vector::BLF::File> file_;

  uint64_t estimated_msg_count_;
  uint64_t measurement_start_time_;
  uint64_t measurement_end_time_;
  uint64_t bytes_read_;
  uint64_t total_file_size_;
  uint64_t base_time_ns_;  // Absolute Unix time of measurement start (ns)
  std::string error_;

  bool readObject(Vector::BLF::ObjectHeaderBase* obj_header,
                  const CanMessageCallback& callback, uint64_t timestamp_ns);
};

}  // namespace blf_reader

#endif  // BLF_READER_H
