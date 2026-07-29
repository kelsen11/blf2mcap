#include "blf_reader.h"

#include <algorithm>
#include <fstream>
#include <iostream>

#include "Vector/BLF/CanMessage.h"
#include "Vector/BLF/CanFdMessage64.h"
#include "Vector/BLF/File.h"
#include "Vector/BLF/FileStatistics.h"
#include "Vector/BLF/ObjectHeader.h"
#include "Vector/BLF/ObjectHeaderBase.h"
#include "Vector/BLF/VarObjectHeader.h"

namespace blf_reader {

namespace {

// Convert SYSTEMTIME (Vector::BLF::SYSTEMTIME) to Unix timestamp in nanoseconds
uint64_t systemTimeToUnixNs(const Vector::BLF::SYSTEMTIME& st) {
  // Vector BLF SYSTEMTIME: year, month, dayOfWeek, day, hour, minute, second, milliseconds
  int year = st.year;
  int month = st.month;
  int day = st.day;

  // Adjust year/month for January/February
  if (month <= 2) {
    year -= 1;
    month += 12;
  }

  int a = year / 100;
  int b = 2 - a + (a / 4);

  // Julian Day Number
  long long jd = static_cast<long long>(36525LL * (year + 4716) / 100);
  jd += static_cast<long long>(306001LL * (month + 1) / 10000);
  jd += day + b - 1524;

  // Convert Julian Day to Unix timestamp (seconds since 1970-01-01)
  // Unix epoch = JD 2440587.5
  long long unix_seconds = (jd - 2440588) * 86400LL;
  unix_seconds += static_cast<long long>(st.hour) * 3600LL;
  unix_seconds += static_cast<long long>(st.minute) * 60LL;
  unix_seconds += st.second;

  // Convert to nanoseconds
  uint64_t unix_ns = static_cast<uint64_t>(unix_seconds) * 1000000000ULL;
  unix_ns += static_cast<uint64_t>(st.milliseconds) * 1000000ULL;

  return unix_ns;
}

// Convert relative timestamp to nanoseconds based on object flags
uint64_t convertToNanoseconds(uint64_t timestamp, uint32_t objectFlags) {
  if (objectFlags & Vector::BLF::ObjectHeader::ObjectFlags::TimeTenMics) {
    // Timestamp is in 10 microseconds units (relative to measurement start)
    return timestamp * 10000ULL;  // 10us = 10000ns
  } else if (objectFlags & Vector::BLF::ObjectHeader::ObjectFlags::TimeOneNans) {
    // Timestamp is in nanoseconds (relative to measurement start)
    return timestamp;
  } else {
    // Default: assume nanoseconds
    return timestamp;
  }
}

}  // namespace

BlfReader::BlfReader()
    : estimated_msg_count_(0),
      measurement_start_time_(0),
      measurement_end_time_(0),
      bytes_read_(0),
      total_file_size_(0),
      base_time_ns_(0) {}

BlfReader::~BlfReader() { close(); }

bool BlfReader::open(const std::string& filepath) {
  close();

  // Get file size
  std::ifstream file(filepath, std::ios::binary | std::ios::ate);
  if (!file.is_open()) {
    error_ = "Failed to open file: " + filepath;
    return false;
  }
  total_file_size_ = static_cast<uint64_t>(file.tellg());
  file.close();

  file_ = std::make_unique<Vector::BLF::File>();
  file_->open(filepath, std::ios::binary | std::ios::in);

  if (!file_->is_open()) {
    error_ = "Failed to open BLF file";
    file_.reset();
    return false;
  }

  // Get the measurement start time from file statistics
  // This is needed to convert relative timestamps to absolute Unix time
  const auto& stats = file_->fileStatistics;
  base_time_ns_ = systemTimeToUnixNs(stats.measurementStartTime);

  return true;
}

void BlfReader::close() {
  if (file_ && file_->is_open()) {
    file_->close();
  }
  file_.reset();
  estimated_msg_count_ = 0;
  measurement_start_time_ = 0;
  measurement_end_time_ = 0;
  bytes_read_ = 0;
}

bool BlfReader::readAll(const CanMessageCallback& callback) {
  return readAllWithProgress(
      callback, [](double) {});
}

bool BlfReader::readAllWithProgress(const CanMessageCallback& callback,
                                    const ProgressCallback& progress_callback) {
  if (!file_ || !file_->is_open()) {
    error_ = "File not open";
    return false;
  }

  estimated_msg_count_ = 0;
  measurement_start_time_ = 0;
  measurement_end_time_ = 0;
  bytes_read_ = 0;

  Vector::BLF::ObjectHeaderBase* obj_header = nullptr;

  while ((obj_header = file_->read()) != nullptr) {
    // Determine timestamp from object header
    uint64_t timestamp_ns = 0;
    uint32_t object_flags = 0;
    uint64_t object_timestamp = 0;

    // Try VarObjectHeader first
    if (auto* var_obj_hdr = dynamic_cast<Vector::BLF::VarObjectHeader*>(obj_header)) {
      object_flags = var_obj_hdr->objectFlags;
      object_timestamp = var_obj_hdr->objectTimeStamp;
    }
    // Try standard ObjectHeader
    else if (auto* obj_hdr = dynamic_cast<Vector::BLF::ObjectHeader*>(obj_header)) {
      object_flags = obj_hdr->objectFlags;
      object_timestamp = obj_hdr->objectTimeStamp;
    }

    // Convert relative timestamp to absolute Unix time in nanoseconds
    uint64_t relative_ns = convertToNanoseconds(object_timestamp, object_flags);
    timestamp_ns = base_time_ns_ + relative_ns;

    // Track measurement time range
    if (measurement_start_time_ == 0 || timestamp_ns < measurement_start_time_) {
      measurement_start_time_ = timestamp_ns;
    }
    if (timestamp_ns > measurement_end_time_) {
      measurement_end_time_ = timestamp_ns;
    }

    if (!readObject(obj_header, callback, timestamp_ns)) {
      // Continue reading even if we hit an unknown object type
    }

    // Update progress
    uint32_t obj_size = obj_header->objectSize;
    if (total_file_size_ > 0) {
      bytes_read_ += obj_size;
      // Always report progress, not just every 10%
      double progress = std::min(100.0,
                                 100.0 * static_cast<double>(bytes_read_) /
                                     static_cast<double>(total_file_size_));
      progress_callback(progress);
    }

    delete obj_header;
  }

  progress_callback(100.0);
  return true;
}

bool BlfReader::readObject(Vector::BLF::ObjectHeaderBase* obj_header,
                           const CanMessageCallback& callback,
                           uint64_t timestamp_ns) {
  // Handle different object types
  switch (obj_header->objectType) {
    case Vector::BLF::ObjectType::CAN_MESSAGE: {
      auto* msg = dynamic_cast<Vector::BLF::CanMessage*>(obj_header);
      if (msg) {
        estimated_msg_count_++;

        bool is_tx = (msg->flags & 0x01) != 0;
        bool is_rtr = (msg->flags & 0x80) != 0;

        callback(msg->id, msg->channel, false, false, is_tx, is_rtr,
                 msg->dlc, msg->data.data(), timestamp_ns);
        return true;
      }
      break;
    }

    case Vector::BLF::ObjectType::CAN_FD_MESSAGE_64: {
      auto* msg = dynamic_cast<Vector::BLF::CanFdMessage64*>(obj_header);
      if (msg) {
        estimated_msg_count_++;

        bool is_tx = (msg->flags & 0x0001) != 0;
        bool is_rtr = (msg->flags & 0x0010) != 0;
        bool is_fd = (msg->flags & 0x1000) != 0;

        uint8_t actual_dlc = msg->validDataBytes;

        callback(msg->id, msg->channel, false, is_fd, is_tx, is_rtr,
                 actual_dlc, msg->data.data(), timestamp_ns);
        return true;
      }
      break;
    }

    default:
      // Unknown or unsupported object type - just skip
      return true;
  }

  return false;
}

uint64_t BlfReader::getEstimatedMessageCount() const {
  return estimated_msg_count_;
}

uint64_t BlfReader::getMeasurementStartTime() const {
  return measurement_start_time_;
}

uint64_t BlfReader::getMeasurementEndTime() const {
  return measurement_end_time_;
}

uint64_t BlfReader::getBaseTimeNs() const {
  return base_time_ns_;
}

}  // namespace blf_reader