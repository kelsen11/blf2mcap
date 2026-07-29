# BLF to MCAP Converter

Convert Vector BLF (Binary Logging Format) files to MCAP format with optional DBC-based signal decoding.

## Features

- Read CAN messages from Vector BLF files (Classic CAN and CAN FD)
- Parse DBC files for signal decoding (Intel/Motorola byte order, signed, factor/offset)
- Output to self-describing MCAP format with embedded JSON schemas
- Each unique CAN ID becomes a separate MCAP topic (`/can/<MSG>/<ID>/decoded`)
- Optional raw CAN frame topic (`/can/<MSG>/<ID>/raw`) via `--with-raw`
- Convert BLF relative timestamps to absolute Unix nanoseconds using file statistics
- High throughput (~95k+ messages/sec)
- No external dependencies beyond Vector BLF (MCAP written from scratch)

## Requirements

- C++17 compiler
- CMake 3.16+
- ZLIB (for Vector BLF)
- Threads (pthread)

## Building

```bash
git submodule update --init --recursive
mkdir build && cd build
cmake ..
make -j$(nproc)
```

## Usage

```bash
# Default: decoded signal topics only (recommended when using DBC)
./blf2mcap --blf input.blf --dbc config.dbc --out output.mcap

# Also include raw CAN frame topics
./blf2mcap --blf input.blf --dbc config.dbc --out output.mcap --with-raw

# Raw only (no DBC decoding)
./blf2mcap --blf input.blf --out output.mcap --raw-only

# Custom compression (lz4, zstd, or none; default: lz4, currently hardcoded to none)
./blf2mcap --blf input.blf --dbc config.dbc --out output.mcap --compression zstd

# Show help
./blf2mcap --help
```

## Topic Format

Each unique CAN ID generates two channel types:

- `/can/<MSG_NAME>/<CAN_ID_HEX>/decoded` — JSON with all decoded signals (default)
- `/can/<MSG_NAME>/<CAN_ID_HEX>/raw` — JSON with the raw CAN frame (only with `--with-raw`)

Examples:
- `/can/VCU/8DE11111/decoded`
- `/can/VCU/8DE11111/raw`
- `/can/EBS/98EFABCD/decoded`
- `/can/Unknown/98EFABCD/decoded`

CAN IDs are upper-case zero-padded hex (3 digits for standard IDs, 8 digits for extended IDs).
`MSG_NAME` is the message name from the DBC, or "Unknown" if the ID is not defined.

## JSON Formats

### Decoded message (`/decoded`)

Each signal from the DBC is flattened to the top level so it appears as an
independent field in Lichtblick / Foxglove Studio:

```json
{
  "can_id": 123456789,
  "message_name": "EBS",
  "channel": 3,
  "dlc": 8,
  "raw_data": "ffffffffffffffff",
  "timestamp_ns": 1785151000090781123,
  "VDC_LateralAcc": 16,
}
```

Each signal value is the **physical value** computed as `raw * factor + offset`,
as defined in the DBC. If a DBC signal name coincides with the reserved keys
(`can_id`, `message_name`, `channel`, `dlc`, `raw_data`, `timestamp_ns`,
`signals`), the signal is silently skipped.

### Raw message (`/raw`)
```json
{
  "can_id": 123456789,
  "message_name": "EBS",
  "channel": 3,
  "is_extended": false,
  "is_fd": false,
  "is_tx": false,
  "is_rtr": false,
  "dlc": 8,
  "data": "ffffffffffffffff",
  "timestamp_ns": 1785151000090781123
}
```

## Channel Metadata

Each channel includes metadata fields:

- `can_id` — decimal CAN arbitration ID
- `can_id_hex` — 8-digit upper-case hex CAN ID (e.g. `98EFABCD`)
- `message_name` — DBC message name (e.g. `EBS`)
- `is_extended` — `true`/`false`

## MCAP File Structure

The output file is a fully MCAP-compliant indexed file:

```
[ Magic ]
[ Header ]
[ Schema records (raw schema + per-channel decoded schemas) ]
[ Channel records (decoded channels only, unless --with-raw) ]
[ Chunk record containing all Message + MessageIndex records ]
[ DataEnd ]
[ Summary: Statistics + duplicate Schemas + duplicate Channels + ChunkIndex ]
[ SummaryOffset: empty (no extra groups) ]
[ Footer (with summary_start, summary_offset_start, summary_crc) ]
[ Magic ]
```

This structure enables efficient random access — Lichtblick / Foxglove Studio /
`McapIndexedReader` can seek to messages by time and channel without scanning the
whole file.

## Implementation Notes

- The MCAP writer is implemented from scratch to avoid hashing/linking issues
  encountered with the foxglove/mcap library. It follows the MCAP specification
  at https://mcap.dev/spec.
- All messages are written inside a single uncompressed Chunk, followed by
  per-channel MessageIndex records inside the same chunk.
- Summary CRC is computed incrementally as each summary record (op + length + body)
  is written. Per spec, the CRC covers the summary section, the (empty) summary
  offset section, the footer op + length, the summary_start field, and the
  summary_offset_start field — but NOT the summary_crc field itself.
- Both Little-Endian (Intel, `1`) and Big-Endian (Motorola, `0`) byte orders
  are supported per the DBC standard.
- Signed signals are sign-extended before factor/offset are applied.
- The DBC parser handles the standard format:
  `BO_ <id> <name>: <dlc> <transmitter>`
  `SG_ <name>: <start>|<length>@<order><sign> (<factor>,<offset>) [<min>|<max>] "<unit>" <receivers>`

## Troubleshooting

### Vector BLF not found

The Vector BLF library is included as a git submodule from `thirdparty/vector_blf`.
If the library is not found, run:

```bash
git submodule update --init --recursive
```

Then rebuild the project. The library `libVector_BLF.so` will be created in the `build/` directory.

### Timestamps appear in 1970

The BLF file must contain valid `FileStatistics` (most Vector BLF files do). If timestamps
are zero, the file may have been recorded with relative timestamps only.

### No decoded signals appearing

Ensure the DBC file defines the CAN ID. Check the `message_name` in the topic —
if it shows `Unknown`, the ID is not in the DBC. The `decoded` channel for that ID
will still exist with the fixed fields (`can_id`, `raw_data`, `timestamp_ns`, etc.)
but no signal fields. If no `decoded` channel exists at all, check that you are not
using `--no-decoded`.

The DBC parser expects standard DBC syntax. Multiplexed signals are recognized
and their values are extracted.
