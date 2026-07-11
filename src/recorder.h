#pragma once
#include <stdint.h>
#include <string>

// .sraw file format constants
static constexpr uint8_t SRAW_MAGIC[8]   = {'S','R','A','W','\x00','\x01','\x00','\x00'};
static constexpr uint32_t SRAW_VERSION   = 1;
static constexpr uint32_t SRAW_FMT_NV12  = 0;
static constexpr uint32_t FRAME_MARKER   = 0xF1A4E01u;  // 0x0F1A4E01

#pragma pack(push, 1)
struct SrawFileHeader {
    uint8_t  magic[8];
    uint32_t version;
    uint32_t width;
    uint32_t height;
    uint32_t fps;
    uint32_t format;      // 0 = NV12
    uint32_t reserved;
};  // 32 bytes total

struct SrawFrameHeader {
    uint32_t marker;         // FRAME_MARKER
    uint32_t frame_id;
    uint64_t timestamp_ns;   // left camera hardware timestamp
    uint64_t sys_ts_ns;      // system timestamp
    uint32_t left_size;
    uint32_t right_size;
};  // 32 bytes total
#pragma pack(pop)

struct FrameData {
    uint32_t frame_id;
    uint64_t timestamp_ns;
    uint64_t sys_ts_ns;
    const uint8_t *left_data;
    uint32_t left_size;
    const uint8_t *right_data;
    uint32_t right_size;
};

class Recorder {
public:
    Recorder() = default;
    ~Recorder();

    // Open output file, write file header.
    bool open(const std::string &path, uint32_t width, uint32_t height,
              uint32_t fps);
    // Write one stereo frame pair.
    bool write_frame(const FrameData &frame);
    // Flush and close.
    void close();

    uint32_t frame_count() const { return frame_count_; }
    uint64_t bytes_written() const { return bytes_written_; }

private:
    int      fd_          = -1;
    uint32_t frame_count_ = 0;
    uint64_t bytes_written_ = 0;
};
