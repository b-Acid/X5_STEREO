#pragma once
#include <stdint.h>
#include <string>
#include <atomic>
#include <thread>
#include <functional>
#include <mutex>

// ---------------------------------------------------------------------------
// Shared memory layout for preview frames
// ---------------------------------------------------------------------------
#define SHM_NAME    "/stereo_preview"
// 1088*1280*3/2 = 2088960 bytes per NV12 frame, x2 for left+right + header
#define SHM_FRAME_SIZE  (1088u * 1280u * 3u / 2u)
#define SHM_SIZE        (SHM_FRAME_SIZE * 2u + 128u)

struct ShmHeader {
    uint32_t magic;          // 0xCAFEBABE
    uint32_t width;
    uint32_t height;
    uint32_t seq;            // incremented each frame; Python detects new frame
    uint64_t timestamp_ns;
    uint32_t left_size;
    uint32_t right_size;
    uint32_t left_offset;    // byte offset from start of ShmHeader to left data
    uint32_t right_offset;   // byte offset from start of ShmHeader to right data
    uint8_t  _pad[88];       // pad to 128 bytes so data is nicely aligned
};
static_assert(sizeof(ShmHeader) == 128, "ShmHeader must be 128 bytes");

static constexpr uint32_t SHM_MAGIC = 0xCAFEBABEu;

// ---------------------------------------------------------------------------
// Control command types (Python → C++)
// ---------------------------------------------------------------------------
enum class CtrlCmd {
    START_RECORD,
    STOP_RECORD,
    CAPTURE,
    SET_ISP,
    GET_STATUS,
    AUTO_AWB,   // re-run auto AWB convergence then lock both cameras
};

struct CtrlRequest {
    CtrlCmd     cmd;
    std::string output_dir;   // for START_RECORD / CAPTURE
    uint32_t    fps = 0;      // for START_RECORD (0 = keep current)
    // ISP params (for SET_ISP)
    float exp_time = 0.0f;
    float again    = 0.0f;
    float dgain    = 0.0f;
    float awb_rgain  = 0.0f;
    float awb_grgain = 0.0f;
    float awb_gbgain = 0.0f;
    float awb_bgain  = 0.0f;
};

struct CtrlResponse {
    bool        ok        = false;
    bool        recording = false;
    uint32_t    frames    = 0;
    std::string file;
    std::string error;
};

// ---------------------------------------------------------------------------
// WebBridge
//   - Creates POSIX shared memory, writes NV12 frames each tick
//   - Listens on Unix Domain Socket for JSON control commands
// ---------------------------------------------------------------------------
class WebBridge {
public:
    // Callback type: called from control thread when a command arrives.
    // The handler MUST be thread-safe (called from control thread, not main).
    using CmdHandler = std::function<CtrlResponse(const CtrlRequest &)>;

    WebBridge() = default;
    ~WebBridge();

    // Initialize shared memory and start Unix socket listener.
    // socket_path: e.g. "/tmp/stereo_ctrl.sock"
    // width/height: NV12 frame dimensions
    bool init(const std::string &socket_path, uint32_t width, uint32_t height);

    // Write a new frame pair into shared memory.
    // left_data / right_data: pointers to NV12 (Y+UV) data
    // left_size / right_size: byte lengths
    void update_frame(const uint8_t *left_data,  uint32_t left_size,
                      const uint8_t *right_data, uint32_t right_size,
                      uint64_t timestamp_ns);

    // Set the handler that processes commands from the Python service.
    void set_cmd_handler(CmdHandler h) { cmd_handler_ = std::move(h); }

    // Graceful shutdown
    void shutdown();

private:
    void control_thread_fn();

    // Shared memory
    int      shm_fd_    = -1;
    void    *shm_ptr_   = nullptr;
    size_t   shm_size_  = 0;
    uint32_t width_     = 0;
    uint32_t height_    = 0;

    // Unix socket
    int         listen_fd_     = -1;
    std::string socket_path_;

    // Control thread
    std::thread       ctrl_thread_;
    std::atomic<bool> running_{false};

    CmdHandler cmd_handler_;
    std::mutex frame_mtx_;  // protects shm writes
};
