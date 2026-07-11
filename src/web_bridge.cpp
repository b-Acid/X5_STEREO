#include "web_bridge.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>

// Minimal JSON parsing/generation without external deps
// We use cjson which is already linked in the project.
#include <cjson/cJSON.h>

// ---------------------------------------------------------------------------
bool WebBridge::init(const std::string &socket_path, uint32_t width, uint32_t height)
{
    width_  = width;
    height_ = height;

    // ---- Shared memory ----
    shm_size_ = (size_t)SHM_FRAME_SIZE * 2 + sizeof(ShmHeader);
    // Recalculate dynamically based on actual frame size
    uint32_t frame_bytes = width * height * 3 / 2;
    shm_size_ = (size_t)frame_bytes * 2 + sizeof(ShmHeader);

    // Remove stale shm if it exists
    shm_unlink(SHM_NAME);

    shm_fd_ = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_fd_ < 0) {
        fprintf(stderr, "[WebBridge] shm_open failed: %s\n", strerror(errno));
        return false;
    }
    if (ftruncate(shm_fd_, (off_t)shm_size_) != 0) {
        fprintf(stderr, "[WebBridge] ftruncate failed: %s\n", strerror(errno));
        close(shm_fd_); shm_fd_ = -1;
        return false;
    }
    shm_ptr_ = mmap(nullptr, shm_size_, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
    if (shm_ptr_ == MAP_FAILED) {
        fprintf(stderr, "[WebBridge] mmap failed: %s\n", strerror(errno));
        close(shm_fd_); shm_fd_ = -1;
        shm_ptr_ = nullptr;
        return false;
    }
    memset(shm_ptr_, 0, shm_size_);

    // Initialize header
    ShmHeader *hdr = reinterpret_cast<ShmHeader *>(shm_ptr_);
    hdr->magic        = SHM_MAGIC;
    hdr->width        = width;
    hdr->height       = height;
    hdr->seq          = 0;
    hdr->left_size    = frame_bytes;
    hdr->right_size   = frame_bytes;
    hdr->left_offset  = sizeof(ShmHeader);
    hdr->right_offset = sizeof(ShmHeader) + frame_bytes;

    fprintf(stderr, "[WebBridge] shm created: %s  size=%zu bytes\n", SHM_NAME, shm_size_);

    // ---- Unix Domain Socket ----
    socket_path_ = socket_path;
    unlink(socket_path_.c_str());

    listen_fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        fprintf(stderr, "[WebBridge] socket() failed: %s\n", strerror(errno));
        return false;
    }

    struct sockaddr_un addr = {};
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, socket_path_.c_str(), sizeof(addr.sun_path) - 1);

    if (bind(listen_fd_, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        fprintf(stderr, "[WebBridge] bind() failed: %s\n", strerror(errno));
        close(listen_fd_); listen_fd_ = -1;
        return false;
    }
    chmod(socket_path_.c_str(), 0666);

    if (listen(listen_fd_, 5) != 0) {
        fprintf(stderr, "[WebBridge] listen() failed: %s\n", strerror(errno));
        close(listen_fd_); listen_fd_ = -1;
        return false;
    }

    // Set non-blocking so accept() doesn't hang when shutdown
    int flags = fcntl(listen_fd_, F_GETFL, 0);
    fcntl(listen_fd_, F_SETFL, flags | O_NONBLOCK);

    fprintf(stderr, "[WebBridge] Unix socket listening: %s\n", socket_path_.c_str());

    running_ = true;
    ctrl_thread_ = std::thread(&WebBridge::control_thread_fn, this);

    return true;
}

// ---------------------------------------------------------------------------
void WebBridge::update_frame(const uint8_t *left_data,  uint32_t left_size,
                              const uint8_t *right_data, uint32_t right_size,
                              uint64_t timestamp_ns)
{
    if (!shm_ptr_) return;

    std::lock_guard<std::mutex> lg(frame_mtx_);

    ShmHeader *hdr = reinterpret_cast<ShmHeader *>(shm_ptr_);
    uint8_t   *base = reinterpret_cast<uint8_t *>(shm_ptr_);

    uint32_t frame_bytes = width_ * height_ * 3 / 2;
    uint32_t actual_left  = (left_size  > 0) ? left_size  : frame_bytes;
    uint32_t actual_right = (right_size > 0) ? right_size : frame_bytes;

    // Cap to what fits in shm
    if (actual_left  > frame_bytes) actual_left  = frame_bytes;
    if (actual_right > frame_bytes) actual_right = frame_bytes;

    if (left_data && actual_left > 0)
        memcpy(base + hdr->left_offset,  left_data,  actual_left);
    if (right_data && actual_right > 0)
        memcpy(base + hdr->right_offset, right_data, actual_right);

    hdr->left_size    = actual_left;
    hdr->right_size   = actual_right;
    hdr->timestamp_ns = timestamp_ns;
    // seq increment last (acts as "write complete" signal to reader)
    __atomic_fetch_add(&hdr->seq, 1, __ATOMIC_RELEASE);
}

// ---------------------------------------------------------------------------
// Control thread: accept connections, read JSON, dispatch to handler
// ---------------------------------------------------------------------------
static std::string recv_line(int fd)
{
    std::string line;
    char c;
    while (true) {
        ssize_t n = recv(fd, &c, 1, 0);
        if (n <= 0) return line;
        if (c == '\n') return line;
        line += c;
    }
}

static std::string build_response(const CtrlResponse &resp)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok",        resp.ok        ? 1 : 0);
    cJSON_AddBoolToObject(root, "recording", resp.recording ? 1 : 0);
    cJSON_AddNumberToObject(root, "frames",  (double)resp.frames);
    cJSON_AddStringToObject(root, "file",    resp.file.c_str());
    if (!resp.ok && !resp.error.empty())
        cJSON_AddStringToObject(root, "error", resp.error.c_str());
    char *s = cJSON_PrintUnformatted(root);
    std::string out(s);
    cJSON_free(s);
    cJSON_Delete(root);
    out += "\n";
    return out;
}

static bool parse_request(const std::string &json_str, CtrlRequest &req)
{
    cJSON *root = cJSON_Parse(json_str.c_str());
    if (!root) return false;

    cJSON *cmd_item = cJSON_GetObjectItem(root, "cmd");
    if (!cmd_item || !cJSON_IsString(cmd_item)) {
        cJSON_Delete(root);
        return false;
    }
    std::string cmd(cmd_item->valuestring);

    if      (cmd == "start_record") req.cmd = CtrlCmd::START_RECORD;
    else if (cmd == "stop_record")  req.cmd = CtrlCmd::STOP_RECORD;
    else if (cmd == "capture")      req.cmd = CtrlCmd::CAPTURE;
    else if (cmd == "set_isp")      req.cmd = CtrlCmd::SET_ISP;
    else if (cmd == "get_status")   req.cmd = CtrlCmd::GET_STATUS;
    else if (cmd == "auto_awb")     req.cmd = CtrlCmd::AUTO_AWB;
    else { cJSON_Delete(root); return false; }

    cJSON *dir = cJSON_GetObjectItem(root, "output_dir");
    if (dir && cJSON_IsString(dir)) req.output_dir = dir->valuestring;

    cJSON *fps_item = cJSON_GetObjectItem(root, "fps");
    if (fps_item && cJSON_IsNumber(fps_item)) req.fps = (uint32_t)fps_item->valueint;

    auto get_float = [&](const char *key, float &out) {
        cJSON *it = cJSON_GetObjectItem(root, key);
        if (it && cJSON_IsNumber(it)) out = (float)it->valuedouble;
    };
    get_float("exp_time",  req.exp_time);
    get_float("again",     req.again);
    get_float("dgain",     req.dgain);
    get_float("awb_rgain",  req.awb_rgain);
    get_float("awb_grgain", req.awb_grgain);
    get_float("awb_gbgain", req.awb_gbgain);
    get_float("awb_bgain",  req.awb_bgain);

    cJSON_Delete(root);
    return true;
}

void WebBridge::control_thread_fn()
{
    fprintf(stderr, "[WebBridge] control thread started\n");

    fd_set read_fds;
    struct timeval tv;

    while (running_) {
        FD_ZERO(&read_fds);
        FD_SET(listen_fd_, &read_fds);
        tv.tv_sec  = 0;
        tv.tv_usec = 200000;  // 200ms timeout for clean shutdown

        int sel = select(listen_fd_ + 1, &read_fds, nullptr, nullptr, &tv);
        if (sel <= 0) continue;

        struct sockaddr_un client_addr = {};
        socklen_t client_len = sizeof(client_addr);
        int client_fd = accept(listen_fd_, (struct sockaddr *)&client_addr, &client_len);
        if (client_fd < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK)
                fprintf(stderr, "[WebBridge] accept error: %s\n", strerror(errno));
            continue;
        }

        // Set per-connection timeout
        struct timeval conn_tv = {5, 0};
        setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &conn_tv, sizeof(conn_tv));

        // Read one newline-terminated JSON command
        std::string line = recv_line(client_fd);
        if (line.empty()) { close(client_fd); continue; }

        CtrlRequest req;
        CtrlResponse resp;

        if (!parse_request(line, req)) {
            resp.ok    = false;
            resp.error = "invalid JSON or unknown cmd";
        } else if (cmd_handler_) {
            resp = cmd_handler_(req);
        } else {
            resp.ok    = false;
            resp.error = "no handler registered";
        }

        std::string reply = build_response(resp);
        send(client_fd, reply.c_str(), reply.size(), MSG_NOSIGNAL);
        close(client_fd);
    }

    fprintf(stderr, "[WebBridge] control thread exiting\n");
}

// ---------------------------------------------------------------------------
void WebBridge::shutdown()
{
    running_ = false;
    if (ctrl_thread_.joinable()) ctrl_thread_.join();

    if (listen_fd_ >= 0) {
        close(listen_fd_);
        listen_fd_ = -1;
        unlink(socket_path_.c_str());
    }

    if (shm_ptr_ && shm_ptr_ != MAP_FAILED) {
        munmap(shm_ptr_, shm_size_);
        shm_ptr_ = nullptr;
    }
    if (shm_fd_ >= 0) {
        close(shm_fd_);
        shm_fd_ = -1;
        shm_unlink(SHM_NAME);
    }
    fprintf(stderr, "[WebBridge] shutdown complete\n");
}

WebBridge::~WebBridge()
{
    shutdown();
}
