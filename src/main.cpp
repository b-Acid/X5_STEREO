#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <cerrno>
#include <atomic>
#include <thread>
#include <chrono>
#include <string>
#include <mutex>
#include <sys/stat.h>
#include <time.h>

#include <hbn_api.h>
#include <hb_mem_mgr.h>

#include "camera.h"
#include "recorder.h"
#include "sync.h"
#include "web_bridge.h"

// ---------------------------------------------------------------------------
static std::atomic<bool> g_running{true};
static void sig_handler(int) { g_running = false; }

static std::string make_output_path(const std::string &dir)
{
    time_t now = time(nullptr);
    struct tm tm_val;
    localtime_r(&now, &tm_val);
    char buf[64];
    strftime(buf, sizeof(buf), "stereo_%Y%m%d_%H%M%S.sraw", &tm_val);
    return dir + "/" + buf;
}

static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: %s [options]\n"
        "  --output-dir <dir>   Output directory (default: .)\n"
        "  --fps <n>            Frame rate (default: 30)\n"
        "  --width <n>          Output width (default: 1088)\n"
        "  --height <n>         Output height (default: 1280)\n"
        "  --duration <s>       Record for <s> seconds, 0=unlimited (default: 0)\n"
        "  --no-web             Disable web bridge (Unix socket + shared memory)\n"
        "\n"
        "ISP mode (choose one):\n"
        "  (default)            Auto AE/AWB, wait for convergence, then lock both cameras\n"
        "  --exp <s>            Manual: exposure time in seconds (e.g. 0.01)\n"
        "  --again <x>          Manual: analog gain (default: 1.0)\n"
        "  --dgain <x>          Manual: digital gain (default: 1.0)\n"
        "  --awb-rgain <x>      Manual: AWB R gain\n"
        "  --awb-grgain <x>     Manual: AWB Gr gain\n"
        "  --awb-gbgain <x>     Manual: AWB Gb gain\n"
        "  --awb-bgain <x>      Manual: AWB B gain\n"
        "  --help               Show this help\n",
        prog);
}

// ---------------------------------------------------------------------------
struct CaptureCtx {
    CameraChannel  *ch;
    SyncQueue      *sync;
    bool            is_left;
    std::atomic<uint64_t> frames_captured{0};
};

static void capture_thread(CaptureCtx *ctx)
{
    const char *side = ctx->is_left ? "left" : "right";
    hbn_vnode_handle_t vnode = ctx->ch->getframe_fd();

    while (g_running) {
        hbn_vnode_image_t img;
        int ret = hbn_vnode_getframe(vnode, 0, 200, &img);
        if (ret != 0) {
            if (!g_running) break;
            continue;
        }
        ctx->frames_captured.fetch_add(1);

        if (ctx->is_left)
            ctx->sync->push_left(img);
        else
            ctx->sync->push_right(img);

        // Release VIN buffer back to the driver
        hbn_vnode_releaseframe(vnode, 0, &img);
    }
    fprintf(stderr, "[%s] capture thread done, captured=%lu\n",
            side, (unsigned long)ctx->frames_captured.load());
}

// ---------------------------------------------------------------------------
int main(int argc, char **argv)
{
    std::string output_dir = "/home/sunrise/record_data";
    uint32_t fps      = 30;
    uint32_t width    = 1088;   // VSE output width (NV12)
    uint32_t height   = 1280;   // VSE output height
    uint32_t duration = 0;
    float exp_time   = 0.0f;
    float again      = 1.0f;
    float dgain      = 1.0f;
    float awb_rgain  = 0.0f;
    float awb_grgain = 0.0f;
    float awb_gbgain = 0.0f;
    float awb_bgain  = 0.0f;
    bool  enable_web = true;

    for (int i = 1; i < argc; ++i) {
        if      (strcmp(argv[i], "--output-dir") == 0 && i+1 < argc) output_dir  = argv[++i];
        else if (strcmp(argv[i], "--fps")        == 0 && i+1 < argc) fps         = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--width")      == 0 && i+1 < argc) width       = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--height")     == 0 && i+1 < argc) height      = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--duration")   == 0 && i+1 < argc) duration    = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--exp")        == 0 && i+1 < argc) exp_time    = atof(argv[++i]);
        else if (strcmp(argv[i], "--again")      == 0 && i+1 < argc) again       = atof(argv[++i]);
        else if (strcmp(argv[i], "--dgain")      == 0 && i+1 < argc) dgain       = atof(argv[++i]);
        else if (strcmp(argv[i], "--awb-rgain")  == 0 && i+1 < argc) awb_rgain  = atof(argv[++i]);
        else if (strcmp(argv[i], "--awb-grgain") == 0 && i+1 < argc) awb_grgain = atof(argv[++i]);
        else if (strcmp(argv[i], "--awb-gbgain") == 0 && i+1 < argc) awb_gbgain = atof(argv[++i]);
        else if (strcmp(argv[i], "--awb-bgain")  == 0 && i+1 < argc) awb_bgain  = atof(argv[++i]);
        else if (strcmp(argv[i], "--no-web")     == 0) enable_web = false;
        else if (strcmp(argv[i], "--help") == 0) { usage(argv[0]); return 0; }
        else { fprintf(stderr, "Unknown option: %s\n", argv[i]); usage(argv[0]); return 1; }
    }

    mkdir(output_dir.c_str(), 0755);

    CameraConfig cam_cfg;
    cam_cfg.width    = width;
    cam_cfg.height   = height;
    cam_cfg.fps      = fps;
    cam_cfg.exp_time  = exp_time;
    cam_cfg.again     = again;
    cam_cfg.dgain     = dgain;
    cam_cfg.awb_rgain = awb_rgain;
    cam_cfg.awb_grgain= awb_grgain;
    cam_cfg.awb_gbgain= awb_gbgain;
    cam_cfg.awb_bgain = awb_bgain;

    // NV12 frame: width*height*3/2 bytes
    uint32_t frame_size = width * height * 3 / 2;
    fprintf(stderr, "[main] output_dir=%s fps=%u %ux%u duration=%us\n",
            output_dir.c_str(), fps, width, height, duration);
    fprintf(stderr, "[main] NV12 frame_size=%u bytes, throughput=~%.1f MB/s\n",
            frame_size, 2.0 * fps * frame_size / 1e6);

    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);

    hb_mem_module_open();

    // Left:  MIPI host 2 (vcon@2, I2C bus4, addr 0x33)
    // Right: MIPI host 0 (vcon@0, I2C bus6, addr 0x32)
    CameraChannel left_ch, right_ch;

    int ret = camera_init(left_ch, cam_cfg, 2);
    if (ret != 0) {
        fprintf(stderr, "[main] Failed to init left camera\n");
        hb_mem_module_close();
        return 1;
    }
    ret = camera_init(right_ch, cam_cfg, 0);
    if (ret != 0) {
        fprintf(stderr, "[main] Failed to init right camera\n");
        camera_destroy(left_ch);
        hb_mem_module_close();
        return 1;
    }

    // ---------------------------------------------------------------------------
    // Recording state (controlled by WebBridge commands or started immediately)
    // ---------------------------------------------------------------------------
    std::atomic<bool>     recording{false};
    std::atomic<uint32_t> frame_counter{0};
    std::atomic<uint32_t> capture_fps{fps};   // actual recording fps (may be < sensor fps)
    std::mutex            recorder_mtx;
    Recorder              recorder;
    std::string           current_file;
    std::string           default_output_dir = output_dir;

    // In web mode, recording is started on demand via the web UI.
    // In no-web mode (--no-web), start recording immediately.
    if (!enable_web) {
        current_file = make_output_path(output_dir);
        fprintf(stderr, "[main] Recording to: %s\n", current_file.c_str());
        if (!recorder.open(current_file, width, height, fps)) {
            camera_destroy(right_ch);
            camera_destroy(left_ch);
            hb_mem_module_close();
            return 1;
        }
        recording = true;
    }

    // ---------------------------------------------------------------------------
    // WebBridge setup
    // ---------------------------------------------------------------------------
    WebBridge web_bridge;

    if (enable_web) {
        if (!web_bridge.init("/tmp/stereo_ctrl.sock", width, height)) {
            fprintf(stderr, "[main] WebBridge init failed (continuing without web)\n");
        } else {
            web_bridge.set_cmd_handler([&](const CtrlRequest &req) -> CtrlResponse {
                CtrlResponse resp;

                if (req.cmd == CtrlCmd::GET_STATUS) {
                    resp.ok        = true;
                    resp.recording = recording.load();
                    resp.frames    = frame_counter.load();
                    resp.file      = current_file;
                    return resp;
                }

                if (req.cmd == CtrlCmd::START_RECORD) {
                    std::lock_guard<std::mutex> lg(recorder_mtx);
                    if (recording) {
                        resp.ok    = false;
                        resp.error = "already recording";
                        return resp;
                    }
                    std::string dir = req.output_dir.empty() ? default_output_dir : req.output_dir;
                    mkdir(dir.c_str(), 0755);
                    current_file = make_output_path(dir);
                    uint32_t rec_fps = (req.fps > 0 && req.fps <= fps) ? req.fps : fps;
                    capture_fps = rec_fps;
                    frame_counter = 0;
                    if (!recorder.open(current_file, width, height, rec_fps)) {
                        resp.ok    = false;
                        resp.error = "failed to open output file";
                        return resp;
                    }
                    recording = true;
                    resp.ok        = true;
                    resp.recording = true;
                    resp.file      = current_file;
                    fprintf(stderr, "[main] Web: START recording → %s\n", current_file.c_str());
                    return resp;
                }

                if (req.cmd == CtrlCmd::STOP_RECORD) {
                    std::lock_guard<std::mutex> lg(recorder_mtx);
                    if (!recording) {
                        resp.ok    = false;
                        resp.error = "not recording";
                        return resp;
                    }
                    recording = false;
                    recorder.close();
                    resp.ok        = true;
                    resp.recording = false;
                    resp.frames    = frame_counter.load();
                    resp.file      = current_file;
                    fprintf(stderr, "[main] Web: STOP recording\n");
                    return resp;
                }

                if (req.cmd == CtrlCmd::CAPTURE) {
                    // Capture is handled by writing a single frame via the recorder
                    // For a PNG snapshot we signal through a flag; for simplicity
                    // here we just report OK — the Python layer handles PNG via shm.
                    resp.ok        = true;
                    resp.recording = recording.load();
                    resp.frames    = frame_counter.load();
                    return resp;
                }

                if (req.cmd == CtrlCmd::SET_ISP) {
                    hbn_isp_exposure_attr_t exp_attr = {};
                    hbn_isp_get_exposure_attr(left_ch.isp_node_handle, &exp_attr);
                    if (req.exp_time > 0.0f) {
                        exp_attr.mode = HBN_ISP_MODE_MANUAL;
                        exp_attr.manual_attr.exp_time = req.exp_time;
                        if (req.again > 0.0f)  exp_attr.manual_attr.again  = req.again;
                        if (req.dgain > 0.0f)  exp_attr.manual_attr.dgain  = req.dgain;
                        int r = hbn_isp_set_exposure_attr(left_ch.isp_node_handle, &exp_attr);
                        if (r == 0) hbn_isp_set_exposure_attr(right_ch.isp_node_handle, &exp_attr);
                    }
                    if (req.awb_rgain > 0.0f) {
                        hbn_isp_awb_attr_t awb_attr = {};
                        hbn_isp_get_awb_attr(left_ch.isp_node_handle, &awb_attr);
                        awb_attr.mode = HBN_ISP_MODE_MANUAL;
                        awb_attr.manual_attr.gain.rgain  = req.awb_rgain;
                        awb_attr.manual_attr.gain.grgain = req.awb_grgain;
                        awb_attr.manual_attr.gain.gbgain = req.awb_gbgain;
                        awb_attr.manual_attr.gain.bgain  = req.awb_bgain;
                        int r = hbn_isp_set_awb_attr(left_ch.isp_node_handle, &awb_attr);
                        if (r == 0) hbn_isp_set_awb_attr(right_ch.isp_node_handle, &awb_attr);
                    }
                    resp.ok        = true;
                    resp.recording = recording.load();
                    fprintf(stderr, "[main] Web: SET_ISP exp=%.4f again=%.2f dgain=%.2f\n",
                            req.exp_time, req.again, req.dgain);
                    return resp;
                }

                if (req.cmd == CtrlCmd::AUTO_AWB) {
                    // Unlock both cameras, let AWB run, re-lock, then apply
                    // a fixed warm-correction: R*0.942, B*1.130 to remove yellow cast.
                    float r_corr  = req.awb_rgain  > 0.0f ? req.awb_rgain  : 0.942f;
                    float b_corr  = req.awb_bgain  > 0.0f ? req.awb_bgain  : 1.130f;
                    float gr_corr = req.awb_grgain > 0.0f ? req.awb_grgain : 1.000f;
                    float gb_corr = req.awb_gbgain > 0.0f ? req.awb_gbgain : 1.000f;
                    std::thread([&left_ch, &right_ch, r_corr, b_corr, gr_corr, gb_corr]() {
                        // Unlock: set both back to auto mode
                        hbn_isp_awb_attr_t awb = {};
                        hbn_isp_get_awb_attr(left_ch.isp_node_handle, &awb);
                        awb.mode = HBN_ISP_MODE_AUTO;
                        hbn_isp_set_awb_attr(left_ch.isp_node_handle, &awb);
                        hbn_isp_set_awb_attr(right_ch.isp_node_handle, &awb);
                        hbn_isp_exposure_attr_t exp = {};
                        hbn_isp_get_exposure_attr(left_ch.isp_node_handle, &exp);
                        exp.mode = HBN_ISP_MODE_AUTO;
                        hbn_isp_set_exposure_attr(left_ch.isp_node_handle, &exp);
                        hbn_isp_set_exposure_attr(right_ch.isp_node_handle, &exp);
                        // Wait for convergence, then lock both cameras
                        camera_autolock_isp(left_ch, right_ch);
                        // Apply warm-correction on top of locked AWB gains
                        hbn_isp_awb_attr_t locked = {};
                        hbn_isp_get_awb_attr(left_ch.isp_node_handle, &locked);
                        locked.mode = HBN_ISP_MODE_MANUAL;
                        locked.manual_attr.gain.rgain  *= r_corr;
                        locked.manual_attr.gain.bgain  *= b_corr;
                        locked.manual_attr.gain.grgain *= gr_corr;
                        locked.manual_attr.gain.gbgain *= gb_corr;
                        hbn_isp_set_awb_attr(left_ch.isp_node_handle,  &locked);
                        hbn_isp_set_awb_attr(right_ch.isp_node_handle, &locked);
                        fprintf(stderr, "[main] AWB corrected: R=%.3f Gr=%.3f Gb=%.3f B=%.3f\n",
                                locked.manual_attr.gain.rgain, locked.manual_attr.gain.grgain,
                                locked.manual_attr.gain.gbgain, locked.manual_attr.gain.bgain);
                    }).detach();
                    resp.ok = true;
                    resp.recording = recording.load();
                    return resp;
                }

                resp.ok    = false;
                resp.error = "unknown command";
                return resp;
            });
        }
    }

    std::mutex write_mtx;

    auto consumer = [&](const StereoFrame &sf) {
        // VSE NV12: Y plane (plane 0) + UV plane (plane 1)
        const hb_mem_graphic_buf_t &lb = sf.left.buffer;
        const hb_mem_graphic_buf_t &rb = sf.right.buffer;

        uint32_t left_size  = (uint32_t)(lb.size[0] + lb.size[1]);
        uint32_t right_size = (uint32_t)(rb.size[0] + rb.size[1]);

        // Fallback: NV12 = width*height*3/2 bytes
        if (left_size  == 0) left_size  = width * height * 3 / 2;
        if (right_size == 0) right_size = width * height * 3 / 2;

        // Update preview shared memory for web server
        if (enable_web) {
            web_bridge.update_frame(
                reinterpret_cast<const uint8_t *>(lb.virt_addr[0]), left_size,
                reinterpret_cast<const uint8_t *>(rb.virt_addr[0]), right_size,
                sf.left.info.timestamps);
        }

        // Write to recorder if active, with frame-rate throttling
        if (recording.load()) {
            // Drop frames to match capture_fps: keep every (fps / capture_fps)-th frame
            static std::atomic<uint32_t> sensor_tick{0};
            uint32_t tick = sensor_tick.fetch_add(1);
            uint32_t step = fps / capture_fps.load();
            if (step > 1 && (tick % step) != 0) goto skip_write;

            FrameData fd;
            fd.frame_id     = frame_counter.fetch_add(1);
            fd.timestamp_ns = sf.left.info.timestamps;
            fd.sys_ts_ns    = sf.left.info.sys_timestamps;
            fd.left_data    = reinterpret_cast<const uint8_t *>(lb.virt_addr[0]);
            fd.left_size    = left_size;
            fd.right_data   = reinterpret_cast<const uint8_t *>(rb.virt_addr[0]);
            fd.right_size   = right_size;

            std::lock_guard<std::mutex> lg(recorder_mtx);
            if (recording.load())
                recorder.write_frame(fd);
        }
        skip_write:;
    };

    SyncQueue sync_queue(consumer);

    ret = camera_start(left_ch, cam_cfg);
    if (ret != 0) { fprintf(stderr, "[main] Failed to start left camera\n"); goto cleanup; }
    ret = camera_start(right_ch, cam_cfg);
    if (ret != 0) { fprintf(stderr, "[main] Failed to start right camera\n"); camera_stop(left_ch); goto cleanup; }

    if (cam_cfg.exp_time <= 0.0f) {
        // Auto mode: wait for convergence on left, then lock both
        camera_autolock_isp(left_ch, right_ch);
    }

    fprintf(stderr, "[main] Recording started. Press Ctrl+C to stop.\n");
    if (enable_web)
        fprintf(stderr, "[main] Web bridge active: socket=/tmp/stereo_ctrl.sock  shm=%s\n", SHM_NAME);

    {
        CaptureCtx left_ctx  = {&left_ch,  &sync_queue, true,  {0}};
        CaptureCtx right_ctx = {&right_ch, &sync_queue, false, {0}};

        std::thread left_thread(capture_thread,  &left_ctx);
        std::thread right_thread(capture_thread, &right_ctx);

        auto t_start = std::chrono::steady_clock::now();
        while (g_running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                               std::chrono::steady_clock::now() - t_start).count();
            fprintf(stderr, "\r[main] elapsed=%lds frames=%u size=%.1f MB   ",
                    (long)elapsed, (unsigned)frame_counter.load(),
                    (double)recorder.bytes_written() / 1e6);
            fflush(stderr);
            if (duration > 0 && (uint32_t)elapsed >= duration)
                g_running = false;
        }
        fprintf(stderr, "\n[main] Stopping...\n");
        left_thread.join();
        right_thread.join();
    }

    camera_stop(left_ch);
    camera_stop(right_ch);

cleanup:
    if (enable_web) web_bridge.shutdown();
    camera_destroy(right_ch);
    camera_destroy(left_ch);
    {
        std::lock_guard<std::mutex> lg(recorder_mtx);
        recorder.close();
    }
    hb_mem_module_close();

    fprintf(stderr, "[main] Done. Recorded %u frames (%.1f MB) to %s\n",
            (unsigned)frame_counter.load(),
            (double)recorder.bytes_written() / 1e6,
            current_file.c_str());
    return 0;
}
