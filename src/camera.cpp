#include "camera.h"
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>

#define CAM_ERR(ret, msg) do { \
    if ((ret) != 0) { \
        fprintf(stderr, "[camera] %s: ret=%d\n", (msg), (int)(ret)); \
        return (ret); \
    } \
} while (0)

// ---------------------------------------------------------------------------
static int creat_camera_node(camera_config_t *cam_cfg, camera_handle_t *cam_fd)
{
    int ret = hbn_camera_create(cam_cfg, cam_fd);
    CAM_ERR(ret, "hbn_camera_create");
    return 0;
}

// ---------------------------------------------------------------------------
static int creat_vin_node(CameraChannel &ch)
{
    vp_sensor_config_t &sc = ch.sensor_config;
    uint32_t hw_id = sc.vin_node_attr->cim_attr.mipi_rx;
    int ret;

    ret = hbn_vnode_open(HB_VIN, hw_id, AUTO_ALLOC_ID, &ch.vin_node_handle);
    CAM_ERR(ret, "hbn_vnode_open HB_VIN");

    ret = hbn_vnode_set_attr(ch.vin_node_handle, sc.vin_node_attr);
    CAM_ERR(ret, "hbn_vnode_set_attr VIN");

    ret = hbn_vnode_set_ichn_attr(ch.vin_node_handle, 0, sc.vin_ichn_attr);
    CAM_ERR(ret, "hbn_vnode_set_ichn_attr VIN");

    ret = hbn_vnode_set_ochn_attr(ch.vin_node_handle, 0, sc.vin_ochn_attr);
    CAM_ERR(ret, "hbn_vnode_set_ochn_attr VIN");

    hbn_buf_alloc_attr_t alloc = {};
    alloc.buffers_num = 3;
    alloc.is_contig   = 1;
    alloc.flags = HB_MEM_USAGE_CPU_READ_OFTEN
                | HB_MEM_USAGE_CPU_WRITE_OFTEN
                | HB_MEM_USAGE_CACHED
                | HB_MEM_USAGE_HW_CIM
                | HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF;
    ret = hbn_vnode_set_ochn_buf_attr(ch.vin_node_handle, 0, &alloc);
    CAM_ERR(ret, "hbn_vnode_set_ochn_buf_attr VIN");

    // vin_attr_ex: mclk configuration
    vin_attr_ex_t vin_attr_ex = {};
    if (!ch.csi_config.mclk_is_not_configed && sc.vin_attr_ex) {
        vin_attr_ex.vin_attr_ex_mask = sc.vin_attr_ex->vin_attr_ex_mask;
        vin_attr_ex.mclk_ex_attr.mclk_freq = sc.vin_attr_ex->mclk_ex_attr.mclk_freq;
        uint64_t mask = vin_attr_ex.vin_attr_ex_mask;
        for (uint8_t i = 0; i < VIN_ATTR_EX_INVALID; i++) {
            if ((mask & (1 << i)) == 0) continue;
            vin_attr_ex.ex_attr_type = (vin_attr_ex_type_s)i;
            ret = hbn_vnode_set_attr_ex(ch.vin_node_handle, &vin_attr_ex);
            CAM_ERR(ret, "hbn_vnode_set_attr_ex VIN mclk");
        }
    }

    return 0;
}

// ---------------------------------------------------------------------------
static int creat_isp_node(CameraChannel &ch)
{
    vp_sensor_config_t &sc = ch.sensor_config;
    int ret;

    ret = hbn_vnode_open(HB_ISP, 0, AUTO_ALLOC_ID, &ch.isp_node_handle);
    CAM_ERR(ret, "hbn_vnode_open HB_ISP");

    ret = hbn_vnode_set_attr(ch.isp_node_handle, sc.isp_attr);
    CAM_ERR(ret, "hbn_vnode_set_attr ISP");

    ret = hbn_vnode_set_ochn_attr(ch.isp_node_handle, 0, sc.isp_ochn_attr);
    CAM_ERR(ret, "hbn_vnode_set_ochn_attr ISP");

    ret = hbn_vnode_set_ichn_attr(ch.isp_node_handle, 0, sc.isp_ichn_attr);
    CAM_ERR(ret, "hbn_vnode_set_ichn_attr ISP");

    hbn_buf_alloc_attr_t alloc = {};
    alloc.buffers_num = 3;
    alloc.is_contig   = 1;
    alloc.flags = HB_MEM_USAGE_CPU_READ_OFTEN
                | HB_MEM_USAGE_CPU_WRITE_OFTEN
                | HB_MEM_USAGE_CACHED
                | HB_MEM_USAGE_HW_ISP
                | HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF;
    ret = hbn_vnode_set_ochn_buf_attr(ch.isp_node_handle, 0, &alloc);
    CAM_ERR(ret, "hbn_vnode_set_ochn_buf_attr ISP");

    return 0;
}

// ---------------------------------------------------------------------------
static int creat_vse_node(CameraChannel &ch, uint32_t out_w, uint32_t out_h, uint32_t fps)
{
    int ret;
    uint32_t hw_id = 0;

    // Get input dimensions from ISP input channel
    isp_ichn_attr_t isp_ichn = {};
    ret = hbn_vnode_get_ichn_attr(ch.isp_node_handle, 0, &isp_ichn);
    CAM_ERR(ret, "hbn_vnode_get_ichn_attr ISP (for VSE input size)");
    uint32_t input_w = isp_ichn.width;
    uint32_t input_h = isp_ichn.height;

    vse_attr_t vse_attr = {};
    ret = hbn_vnode_open(HB_VSE, hw_id, AUTO_ALLOC_ID, &ch.vse_node_handle);
    CAM_ERR(ret, "hbn_vnode_open HB_VSE");

    ret = hbn_vnode_set_attr(ch.vse_node_handle, &vse_attr);
    CAM_ERR(ret, "hbn_vnode_set_attr VSE");

    vse_ichn_attr_t vse_ichn = {};
    ret = hbn_vnode_get_ichn_attr(ch.vse_node_handle, 0, &vse_ichn);
    CAM_ERR(ret, "hbn_vnode_get_ichn_attr VSE");
    vse_ichn.width     = input_w;
    vse_ichn.height    = input_h;
    vse_ichn.fmt       = FRM_FMT_NV12;
    vse_ichn.bit_width = 8;
    ret = hbn_vnode_set_ichn_attr(ch.vse_node_handle, 0, &vse_ichn);
    CAM_ERR(ret, "hbn_vnode_set_ichn_attr VSE");

    vse_ochn_attr_t vse_ochn = {};
    vse_ochn.chn_en    = CAM_TRUE;
    vse_ochn.roi.x     = 0;
    vse_ochn.roi.y     = 0;
    vse_ochn.roi.w     = input_w;
    vse_ochn.roi.h     = input_h;
    vse_ochn.fmt       = FRM_FMT_NV12;
    vse_ochn.bit_width = 8;
    vse_ochn.target_w  = out_w;
    vse_ochn.target_h  = out_h;
    vse_ochn.fps.src   = (int32_t)fps;
    vse_ochn.fps.dst   = (int32_t)fps;
    ret = hbn_vnode_set_ochn_attr(ch.vse_node_handle, 0, &vse_ochn);
    CAM_ERR(ret, "hbn_vnode_set_ochn_attr VSE ch0");

    hbn_buf_alloc_attr_t alloc = {};
    alloc.buffers_num = 3;
    alloc.is_contig   = 1;
    alloc.flags = HB_MEM_USAGE_CPU_READ_OFTEN
                | HB_MEM_USAGE_CPU_WRITE_OFTEN
                | HB_MEM_USAGE_CACHED
                | HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF;
    ret = hbn_vnode_set_ochn_buf_attr(ch.vse_node_handle, 0, &alloc);
    CAM_ERR(ret, "hbn_vnode_set_ochn_buf_attr VSE ch0");

    return 0;
}

// ---------------------------------------------------------------------------
static int create_and_run_vflow(CameraChannel &ch, uint32_t out_w, uint32_t out_h, uint32_t fps)
{
    vp_sensor_config_t &sc = ch.sensor_config;
    int ret;

    // dual mode + lpwm: sensor_mode=6, lpwm enabled
    sc.isp_attr->input_mode = 2;  // mcm / offline
    sc.camera_config->sensor_mode = 6;
    sc.camera_config->fps = (int32_t)fps;
    sc.camera_config->mipi_cfg->rx_attr.fps = (int32_t)fps;
    sc.vin_node_attr->lpwm_attr.enable = 1;
    uint32_t period_us = 1000000u / fps;
    for (auto &attr : sc.vin_node_attr->lpwm_attr.lpwm_chn_attr)
        attr.period = (int32_t)period_us;

    ret = creat_camera_node(sc.camera_config, &ch.cam_fd);
    CAM_ERR(ret, "creat_camera_node");

    ret = creat_vin_node(ch);
    CAM_ERR(ret, "creat_vin_node");

    ret = creat_isp_node(ch);
    CAM_ERR(ret, "creat_isp_node");

    ret = creat_vse_node(ch, out_w, out_h, fps);
    CAM_ERR(ret, "creat_vse_node");

    // vflow: create → add nodes → bind → attach camera
    ret = hbn_vflow_create(&ch.vflow_fd);
    CAM_ERR(ret, "hbn_vflow_create");

    ret = hbn_vflow_add_vnode(ch.vflow_fd, ch.vin_node_handle);
    CAM_ERR(ret, "hbn_vflow_add_vnode VIN");

    ret = hbn_vflow_add_vnode(ch.vflow_fd, ch.isp_node_handle);
    CAM_ERR(ret, "hbn_vflow_add_vnode ISP");

    ret = hbn_vflow_add_vnode(ch.vflow_fd, ch.vse_node_handle);
    CAM_ERR(ret, "hbn_vflow_add_vnode VSE");

    ret = hbn_vflow_bind_vnode(ch.vflow_fd,
                               ch.vin_node_handle, 0,
                               ch.isp_node_handle, 0);
    CAM_ERR(ret, "hbn_vflow_bind_vnode VIN→ISP");

    ret = hbn_vflow_bind_vnode(ch.vflow_fd,
                               ch.isp_node_handle, 0,
                               ch.vse_node_handle, 0);
    CAM_ERR(ret, "hbn_vflow_bind_vnode ISP→VSE");

    ret = hbn_camera_attach_to_vin(ch.cam_fd, ch.vin_node_handle);
    CAM_ERR(ret, "hbn_camera_attach_to_vin");

    return 0;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

int camera_init(CameraChannel &ch, const CameraConfig &cfg, int mipi_host)
{
    // Get sensor config template (x5 version includes 0x32 in addr list)
    char sensor_name[] = "sc132gs-1280p";
    vp_sensor_config_t *tpl = vp_get_sensor_config_by_name(sensor_name);
    if (!tpl) {
        fprintf(stderr, "[camera] sensor '%s' not found\n", sensor_name);
        return -1;
    }

    // Deep-copy sensor config so left/right channels are independent
    memcpy(&ch.sensor_config, tpl, sizeof(vp_sensor_config_t));

    // Allocate and copy each pointed-to struct
    ch.sensor_config.camera_config = (camera_config_t *)malloc(sizeof(camera_config_t));
    memcpy(ch.sensor_config.camera_config, tpl->camera_config, sizeof(camera_config_t));

    // camera_config has a mipi_cfg pointer — deep-copy that too
    ch.sensor_config.camera_config->mipi_cfg = (mipi_config_t *)malloc(sizeof(mipi_config_t));
    memcpy(ch.sensor_config.camera_config->mipi_cfg, tpl->camera_config->mipi_cfg, sizeof(mipi_config_t));

    ch.sensor_config.vin_node_attr = (vin_node_attr_t *)malloc(sizeof(vin_node_attr_t));
    memcpy(ch.sensor_config.vin_node_attr, tpl->vin_node_attr, sizeof(vin_node_attr_t));

    ch.sensor_config.vin_ichn_attr = (vin_ichn_attr_t *)malloc(sizeof(vin_ichn_attr_t));
    memcpy(ch.sensor_config.vin_ichn_attr, tpl->vin_ichn_attr, sizeof(vin_ichn_attr_t));

    ch.sensor_config.vin_ochn_attr = (vin_ochn_attr_t *)malloc(sizeof(vin_ochn_attr_t));
    memcpy(ch.sensor_config.vin_ochn_attr, tpl->vin_ochn_attr, sizeof(vin_ochn_attr_t));

    ch.sensor_config.vin_attr_ex = (vin_attr_ex_t *)malloc(sizeof(vin_attr_ex_t));
    memcpy(ch.sensor_config.vin_attr_ex, tpl->vin_attr_ex, sizeof(vin_attr_ex_t));

    ch.sensor_config.isp_attr = (isp_attr_t *)malloc(sizeof(isp_attr_t));
    memcpy(ch.sensor_config.isp_attr, tpl->isp_attr, sizeof(isp_attr_t));

    ch.sensor_config.isp_ichn_attr = (isp_ichn_attr_t *)malloc(sizeof(isp_ichn_attr_t));
    memcpy(ch.sensor_config.isp_ichn_attr, tpl->isp_ichn_attr, sizeof(isp_ichn_attr_t));

    ch.sensor_config.isp_ochn_attr = (isp_ochn_attr_t *)malloc(sizeof(isp_ochn_attr_t));
    memcpy(ch.sensor_config.isp_ochn_attr, tpl->isp_ochn_attr, sizeof(isp_ochn_attr_t));

    // Use vp_sensor_fixed_mipi_host_1 to:
    //   - enable mclk on the correct mipi host
    //   - toggle GPIO (sensor reset/power)
    //   - verify chip ID via I2C
    //   - set vin_node_attr->cim_attr.mipi_rx from device tree rx_phy
    int ret = vp_sensor_fixed_mipi_host_1(mipi_host, &ch.sensor_config, &ch.csi_config);
    if (ret != 0) {
        fprintf(stderr, "[camera] vp_sensor_fixed_mipi_host_1 failed for host %d\n", mipi_host);
        camera_destroy(ch);
        return ret;
    }

    fprintf(stderr, "[camera] init: sensor=%s mipi_host=%d mipi_rx=%u addr=0x%02x\n",
            sensor_name, mipi_host,
            ch.sensor_config.vin_node_attr->cim_attr.mipi_rx,
            ch.sensor_config.camera_config->addr);

    ret = create_and_run_vflow(ch, cfg.width, cfg.height, cfg.fps);
    if (ret != 0) {
        camera_destroy(ch);
        return ret;
    }
    return 0;
}

// Lock AE and AWB on a channel using the given exposure/AWB values.
static void lock_isp(CameraChannel &ch,
                     const hbn_isp_exposure_attr_t &exp_src,
                     const hbn_isp_awb_attr_t      &awb_src)
{
    hbn_isp_exposure_attr_t exp = exp_src;
    exp.mode = HBN_ISP_MODE_MANUAL;
    int ret = hbn_isp_set_exposure_attr(ch.isp_node_handle, &exp);
    if (ret != 0) fprintf(stderr, "[camera] set_exposure_attr lock: %d\n", ret);

    hbn_isp_awb_attr_t awb = awb_src;
    awb.mode = HBN_ISP_MODE_MANUAL;
    ret = hbn_isp_set_awb_attr(ch.isp_node_handle, &awb);
    if (ret != 0) fprintf(stderr, "[camera] set_awb_attr lock: %d\n", ret);
}

int camera_start(CameraChannel &ch, const CameraConfig &cfg)
{
    int ret = hbn_vflow_start(ch.vflow_fd);
    if (ret != 0) { fprintf(stderr, "[camera] vflow_start: %d\n", ret); return ret; }
    ret = hbn_camera_start(ch.cam_fd);
    if (ret != 0) { fprintf(stderr, "[camera] camera_start: %d\n", ret); hbn_vflow_stop(ch.vflow_fd); return ret; }

    if (cfg.exp_time > 0.0f) {
        // --- Manual mode: set directly ---
        hbn_isp_exposure_attr_t exp_attr = {};
        hbn_isp_get_exposure_attr(ch.isp_node_handle, &exp_attr);
        exp_attr.mode = HBN_ISP_MODE_MANUAL;
        exp_attr.manual_attr.exp_time = cfg.exp_time;
        exp_attr.manual_attr.again    = cfg.again   > 0.0f ? cfg.again   : 1.0f;
        exp_attr.manual_attr.dgain    = cfg.dgain   > 0.0f ? cfg.dgain   : 1.0f;
        exp_attr.manual_attr.ispgain  = cfg.ispgain > 0.0f ? cfg.ispgain : 1.0f;
        ret = hbn_isp_set_exposure_attr(ch.isp_node_handle, &exp_attr);
        if (ret != 0) fprintf(stderr, "[camera] set_exposure_attr: %d\n", ret);
        else fprintf(stderr, "[camera] AE manual: exp=%.4fs again=%.2f dgain=%.2f\n",
                     cfg.exp_time, exp_attr.manual_attr.again, exp_attr.manual_attr.dgain);

        if (cfg.awb_rgain > 0.0f) {
            hbn_isp_awb_attr_t awb_attr = {};
            hbn_isp_get_awb_attr(ch.isp_node_handle, &awb_attr);
            awb_attr.mode = HBN_ISP_MODE_MANUAL;
            awb_attr.manual_attr.gain.rgain  = cfg.awb_rgain;
            awb_attr.manual_attr.gain.grgain = cfg.awb_grgain;
            awb_attr.manual_attr.gain.gbgain = cfg.awb_gbgain;
            awb_attr.manual_attr.gain.bgain  = cfg.awb_bgain;
            ret = hbn_isp_set_awb_attr(ch.isp_node_handle, &awb_attr);
            if (ret != 0) fprintf(stderr, "[camera] set_awb_attr: %d\n", ret);
            else fprintf(stderr, "[camera] AWB manual: R=%.2f Gr=%.2f Gb=%.2f B=%.2f\n",
                         cfg.awb_rgain, cfg.awb_grgain, cfg.awb_gbgain, cfg.awb_bgain);
        }
    }
    // Auto-lock mode is handled externally via camera_autolock_isp()
    return 0;
}

// Wait for AE+AWB to converge on `master`, then lock both master and slave
// to the same values. Call this after both channels are started.
int camera_autolock_isp(CameraChannel &master, CameraChannel &slave)
{
    fprintf(stderr, "[camera] waiting for AE/AWB to converge");
    fflush(stderr);

    hbn_isp_exposure_attr_t exp_attr = {};
    hbn_isp_awb_attr_t      awb_attr = {};

    // Poll up to 5 seconds for both AE and AWB to report lock_state=1
    const int max_polls = 50;
    int converged = 0;
    for (int i = 0; i < max_polls; i++) {
        usleep(100000);  // 100ms
        fprintf(stderr, ".");
        fflush(stderr);

        hbn_isp_get_exposure_attr(master.isp_node_handle, &exp_attr);
        hbn_isp_get_awb_attr(master.isp_node_handle, &awb_attr);

        if (exp_attr.lock_state && awb_attr.lock_state) {
            converged = 1;
            break;
        }
    }
    fprintf(stderr, "\n");

    if (!converged) {
        fprintf(stderr, "[camera] AE/AWB did not converge in 5s, locking current values\n");
        // Re-read final state
        hbn_isp_get_exposure_attr(master.isp_node_handle, &exp_attr);
        hbn_isp_get_awb_attr(master.isp_node_handle, &awb_attr);
    }

    // manual_attr holds the current running values (updated by ISP even in auto mode)
    fprintf(stderr, "[camera] locking: exp=%.4fs again=%.2f dgain=%.2f  AWB R=%.2f Gr=%.2f Gb=%.2f B=%.2f\n",
            exp_attr.manual_attr.exp_time, exp_attr.manual_attr.again, exp_attr.manual_attr.dgain,
            awb_attr.manual_attr.gain.rgain, awb_attr.manual_attr.gain.grgain,
            awb_attr.manual_attr.gain.gbgain, awb_attr.manual_attr.gain.bgain);

    lock_isp(master, exp_attr, awb_attr);
    lock_isp(slave,  exp_attr, awb_attr);

    return 0;
}

void camera_stop(CameraChannel &ch)
{
    if (ch.cam_fd >= 0)   hbn_camera_stop(ch.cam_fd);
    if (ch.vflow_fd != 0) hbn_vflow_stop(ch.vflow_fd);
}

void camera_destroy(CameraChannel &ch)
{
    if (ch.cam_fd >= 0) {
        hbn_camera_detach_from_vin(ch.cam_fd);
        hbn_camera_destroy(ch.cam_fd);
        ch.cam_fd = -1;
    }
    if (ch.vflow_fd != 0)        { hbn_vflow_destroy(ch.vflow_fd);      ch.vflow_fd = 0; }
    if (ch.vse_node_handle != 0) { hbn_vnode_close(ch.vse_node_handle); ch.vse_node_handle = 0; }
    if (ch.isp_node_handle != 0) { hbn_vnode_close(ch.isp_node_handle); ch.isp_node_handle = 0; }
    if (ch.vin_node_handle != 0) { hbn_vnode_close(ch.vin_node_handle); ch.vin_node_handle = 0; }

    // Free deep-copied sensor config structs
    vp_sensor_config_t &sc = ch.sensor_config;
    if (sc.camera_config) {
        if (sc.camera_config->mipi_cfg) { free(sc.camera_config->mipi_cfg); sc.camera_config->mipi_cfg = nullptr; }
        free(sc.camera_config); sc.camera_config = nullptr;
    }
    if (sc.vin_node_attr)  { free(sc.vin_node_attr);  sc.vin_node_attr  = nullptr; }
    if (sc.vin_ichn_attr)  { free(sc.vin_ichn_attr);  sc.vin_ichn_attr  = nullptr; }
    if (sc.vin_ochn_attr)  { free(sc.vin_ochn_attr);  sc.vin_ochn_attr  = nullptr; }
    if (sc.vin_attr_ex)    { free(sc.vin_attr_ex);    sc.vin_attr_ex    = nullptr; }
    if (sc.isp_attr)       { free(sc.isp_attr);       sc.isp_attr       = nullptr; }
    if (sc.isp_ichn_attr)  { free(sc.isp_ichn_attr);  sc.isp_ichn_attr  = nullptr; }
    if (sc.isp_ochn_attr)  { free(sc.isp_ochn_attr);  sc.isp_ochn_attr  = nullptr; }
}
