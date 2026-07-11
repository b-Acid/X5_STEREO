#pragma once
#include <stdint.h>
#include <hbn_api.h>
#include <hb_camera_interface.h>
#include <hb_mem_mgr.h>
#include <vse_cfg.h>

// Use the x5-specific vp_sensors.h (has extern "C" guard)
#include "vp_sensors.h"
#include <hbn_isp_api.h>

struct CameraConfig {
    uint32_t width;   // output width  (after VSE scale)
    uint32_t height;  // output height
    uint32_t fps;
    // ISP manual mode (applied after start). 0 = keep auto.
    float exp_time  = 0.0f;  // seconds, e.g. 0.01 for 10ms
    float again     = 0.0f;  // analog gain, e.g. 1.0
    float dgain     = 0.0f;  // digital gain
    float ispgain   = 0.0f;
    float awb_rgain = 0.0f;  // AWB R gain (all nonzero = manual AWB)
    float awb_grgain= 0.0f;
    float awb_gbgain= 0.0f;
    float awb_bgain = 0.0f;
};

struct CameraChannel {
    hbn_vflow_handle_t vflow_fd        = 0;
    hbn_vnode_handle_t vin_node_handle = 0;
    hbn_vnode_handle_t isp_node_handle = 0;
    hbn_vnode_handle_t vse_node_handle = 0;
    camera_handle_t    cam_fd          = -1;
    vp_sensor_config_t sensor_config   = {};
    vp_csi_config_t    csi_config      = {};

    // VSE channel 0 is the main NV12 output
    hbn_vnode_handle_t getframe_fd() const { return vse_node_handle; }
};

// mipi_host: 0 = left (vcon@0, I2C bus6, 0x32), 2 = right (vcon@2, I2C bus4, 0x33)
int  camera_init(CameraChannel &ch, const CameraConfig &cfg, int mipi_host);
int  camera_start(CameraChannel &ch, const CameraConfig &cfg);
// Auto mode: wait for AE/AWB to converge on master, then lock both to same values
int  camera_autolock_isp(CameraChannel &master, CameraChannel &slave);
void camera_stop(CameraChannel &ch);
void camera_destroy(CameraChannel &ch);
