/**
 * @file    flow_fusion.h
 * @brief   Kalman-based sensor fusion for PMW3901MB optical flow + VL53L1X ToF altitude.
 */

#ifndef FLOW_FUSION_H
#define FLOW_FUSION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* Bitcraze/PixArt PMW3901MB angular resolution: 4.2 deg / 30 px = 0.00244346 rad/count */
#define FLOW_FUSION_THETAPIX_RAD    0.0733038286f
#define FLOW_FUSION_NPIX            30.0f
#define FLOW_FUSION_RAD_PER_COUNT   (FLOW_FUSION_THETAPIX_RAD / FLOW_FUSION_NPIX)

typedef struct {
    float   scale_x;
    float   scale_y;
    bool    swap_xy;
    bool    invert_x;
    bool    invert_y;
    uint8_t min_squal;
    uint16_t max_shutter;
    float   min_height_m;
    float   max_height_m;
    float   process_noise_z_accel;
    float   process_noise_xy_accel;
    float   meas_noise_z_m;
    float   meas_noise_v_base_mps;
} FlowFusion_Config;

typedef struct {
    /* 1D Kalman state for Z [z, vz] */
    float z_m;
    float vz_mps;
    float Pz[2][2];
    uint8_t tof_outlier_count;
    bool    z_initialized;

    /* 2D decoupled Kalman states for X [px, vx] and Y [py, vy] */
    float px_m;
    float vx_mps;
    float Px[2][2];

    float py_m;
    float vy_mps;
    float Py[2][2];

    float total_dist_m;
} FlowFusion_State;

typedef struct {
    int16_t  delta_x;
    int16_t  delta_y;
    uint8_t  squal;
    uint16_t shutter;
    bool     flow_valid;

    uint16_t tof_mm;
    uint8_t  tof_status;
    bool     tof_new_sample;
} FlowFusion_Input;

typedef struct {
    float   z_raw_m;
    float   z_fused_m;
    float   vz_mps;
    float   vx_raw_mps;
    float   vy_raw_mps;
    float   vx_fused_mps;
    float   vy_fused_mps;
    float   px_m;
    float   py_m;
    float   speed_mps;
    float   total_dist_m;
    uint8_t quality_pct;
} FlowFusion_Output;

typedef struct {
    FlowFusion_Config cfg;
    FlowFusion_State  state;
} FlowFusion_Handle;

/**
 * @brief Populate default calibration and Kalman tuning parameters.
 */
void FlowFusion_DefaultConfig(FlowFusion_Config *cfg);

/**
 * @brief Initialize or reset the fusion filter.
 */
void FlowFusion_Init(FlowFusion_Handle *h, const FlowFusion_Config *cfg);

/**
 * @brief Step only the 1D ToF altitude Kalman filter over dt_s seconds and return fused Z (m).
 */
float FlowFusion_UpdateZ(FlowFusion_Handle *h,
                         uint16_t tof_mm,
                         uint8_t tof_status,
                         bool tof_new_sample,
                         float dt_s);

/**
 * @brief Step the Kalman filters and fuse optical flow + ToF over dt_s seconds.
 */
void FlowFusion_Update(FlowFusion_Handle *h,
                       const FlowFusion_Input *in,
                       float dt_s,
                       FlowFusion_Output *out);

#ifdef __cplusplus
}
#endif

#endif /* FLOW_FUSION_H */
