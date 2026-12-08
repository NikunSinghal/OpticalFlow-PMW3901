/**
 * @file    flow_fusion.c
 * @brief   Kalman-based sensor fusion for PMW3901MB optical flow + VL53L1X ToF altitude.
 */

#include "flow_fusion.h"
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void kf_predict_2x2(float *pos, float *vel, float P[2][2], float dt, float sigma_a)
{
    /* Constant-velocity prediction: x = [pos, vel]^T */
    *pos += (*vel) * dt;

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt2 * dt2;
    float q_var = sigma_a * sigma_a;

    float p00 = P[0][0];
    float p01 = P[0][1];
    float p10 = P[1][0];
    float p11 = P[1][1];

    /* F * P * F^T + Q */
    P[0][0] = p00 + dt * (p10 + p01) + dt2 * p11 + 0.25f * dt4 * q_var;
    P[0][1] = p01 + dt * p11 + 0.5f * dt3 * q_var;
    P[1][0] = p10 + dt * p11 + 0.5f * dt3 * q_var;
    P[1][1] = p11 + dt2 * q_var;
}

static void kf_update_pos_2x2(float *pos, float *vel, float P[2][2], float z_meas, float r_var)
{
    /* Measurement H = [1, 0] */
    float y = z_meas - *pos;
    float s = P[0][0] + r_var;
    if (s <= 1e-9f) {
        return;
    }

    float k0 = P[0][0] / s;
    float k1 = P[1][0] / s;

    *pos += k0 * y;
    *vel += k1 * y;

    float p00 = P[0][0];
    float p01 = P[0][1];
    float p10 = P[1][0];
    float p11 = P[1][1];

    P[0][0] = p00 - k0 * p00;
    P[0][1] = p01 - k0 * p01;
    P[1][0] = p10 - k1 * p00;
    P[1][1] = p11 - k1 * p01;
}

static void kf_update_vel_2x2(float *pos, float *vel, float P[2][2], float v_meas, float r_var)
{
    /* Measurement H = [0, 1] */
    float y = v_meas - *vel;
    float s = P[1][1] + r_var;
    if (s <= 1e-9f) {
        return;
    }

    float k0 = P[0][1] / s;
    float k1 = P[1][1] / s;

    *pos += k0 * y;
    *vel += k1 * y;

    float p00 = P[0][0];
    float p01 = P[0][1];
    float p10 = P[1][0];
    float p11 = P[1][1];

    P[0][0] = p00 - k0 * p10;
    P[0][1] = p01 - k0 * p11;
    P[1][0] = p10 - k1 * p10;
    P[1][1] = p11 - k1 * p11;
}

void FlowFusion_DefaultConfig(FlowFusion_Config *cfg)
{
    if (!cfg) {
        return;
    }
    cfg->scale_x                = 1.0f;
    cfg->scale_y                = 1.0f;
    cfg->swap_xy                = false;
    cfg->invert_x               = false;
    cfg->invert_y               = false;
    cfg->min_squal              = 14U;
    cfg->max_shutter            = 0x1F00U;
    cfg->min_height_m           = 0.025f;
    cfg->max_height_m           = 4.00f;
    cfg->process_noise_z_accel  = 1.5f;
    cfg->process_noise_xy_accel = 10.0f;
    cfg->meas_noise_z_m         = 0.015f;
    cfg->meas_noise_v_base_mps  = 0.045f;
}

void FlowFusion_Init(FlowFusion_Handle *h, const FlowFusion_Config *cfg)
{
    if (!h) {
        return;
    }
    memset(h, 0, sizeof(*h));
    if (cfg) {
        h->cfg = *cfg;
    } else {
        FlowFusion_DefaultConfig(&h->cfg);
    }

    h->state.z_m = 0.15f;
    h->state.Pz[0][0] = 0.25f;
    h->state.Pz[1][1] = 0.25f;

    h->state.Px[0][0] = 0.01f;
    h->state.Px[1][1] = 0.10f;
    h->state.Py[0][0] = 0.01f;
    h->state.Py[1][1] = 0.10f;
}

static float clamp_dt(float dt_s)
{
    if (dt_s < 0.0005f) {
        return 0.01f;
    }
    if (dt_s > 0.50f) {
        return 0.50f;
    }
    return dt_s;
}

static float flow_fusion_step_z(FlowFusion_Handle *h,
                                uint16_t tof_mm,
                                uint8_t tof_status,
                                bool tof_new_sample,
                                float dt_s,
                                float *z_raw_out)
{
    FlowFusion_State *st = &h->state;
    const FlowFusion_Config *cfg = &h->cfg;

    /* 1. Predict altitude Z Kalman state */
    kf_predict_2x2(&st->z_m, &st->vz_mps, st->Pz, dt_s, cfg->process_noise_z_accel);

    /* 2. Fuse ToF measurement when a new valid reading arrives */
    float z_raw_m = (float)tof_mm * 0.001f;
    bool tof_usable = tof_new_sample &&
                      (z_raw_m >= 0.02f) &&
                      (z_raw_m <= cfg->max_height_m) &&
                      (tof_status == 0U || tof_status == 1U);

    if (tof_usable) {
        float sigma_z = cfg->meas_noise_z_m * ((tof_status == 0U) ? 1.0f : 4.0f);
        float r_z = sigma_z * sigma_z;

        if (!st->z_initialized) {
            st->z_m = z_raw_m;
            st->vz_mps = 0.0f;
            st->z_initialized = true;
            st->tof_outlier_count = 0U;
        } else {
            float innov = z_raw_m - st->z_m;
            float s = st->Pz[0][0] + r_z;
            float nis = (s > 1e-9f) ? ((innov * innov) / s) : 0.0f;

            if (nis <= 25.0f || st->tof_outlier_count >= 2U) {
                kf_update_pos_2x2(&st->z_m, &st->vz_mps, st->Pz, z_raw_m, r_z);
                st->tof_outlier_count = 0U;
            } else {
                st->tof_outlier_count++;
            }
        }
    }

    st->z_m = clampf(st->z_m, 0.02f, cfg->max_height_m);
    if (z_raw_out != NULL) {
        *z_raw_out = z_raw_m;
    }
    return st->z_m;
}

float FlowFusion_UpdateZ(FlowFusion_Handle *h,
                         uint16_t tof_mm,
                         uint8_t tof_status,
                         bool tof_new_sample,
                         float dt_s)
{
    if (!h) {
        return 0.0f;
    }
    dt_s = clamp_dt(dt_s);
    return flow_fusion_step_z(h, tof_mm, tof_status, tof_new_sample, dt_s, NULL);
}

void FlowFusion_Update(FlowFusion_Handle *h,
                       const FlowFusion_Input *in,
                       float dt_s,
                       FlowFusion_Output *out)
{
    if (!h || !in || !out) {
        return;
    }
    dt_s = clamp_dt(dt_s);

    FlowFusion_State *st = &h->state;
    const FlowFusion_Config *cfg = &h->cfg;

    float z_raw_m = 0.0f;
    (void)flow_fusion_step_z(h, in->tof_mm, in->tof_status, in->tof_new_sample, dt_s, &z_raw_m);

    /* 3. Predict XY velocity Kalman states (position is integrated directly from flow displacement) */
    float prev_px = st->px_m;
    float prev_py = st->py_m;
    float kf_px_tmp = prev_px;
    float kf_py_tmp = prev_py;
    kf_predict_2x2(&kf_px_tmp, &st->vx_mps, st->Px, dt_s, cfg->process_noise_xy_accel);
    kf_predict_2x2(&kf_py_tmp, &st->vy_mps, st->Py, dt_s, cfg->process_noise_xy_accel);

    /* 4. Orient raw optical flow counts and check quality */
    float raw_dx = cfg->swap_xy ? (float)in->delta_y : (float)in->delta_x;
    float raw_dy = cfg->swap_xy ? (float)in->delta_x : (float)in->delta_y;
    if (cfg->invert_x) raw_dx = -raw_dx;
    if (cfg->invert_y) raw_dy = -raw_dy;

    /* Pinhole optical flow conversion: dpos = counts * rad_per_count * z */
    float dpx_meas = raw_dx * FLOW_FUSION_RAD_PER_COUNT * st->z_m * cfg->scale_x;
    float dpy_meas = raw_dy * FLOW_FUSION_RAD_PER_COUNT * st->z_m * cfg->scale_y;
    float vx_raw = dpx_meas / dt_s;
    float vy_raw = dpy_meas / dt_s;

    bool flow_ok = in->flow_valid &&
                   (in->squal >= cfg->min_squal) &&
                   (in->shutter < cfg->max_shutter) &&
                   (st->z_m >= cfg->min_height_m) &&
                   (fabsf(vx_raw) <= 15.0f) &&
                   (fabsf(vy_raw) <= 15.0f);

    float quality_f = 0.0f;
    if (flow_ok) {
        float squal_norm = clampf(((float)in->squal - (float)cfg->min_squal) / 90.0f, 0.1f, 1.0f);
        float z_factor   = st->z_initialized ? 1.0f : 0.4f;
        quality_f = 100.0f * squal_norm * z_factor;

        /* Integrate displacement directly so rapid accelerations/stops do not lag or overshoot */
        st->px_m = prev_px + dpx_meas;
        st->py_m = prev_py + dpy_meas;

        /* Adaptive velocity measurement variance inversely proportional to surface quality */
        float q_scale = 1.0f / squal_norm;
        float r_v_base = cfg->meas_noise_v_base_mps * q_scale + 0.25f * sqrtf(st->Pz[0][0]);
        float r_v = r_v_base * r_v_base;

        kf_update_vel_2x2(&kf_px_tmp, &st->vx_mps, st->Px, vx_raw, r_v);
        kf_update_vel_2x2(&kf_py_tmp, &st->vy_mps, st->Py, vy_raw, r_v);
    } else {
        /* Smooth zero-velocity damping when texture/height is insufficient */
        float damp = expf(-dt_s / 0.12f);
        st->vx_mps *= damp;
        st->vy_mps *= damp;
    }

    float dpx = st->px_m - prev_px;
    float dpy = st->py_m - prev_py;
    float step_dist = sqrtf(dpx * dpx + dpy * dpy);
    if (step_dist > 0.0003f) {
        st->total_dist_m += step_dist;
    }

    out->z_raw_m      = z_raw_m;
    out->z_fused_m    = st->z_m;
    out->vz_mps       = st->vz_mps;
    out->vx_raw_mps   = vx_raw;
    out->vy_raw_mps   = vy_raw;
    out->vx_fused_mps = st->vx_mps;
    out->vy_fused_mps = st->vy_mps;
    out->px_m         = st->px_m;
    out->py_m         = st->py_m;
    out->speed_mps    = sqrtf(st->vx_mps * st->vx_mps + st->vy_mps * st->vy_mps);
    out->total_dist_m = st->total_dist_m;
    out->quality_pct  = (uint8_t)clampf(quality_f, 0.0f, 100.0f);
}
