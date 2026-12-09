/**
 ******************************************************************************
 * @file    gimbal_lqr_eso.c
 * @brief   Bridge wrapper for applying LQR-ESO to big yaw / pitch axes.
 *
 * Gain sign convention vs the old LQR.c (important):
 *   old LQR:  err = ref - fdb,   u = -(K1*err + K2*omega + KI*e_int)
 *   this:     e_theta = fdb - ref,  tau = -k_theta*e_theta - k_omega*e_omega ...
 * So ported gains are:
 *   k_theta = -K1,   k_omega = +K2,   k_i = -KI
 *
 * TODO (tuning):
 *   - J / B are placeholders. Fill with the values identified from the
 *     Bode sweep (bode_plot.m -> tfest -> J, b).
 *   - eso_bandwidth_rad_s is the main robustness knob: higher = faster
 *     disturbance rejection but more noise. Start ~150..250 rad/s.
 *   - tau_bias_ki is set to 0 for first bring-up. Once the torque frame is
 *     verified, set it to ~2.0f to enable torque-offset bias compensation.
 ******************************************************************************
 */

#include "gimbal_lqr_eso.h"
#include "yaw_auto_lqr_eso_controller.h"
#include "struct_typedef.h"   /* for M_PI */

#include <math.h>

/* ===================== Tunables (edit here) ===================== */
/* --- yaw --- */
#define GIMBAL_ESO_YAW_J          (0.015f)   /* TODO: identified inertia, kg*m^2 */
#define GIMBAL_ESO_YAW_B          (0.0f)     /* viscous damping; 0 = let ESO absorb it */
#define GIMBAL_ESO_YAW_K_THETA    (6.988619f)
#define GIMBAL_ESO_YAW_K_OMEGA    (0.278297f)
#define GIMBAL_ESO_YAW_K_I        (0.069858f)
#define GIMBAL_ESO_YAW_TORQ_LIM   (3.0f)

/* --- pitch --- */
#define GIMBAL_ESO_PITCH_J          (0.003f) /* TODO: identified inertia */
#define GIMBAL_ESO_PITCH_B          (0.0f)
#define GIMBAL_ESO_PITCH_K_THETA    (6.988619f)
#define GIMBAL_ESO_PITCH_K_OMEGA    (0.278297f)
#define GIMBAL_ESO_PITCH_K_I        (0.069858f)
#define GIMBAL_ESO_PITCH_TORQ_LIM   (3.0f)

#define GIMBAL_ESO_DT                (0.001f)  /* 1 kHz control loop */
/* ================================================================= */

static YawAutoLqrEso_t        g_yaw_eso;
static YawAutoLqrEso_t        g_pitch_eso;
static YawAutoLqrEsoConfig_t  g_yaw_cfg;
static YawAutoLqrEsoConfig_t  g_pitch_cfg;

static void ConfigInit(YawAutoLqrEsoConfig_t *cfg, float j, float b,
                       float k_theta, float k_omega, float k_i, float torq_lim)
{
    cfg->j_kg_m2                    = j;
    cfg->b_nms_rad                  = b;
    cfg->k_theta                    = k_theta;
    cfg->k_omega                    = k_omega;
    cfg->k_i                        = k_i;
    cfg->theta_integral_limit_rad_s = 2.0f;

    cfg->tau_coulomb_nm            = 0.0f;   /* TODO: identify coulomb friction */
    cfg->coulomb_smooth_rad_s      = 0.5f;

    cfg->eso_bandwidth_rad_s       = 180.0f; /* main robustness knob */
    cfg->eso_comp_gain             = 1.0f;
    cfg->eso_comp_limit_nm         = 1.5f;
    cfg->eso_omega_gate_rad_s      = 30.0f;  /* disable ESO comp during fast motion */
    cfg->eso_alpha_gate_rad_s2     = 100.0f;

    cfg->tau_bias_ki               = 0.0f;   /* TODO: -> 2.0f after torque sign verified */
    cfg->tau_bias_limit_nm         = 0.5f;
    cfg->tau_meas_lpf_alpha        = 0.15f;
    cfg->theta_deadband_rad        = 0.0015f;

    cfg->torque_soft_limit_nm      = torq_lim;
    cfg->torque_min_nm             = -torq_lim;
    cfg->torque_max_nm             = torq_lim;
    cfg->torque_slew_rate_nm_s     = 7000.0f;

    cfg->eso_enable                = 1U;
    cfg->eso_comp_enable           = 1U;
    cfg->torque_slew_enable        = 1U;
}

void GimbalLqrEso_Init(void)
{
    ConfigInit(&g_yaw_cfg,
               GIMBAL_ESO_YAW_J, GIMBAL_ESO_YAW_B,
               GIMBAL_ESO_YAW_K_THETA, GIMBAL_ESO_YAW_K_OMEGA, GIMBAL_ESO_YAW_K_I,
               GIMBAL_ESO_YAW_TORQ_LIM);
    ConfigInit(&g_pitch_cfg,
               GIMBAL_ESO_PITCH_J, GIMBAL_ESO_PITCH_B,
               GIMBAL_ESO_PITCH_K_THETA, GIMBAL_ESO_PITCH_K_OMEGA, GIMBAL_ESO_PITCH_K_I,
               GIMBAL_ESO_PITCH_TORQ_LIM);

    YawAutoLqrEso_Init(&g_yaw_eso);
    YawAutoLqrEso_Init(&g_pitch_eso);
}

void GimbalLqrEso_ResetYaw(void)
{
    YawAutoLqrEso_Reset(&g_yaw_eso, 0.0f, 0.0f);
}

void GimbalLqrEso_ResetPitch(void)
{
    YawAutoLqrEso_Reset(&g_pitch_eso, 0.0f, 0.0f);
}

static float Calc(YawAutoLqrEso_t *ctrl, const YawAutoLqrEsoConfig_t *cfg,
                  float theta_meas, float omega_meas, float tau_meas,
                  float theta_ref, uint8_t feedback_ok)
{
    YawAutoLqrEsoFeedback_t  fb;
    YawAutoLqrEsoReference_t ref;
    YawAutoLqrEsoOutput_t    out;
    float err;

    if (feedback_ok == 0U) {
        YawAutoLqrEso_Reset(ctrl, theta_meas, omega_meas);
        return 0.0f;
    }

    /* wrap angle error to [-pi, pi], recenter theta_meas so the ESO state
       does not see +/-2pi jumps when the gimbal crosses the wrap boundary. */
    err = theta_meas - theta_ref;
    while (err >  M_PI) { err -= 2.0f * M_PI; }
    while (err < -M_PI) { err += 2.0f * M_PI; }

    fb.theta_rad   = theta_ref + err;   /* e_theta == wrapped err */
    fb.omega_rad_s = omega_meas;
    fb.tau_meas_nm = tau_meas;
    fb.feedback_ok = feedback_ok;

    ref.theta_rad   = theta_ref;
    ref.omega_rad_s = 0.0f;   /* no vision velocity yet */
    ref.alpha_rad_s2 = 0.0f;  /* no vision acceleration yet */

    YawAutoLqrEso_Calc(ctrl, cfg, &fb, &ref, GIMBAL_ESO_DT, &out);

    return out.tau_cmd_nm;
}

float GimbalLqrEso_CalcYaw(float theta_meas, float omega_meas, float tau_meas,
                           float theta_ref, uint8_t feedback_ok)
{
    return Calc(&g_yaw_eso, &g_yaw_cfg,
                theta_meas, omega_meas, tau_meas, theta_ref, feedback_ok);
}

float GimbalLqrEso_CalcPitch(float theta_meas, float omega_meas, float tau_meas,
                             float theta_ref, uint8_t feedback_ok)
{
    return Calc(&g_pitch_eso, &g_pitch_cfg,
                theta_meas, omega_meas, tau_meas, theta_ref, feedback_ok);
}
