/**
 ******************************************************************************
 * @file    gimbal_lqr_eso.h
 * @brief   Bridge wrapper: applies the standalone LQR-ESO controller to the
 *          big yaw and pitch axes of the sentry gimbal.
 *
 * This file keeps the gimbal application code clean. The caller passes all
 * values in ONE consistent frame (the IMU / mechanical frame). The wrapper
 * owns the two controller instances + their configs and handles angle wrap.
 *
 * NOTE: feedforward reference velocity/acceleration are hard-wired to 0 for
 * now (auto-aim is not online yet). Hook them here once vision provides
 * omega_ref / alpha_ref.
 ******************************************************************************
 */

#ifndef GIMBAL_LQR_ESO_H
#define GIMBAL_LQR_ESO_H

#include <stdint.h>

/**
 * @brief  Initialize yaw/pitch LQR-ESO controllers and their configs.
 *         Call once at gimbal init.
 */
void GimbalLqrEso_Init(void);

/**
 * @brief  Reset yaw/pitch controller state (mode switch / disable).
 */
void GimbalLqrEso_ResetYaw(void);
void GimbalLqrEso_ResetPitch(void);

/**
 * @brief  Compute torque command (N*m, in the caller's frame).
 * @param  theta_meas  measured angle (rad), same frame as theta_ref
 * @param  omega_meas  measured angular velocity (rad/s), same frame
 * @param  tau_meas    measured motor torque (N*m), same frame (for bias comp)
 * @param  theta_ref   reference angle (rad)
 * @param  feedback_ok 1 = motor online, 0 = offline (controller auto-resets)
 * @return commanded torque (N*m)
 */
float GimbalLqrEso_CalcYaw(float theta_meas, float omega_meas, float tau_meas,
                           float theta_ref, uint8_t feedback_ok);
float GimbalLqrEso_CalcPitch(float theta_meas, float omega_meas, float tau_meas,
                             float theta_ref, uint8_t feedback_ok);

#endif /* GIMBAL_LQR_ESO_H */
