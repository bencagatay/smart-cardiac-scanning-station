/**
 ******************************************************************************
 * @file    ml_network.h
 * @brief   Thin adapter isolating the ONE place ml.c touches the X-CUBE-AI
 *          generated network - so ml.c's ring-buffer/gating logic never
 *          depends on generated symbol names that don't exist until the
 *          plan's Stage 4 (CubeMX: add X-CUBE-AI pack -> Analyze -> Generate
 *          Code) has been run by hand in STM32CubeMX.
 *
 * See ml_network.c for what to fill in once that generated code exists.
 ******************************************************************************
 */
#ifndef ML_NETWORK_H
#define ML_NETWORK_H

#include <stdint.h>
#include "arm_math.h"
#include "ml.h"

/** @brief One-time network init (activation buffer alloc etc). Call from APP_Init(). */
uint8_t ML_NetworkInit(void);

/**
 * @brief  Run inference on a z-scored, ML_WIN_LEN-sample window.
 * @param  window_z      z-scored samples, chronological order
 * @param  p_abnormal_out  written with the model's sigmoid output (0..1) on success
 * @retval 0 on success, non-zero if the network isn't wired up yet or errored -
 *         ML_Infer() must leave the previous result untouched in that case.
 */
uint8_t ML_NetworkInfer(const float32_t window_z[ML_WIN_LEN], float32_t *p_abnormal_out);

#endif /* ML_NETWORK_H */
