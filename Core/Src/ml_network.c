/**
 ******************************************************************************
 * @file    ml_network.c
 * @brief   Wires ml.h's inference call to the X-CUBE-AI-generated "ecg_anomaly"
 *          network (X-CUBE-AI/App/ecg_anomaly.*, generated 2026-07-23 from
 *          host_tool/ml/ecg_anomaly_int8.tflite - see ecg_anomaly_generate_report.txt
 *          for the Analyze report this was written against).
 *
 * Quantization constants below are copied from that report's "input"/"output"
 * lines, NOT guessed:
 *   input  'serving_default_input_layer0': int8, QLinear(scale=0.078912474, zero_point=-45)
 *   output 'nl_12'                       : int8, QLinear(scale=0.003906250, zero_point=-128)
 * If the model is retrained/re-exported, re-check these two lines in the new
 * report before touching anything else here - a stale scale/zero-point would
 * silently misquantize every window without any error being raised.
 *
 * The report's "options: allocate-inputs, allocate-outputs" means the input
 * and output buffers live INSIDE the activations pool (ml_activations below),
 * not as separate app-owned arrays - ai_ecg_anomaly_inputs_get()/outputs_get()
 * return pointers into that pool once the network is initialized, and this
 * file writes/reads through those pointers directly.
 ******************************************************************************
 */
#include "ml_network.h"
#include "ecg_anomaly.h"
#include "ecg_anomaly_data.h"

#define ML_NET_IN_SCALE    0.078912474f
#define ML_NET_IN_ZERO     (-45)
#define ML_NET_OUT_SCALE   0.003906250f
#define ML_NET_OUT_ZERO    (-128)

AI_ALIGNED(4)
static ai_u8 ml_activations[AI_ECG_ANOMALY_DATA_ACTIVATIONS_SIZE];

static ai_handle ml_network = AI_HANDLE_NULL;

uint8_t ML_NetworkInit(void)
{
    const ai_handle act_addr[] = { ml_activations };

    /* weights[] = NULL: the report shows compiled-in (non-relocatable) weights
       (s_ecg_anomaly_weights_array_u64 in ecg_anomaly_data.c) - create_and_init
       only overrides map_weights entries when the weights[] pointer is
       non-NULL (see ecg_anomaly.c), so NULL correctly leaves the compiled-in
       pointer ai_ecg_anomaly_data_params_get() already set up. */
    const ai_error err = ai_ecg_anomaly_create_and_init(&ml_network, act_addr, NULL);
    return (err.type == AI_ERROR_NONE) ? 0u : 1u;
}

uint8_t ML_NetworkInfer(const float32_t window_z[ML_WIN_LEN], float32_t *p_abnormal_out)
{
    if (ml_network == AI_HANDLE_NULL) return 1u;

    ai_buffer *ai_input  = ai_ecg_anomaly_inputs_get(ml_network, NULL);
    ai_buffer *ai_output = ai_ecg_anomaly_outputs_get(ml_network, NULL);
    if (ai_input == NULL || ai_output == NULL) return 1u;

    /* Quantize the z-scored float window into the input buffer the network
       already owns (allocated inside ml_activations, per the report). Clamp
       instead of wrapping: an out-of-[-128,127] cast is undefined behavior in
       C, and a z-scored window CAN legitimately exceed the model's training
       range (a real outlier sample) - saturating at the quantizer's rails is
       the correct, defined response, matching what the desktop float model's
       own quantizer would do at conversion time. */
    ai_i8 *in_ptr = (ai_i8 *)ai_input[0].data;
    for (uint32_t i = 0u; i < ML_WIN_LEN; ++i)
    {
        float32_t q = window_z[i] / ML_NET_IN_SCALE + (float32_t)ML_NET_IN_ZERO;
        if (q > 127.0f)  q = 127.0f;
        if (q < -128.0f) q = -128.0f;
        in_ptr[i] = (ai_i8)q;
    }

    const ai_i32 batches = ai_ecg_anomaly_run(ml_network, ai_input, ai_output);
    if (batches != 1) return 1u;

    const ai_i8 out_q = ((ai_i8 *)ai_output[0].data)[0];
    *p_abnormal_out = ((float32_t)out_q - (float32_t)ML_NET_OUT_ZERO) * ML_NET_OUT_SCALE;
    return 0u;
}
