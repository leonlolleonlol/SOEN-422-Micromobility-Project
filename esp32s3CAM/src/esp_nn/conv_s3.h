#pragma once

#if defined(ARDUINO_ARCH_ESP32)
#include <sdkconfig.h>
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_IDF_TARGET_ESP32S3
#define ROAD_NN_ESP32S3 1
#else
#define ROAD_NN_ESP32S3 0
#endif

#if ROAD_NN_ESP32S3 && !defined(__ASSEMBLER__)
#include "esp_nn_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

int road_nn_conv_scratch_size(const data_dims_t *input, const data_dims_t *filter,
                              const data_dims_t *output, const conv_params_t *params);
void road_nn_set_conv_scratch(void *buffer);
void road_nn_conv_s8(const data_dims_t *input, const int8_t *pixels,
                     const data_dims_t *filter, const int8_t *weights, const int32_t *bias,
                     const data_dims_t *output, int8_t *result,
                     const conv_params_t *params, const quant_data_t *quant);

#ifdef __cplusplus
}
#endif
#endif
