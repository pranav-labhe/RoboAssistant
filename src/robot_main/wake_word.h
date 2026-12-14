#pragma once

// ============================================================================
// Offline Streaming microWakeWord Engine (ESP32-S3 TFLite-Micro + microfrontend)
// Runs 100% on-chip while sleeping (0 cloud calls) using hey_robo_model.h.
// Included ONLY by src/robot_main/main.cpp, BEFORE direct_mode.h.
// ============================================================================

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <Chirale_TensorFlowLite.h>
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_allocator.h"
#include "tensorflow/lite/micro/micro_resource_variable.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "tensorflow/lite/experimental/microfrontend/lib/frontend.h"
#include "tensorflow/lite/experimental/microfrontend/lib/frontend_util.h"
#include "hey_robo_model.h"

static constexpr uint8_t  WAKE_FEATURE_SIZE        = 40;
static constexpr uint8_t  WAKE_FEATURE_DURATION_MS = 30;
static constexpr uint8_t  WAKE_FEATURE_STEP_MS     = 10;
static constexpr size_t   WAKE_TENSOR_ARENA_BYTES  = 64 * 1024;
static constexpr size_t   WAKE_VAR_ARENA_BYTES     = 2048;
static constexpr int      WAKE_MAX_RESOURCE_VARS   = 20;
static constexpr size_t   WAKE_SLIDING_WINDOW_LEN  = 5;
static constexpr uint8_t  WAKE_PROB_CUTOFF_U8      = 242; // ~0.95 sliding avg across 5 x 30 ms steps (calibrated from step24k_hardneg ROC)
static constexpr uint16_t WAKE_SETTLE_SLICES       = 35;  // ~1.05 s settle window after reset

static bool                            g_wakeWordReady                         = false;
static struct FrontendConfig           g_wwFrontendConfig                      = {};
static struct FrontendState            g_wwFrontendState                       = {};
static uint8_t*                        g_wwVarArena                            = nullptr;
static uint8_t*                        g_wwTensorArena                         = nullptr;
static tflite::MicroResourceVariables* g_wwResourceVars                        = nullptr;
static tflite::MicroInterpreter*       g_wwInterpreter                         = nullptr;
static TfLiteTensor*                   g_wwInput                               = nullptr;
static TfLiteTensor*                   g_wwOutput                              = nullptr;
static uint8_t                         g_wwStride                              = 3;
static uint8_t                         g_wwStrideStep                          = 0;
static uint8_t                         g_wwRecentProbs[WAKE_SLIDING_WINDOW_LEN] = {};
static size_t                          g_wwProbIdx                             = 0;
static uint16_t                        g_wwIgnoreSlices                        = WAKE_SETTLE_SLICES;
static float                           g_wwLastAvgProb                         = 0.0f;
static float                           g_wwLastMaxProb                         = 0.0f;

static void wakeWordReset() {
    g_wwStrideStep = 0;
    g_wwProbIdx = 0;
    memset(g_wwRecentProbs, 0, sizeof(g_wwRecentProbs));
    g_wwIgnoreSlices = WAKE_SETTLE_SLICES;
    g_wwLastAvgProb = 0.0f;
    g_wwLastMaxProb = 0.0f;
    if (g_wakeWordReady) {
        FrontendReset(&g_wwFrontendState);
        if (g_wwResourceVars) {
            g_wwResourceVars->ResetAll();
        }
    }
}

static bool wakeWordInit() {
    if (g_wakeWordReady) {
        return true;
    }

    const tflite::Model* model = tflite::GetModel(g_hey_robo_model_data);
    if (!model || model->version() != TFLITE_SCHEMA_VERSION) {
        Serial.println("[WAKE-OFFLINE] TFLite schema version mismatch");
        return false;
    }

    g_wwVarArena = static_cast<uint8_t*>(
        heap_caps_aligned_alloc(16, WAKE_VAR_ARENA_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!g_wwVarArena) {
        Serial.println("[WAKE-OFFLINE] Failed to allocate var_arena");
        return false;
    }

    g_wwTensorArena = static_cast<uint8_t*>(
        heap_caps_aligned_alloc(16, WAKE_TENSOR_ARENA_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    const char* arenaLoc = "SRAM";
    if (!g_wwTensorArena) {
        g_wwTensorArena = static_cast<uint8_t*>(
            heap_caps_aligned_alloc(16, WAKE_TENSOR_ARENA_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        arenaLoc = "PSRAM";
    }
    if (!g_wwTensorArena) {
        Serial.println("[WAKE-OFFLINE] Failed to allocate tensor_arena");
        return false;
    }

    tflite::MicroAllocator* ma = tflite::MicroAllocator::Create(g_wwVarArena, WAKE_VAR_ARENA_BYTES);
    g_wwResourceVars = ma ? tflite::MicroResourceVariables::Create(ma, WAKE_MAX_RESOURCE_VARS) : nullptr;
    if (!g_wwResourceVars) {
        Serial.println("[WAKE-OFFLINE] Failed to create MicroResourceVariables");
        return false;
    }

    static tflite::MicroMutableOpResolver<20> s_resolver;
    static bool s_resolverInit = false;
    if (!s_resolverInit) {
        if (s_resolver.AddCallOnce() != kTfLiteOk ||
            s_resolver.AddVarHandle() != kTfLiteOk ||
            s_resolver.AddReshape() != kTfLiteOk ||
            s_resolver.AddReadVariable() != kTfLiteOk ||
            s_resolver.AddStridedSlice() != kTfLiteOk ||
            s_resolver.AddConcatenation() != kTfLiteOk ||
            s_resolver.AddAssignVariable() != kTfLiteOk ||
            s_resolver.AddConv2D() != kTfLiteOk ||
            s_resolver.AddMul() != kTfLiteOk ||
            s_resolver.AddAdd() != kTfLiteOk ||
            s_resolver.AddMean() != kTfLiteOk ||
            s_resolver.AddFullyConnected() != kTfLiteOk ||
            s_resolver.AddLogistic() != kTfLiteOk ||
            s_resolver.AddQuantize() != kTfLiteOk ||
            s_resolver.AddDepthwiseConv2D() != kTfLiteOk ||
            s_resolver.AddAveragePool2D() != kTfLiteOk ||
            s_resolver.AddMaxPool2D() != kTfLiteOk ||
            s_resolver.AddPad() != kTfLiteOk ||
            s_resolver.AddPack() != kTfLiteOk ||
            s_resolver.AddSplitV() != kTfLiteOk) {
            Serial.println("[WAKE-OFFLINE] Failed to register TFLM ops");
            return false;
        }
        s_resolverInit = true;
    }

    g_wwInterpreter = new tflite::MicroInterpreter(
        model, s_resolver, g_wwTensorArena, WAKE_TENSOR_ARENA_BYTES, g_wwResourceVars);
    if (!g_wwInterpreter || g_wwInterpreter->AllocateTensors() != kTfLiteOk) {
        Serial.println("[WAKE-OFFLINE] AllocateTensors() failed");
        return false;
    }

    g_wwInput = g_wwInterpreter->input(0);
    g_wwOutput = g_wwInterpreter->output(0);
    if (!g_wwInput || !g_wwOutput || !g_wwInput->dims || g_wwInput->dims->size < 3 ||
        g_wwInput->dims->data[2] != WAKE_FEATURE_SIZE) {
        Serial.println("[WAKE-OFFLINE] Unexpected model input/output tensor shape");
        return false;
    }
    g_wwStride = (g_wwInput->dims->data[1] >= 1) ? static_cast<uint8_t>(g_wwInput->dims->data[1]) : 1;

    FrontendFillConfigWithDefaults(&g_wwFrontendConfig);
    g_wwFrontendConfig.window.size_ms = WAKE_FEATURE_DURATION_MS;
    g_wwFrontendConfig.window.step_size_ms = WAKE_FEATURE_STEP_MS;
    g_wwFrontendConfig.filterbank.num_channels = WAKE_FEATURE_SIZE;
    g_wwFrontendConfig.filterbank.lower_band_limit = 125.0f;
    g_wwFrontendConfig.filterbank.upper_band_limit = 7500.0f;
    g_wwFrontendConfig.noise_reduction.smoothing_bits = 10;
    g_wwFrontendConfig.noise_reduction.even_smoothing = 0.025f;
    g_wwFrontendConfig.noise_reduction.odd_smoothing = 0.06f;
    g_wwFrontendConfig.noise_reduction.min_signal_remaining = 0.05f;
    g_wwFrontendConfig.pcan_gain_control.enable_pcan = 1;
    g_wwFrontendConfig.pcan_gain_control.strength = 0.95f;
    g_wwFrontendConfig.pcan_gain_control.offset = 80.0f;
    g_wwFrontendConfig.pcan_gain_control.gain_bits = 21;
    g_wwFrontendConfig.log_scale.enable_log = 1;
    g_wwFrontendConfig.log_scale.scale_shift = 6;

    if (!FrontendPopulateState(&g_wwFrontendConfig, &g_wwFrontendState, MIC_SAMPLE_RATE)) {
        Serial.println("[WAKE-OFFLINE] FrontendPopulateState() failed");
        return false;
    }

    g_wakeWordReady = true;
    wakeWordReset();
    Serial.printf("[WAKE-OFFLINE] Ready (arena=%u/%u %s, input=[%d,%d,%d], out_type=%d, free_heap=%u)\n",
                  static_cast<unsigned>(g_wwInterpreter->arena_used_bytes()),
                  static_cast<unsigned>(WAKE_TENSOR_ARENA_BYTES),
                  arenaLoc,
                  g_wwInput->dims->data[0], g_wwInput->dims->data[1], g_wwInput->dims->data[2],
                  static_cast<int>(g_wwOutput->type),
                  ESP.getFreeHeap());
    return true;
}

static bool wakeWordFeedPcm(const int16_t* samples, size_t count, float& outAvgProb, float& outMaxProb) {
    outAvgProb = g_wwLastAvgProb;
    outMaxProb = g_wwLastMaxProb;
    if (!g_wakeWordReady || !samples || count == 0) {
        return false;
    }

    bool triggered = false;
    size_t consumed = 0;
    while (consumed < count) {
        size_t stepConsumed = 0;
        struct FrontendOutput frontendOut = FrontendProcessSamples(
            &g_wwFrontendState, samples + consumed, count - consumed, &stepConsumed);
        consumed += stepConsumed;
        if (stepConsumed == 0 && frontendOut.size == 0) {
            break;
        }
        if (frontendOut.size != WAKE_FEATURE_SIZE) {
            continue;
        }

        int8_t* dst = g_wwInput->data.int8 + static_cast<size_t>(g_wwStrideStep) * WAKE_FEATURE_SIZE;
        for (uint8_t i = 0; i < WAKE_FEATURE_SIZE; ++i) {
            int32_t v = ((static_cast<int32_t>(frontendOut.values[i]) * 256) + 333) / 666 - 128;
            if (v < -128) v = -128;
            if (v > 127) v = 127;
            dst[i] = static_cast<int8_t>(v);
        }

        g_wwStrideStep++;
        if (g_wwStrideStep < g_wwStride) {
            continue;
        }
        g_wwStrideStep = 0;

        if (g_wwInterpreter->Invoke() != kTfLiteOk) {
            Serial.println("[WAKE-OFFLINE] Invoke failed");
            continue;
        }

        uint8_t probU8 = 0;
        if (g_wwOutput->type == kTfLiteUInt8) {
            probU8 = g_wwOutput->data.uint8[0];
        } else if (g_wwOutput->type == kTfLiteInt8) {
            float p = (static_cast<int32_t>(g_wwOutput->data.int8[0]) - g_wwOutput->params.zero_point) * g_wwOutput->params.scale;
            if (p < 0.0f) p = 0.0f;
            if (p > 1.0f) p = 1.0f;
            probU8 = static_cast<uint8_t>(p * 255.0f + 0.5f);
        } else if (g_wwOutput->type == kTfLiteFloat32) {
            float p = g_wwOutput->data.f[0];
            if (p < 0.0f) p = 0.0f;
            if (p > 1.0f) p = 1.0f;
            probU8 = static_cast<uint8_t>(p * 255.0f + 0.5f);
        }

        g_wwRecentProbs[g_wwProbIdx] = probU8;
        g_wwProbIdx = (g_wwProbIdx + 1) % WAKE_SLIDING_WINDOW_LEN;

        uint32_t sum = 0;
        uint8_t maxU8 = 0;
        for (size_t i = 0; i < WAKE_SLIDING_WINDOW_LEN; ++i) {
            sum += g_wwRecentProbs[i];
            if (g_wwRecentProbs[i] > maxU8) {
                maxU8 = g_wwRecentProbs[i];
            }
        }
        g_wwLastAvgProb = (static_cast<float>(sum) / static_cast<float>(WAKE_SLIDING_WINDOW_LEN)) / 255.0f;
        g_wwLastMaxProb = static_cast<float>(maxU8) / 255.0f;

        if (g_wwIgnoreSlices > 0) {
            g_wwIgnoreSlices--;
        } else if (sum >= static_cast<uint32_t>(WAKE_PROB_CUTOFF_U8) * WAKE_SLIDING_WINDOW_LEN) {
            triggered = true;
            break;
        }
    }

    outAvgProb = g_wwLastAvgProb;
    outMaxProb = g_wwLastMaxProb;
    return triggered;
}
