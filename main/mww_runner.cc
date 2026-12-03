#include "mww_runner.h"
#include <cmath>

#include <algorithm>
#include <cstdint>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "frontend.h"
#include "frontend_util.h"

#include "tensorflow/lite/micro/schema/schema_generated.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_allocator.h"
#include "tensorflow/lite/micro/micro_resource_variable.h"

static const char *TAG = "MWW";

#define MWW_FEATURES             40
#define MWW_FEATURE_DURATION_MS  30
#define MWW_FEATURE_STEP_MS      10

#define MWW_STRIDE               3

#define MWW_TENSOR_ARENA_SIZE    (64 * 1024)
#define MWW_VARIABLE_ARENA_SIZE  4096
#define MWW_RESOURCE_VARIABLES   20

// Максимальная чувствительность для тихого голоса и речи издалека.
// Если на музыке/телевизоре пойдут ложные срабатывания — подними MWW_THRESHOLD до 105..115.
#define MWW_WINDOW_SIZE          3
#define MWW_THRESHOLD            105
#define MWW_RELEASE_THRESHOLD    65

#define MWW_WARMUP_SLICES        100
#define MWW_COOLDOWN_MS          1200

extern const uint8_t jarvis_ru_tflite_start[]
    asm("_binary_jarvis_ru_tflite_start");

static FrontendConfig s_frontend_config;
static FrontendState s_frontend_state;

static uint8_t *s_tensor_arena = nullptr;
static uint8_t *s_variable_arena = nullptr;

static tflite::MicroAllocator *s_allocator = nullptr;
static tflite::MicroResourceVariables *s_resource_variables = nullptr;

static tflite::MicroInterpreter *s_interpreter = nullptr;

static tflite::MicroMutableOpResolver<20> s_resolver;

static TfLiteTensor *s_input = nullptr;
static TfLiteTensor *s_output = nullptr;

static int8_t s_feature_buffer[MWW_FEATURES];

static uint8_t s_stride_index = 0;

static uint8_t s_probabilities[MWW_WINDOW_SIZE] = {};
static uint8_t s_probability_index = 0;
static uint8_t s_probability_count = 0;

static uint32_t s_feature_count = 0;

static bool s_latched = false;
static int64_t s_last_detection_ms = 0;

static bool register_operators(void)
{
    if (s_resolver.AddCallOnce() != kTfLiteOk) return false;
    if (s_resolver.AddVarHandle() != kTfLiteOk) return false;
    if (s_resolver.AddReshape() != kTfLiteOk) return false;
    if (s_resolver.AddReadVariable() != kTfLiteOk) return false;
    if (s_resolver.AddStridedSlice() != kTfLiteOk) return false;
    if (s_resolver.AddConcatenation() != kTfLiteOk) return false;
    if (s_resolver.AddAssignVariable() != kTfLiteOk) return false;
    if (s_resolver.AddConv2D() != kTfLiteOk) return false;
    if (s_resolver.AddMul() != kTfLiteOk) return false;
    if (s_resolver.AddAdd() != kTfLiteOk) return false;
    if (s_resolver.AddMean() != kTfLiteOk) return false;
    if (s_resolver.AddFullyConnected() != kTfLiteOk) return false;
    if (s_resolver.AddLogistic() != kTfLiteOk) return false;
    if (s_resolver.AddQuantize() != kTfLiteOk) return false;
    if (s_resolver.AddDepthwiseConv2D() != kTfLiteOk) return false;
    if (s_resolver.AddAveragePool2D() != kTfLiteOk) return false;
    if (s_resolver.AddMaxPool2D() != kTfLiteOk) return false;
    if (s_resolver.AddPad() != kTfLiteOk) return false;
    if (s_resolver.AddPack() != kTfLiteOk) return false;
    if (s_resolver.AddSplitV() != kTfLiteOk) return false;

    return true;
}

static void init_frontend_config(void)
{
    s_frontend_config.window.size_ms = MWW_FEATURE_DURATION_MS;
    s_frontend_config.window.step_size_ms = MWW_FEATURE_STEP_MS;

    s_frontend_config.filterbank.num_channels = MWW_FEATURES;
    s_frontend_config.filterbank.lower_band_limit = 125.0f;
    s_frontend_config.filterbank.upper_band_limit = 7500.0f;

    s_frontend_config.noise_reduction.smoothing_bits = 10;
    s_frontend_config.noise_reduction.even_smoothing = 0.025f;
    s_frontend_config.noise_reduction.odd_smoothing = 0.06f;
    s_frontend_config.noise_reduction.min_signal_remaining = 0.05f;

    s_frontend_config.pcan_gain_control.enable_pcan = 1;
    s_frontend_config.pcan_gain_control.strength = 0.95f;
    s_frontend_config.pcan_gain_control.offset = 80.0f;
    s_frontend_config.pcan_gain_control.gain_bits = 21;

    s_frontend_config.log_scale.enable_log = 1;
    s_frontend_config.log_scale.scale_shift = 6;
}

static void quantize_features(
    const uint16_t *values,
    size_t count,
    int8_t *destination)
{
    for (size_t i = 0; i < count; i++) {
        // Преобразование microfrontend uint16 -> INT8.
        // Scale = 0.1019607857, zero point = -128.
        int32_t value =
            ((static_cast<int32_t>(values[i]) * 256) + 333) / 666;

        value -= 128;
        value = std::max<int32_t>(-128, std::min<int32_t>(127, value));
        destination[i] = static_cast<int8_t>(value);
    }
}

static bool run_inference(void)
{
    if (!s_input || !s_output) {
        return false;
    }

    int8_t *input_data = s_input->data.int8;

    // Модель принимает три последовательных кадра по 40 признаков.
    memcpy(
        input_data + (s_stride_index * MWW_FEATURES),
        s_feature_buffer,
        MWW_FEATURES
    );

    s_stride_index++;

    if (s_stride_index < MWW_STRIDE) {
        return false;
    }

    s_stride_index = 0;

    if (s_interpreter->Invoke() != kTfLiteOk) {
        ESP_LOGE(TAG, "TFLite Invoke failed");
        return false;
    }

    uint8_t probability = s_output->data.uint8[0];

    s_probabilities[s_probability_index] = probability;
    s_probability_index = (s_probability_index + 1) % MWW_WINDOW_SIZE;

    if (s_probability_count < MWW_WINDOW_SIZE) {
        s_probability_count++;
    }

    if (s_probability_count < MWW_WINDOW_SIZE) {
        return false;
    }

    uint32_t sum = 0;
    for (int i = 0; i < MWW_WINDOW_SIZE; i++) {
        sum += s_probabilities[i];
    }

    uint8_t average = static_cast<uint8_t>(sum / MWW_WINDOW_SIZE);
    int64_t now_ms = esp_timer_get_time() / 1000;

    static int64_t s_last_debug_ms = 0;
    if (probability >= 55 && (now_ms - s_last_debug_ms) >= 400) {
        s_last_debug_ms = now_ms;
        ESP_LOGI(TAG, "MWW score: prob=%u avg=%u (thr=%d)",
                 probability, average, MWW_THRESHOLD);
    }

    if (average <= MWW_RELEASE_THRESHOLD) {
        s_latched = false;
    }

    if (s_feature_count < MWW_WARMUP_SLICES) {
        return false;
    }

    if (average >= MWW_THRESHOLD &&
        !s_latched &&
        (now_ms - s_last_detection_ms) >= MWW_COOLDOWN_MS) {

        s_latched = true;
        s_last_detection_ms = now_ms;

        ESP_LOGI(
            TAG,
            "WAKE WORD DETECTED: probability=%u average=%u",
            probability,
            average
        );

        return true;
    }

    return false;
}

esp_err_t mww_runner_init(void)
{
    ESP_LOGI(TAG, "Initializing microWakeWord...");

    const tflite::Model *model = tflite::GetModel(jarvis_ru_tflite_start);
    if (!model || model->version() != TFLITE_SCHEMA_VERSION) {
        ESP_LOGE(TAG, "Invalid TFLite model or schema version");
        return ESP_FAIL;
    }

    if (!register_operators()) {
        ESP_LOGE(TAG, "Failed to register TFLite operators");
        return ESP_FAIL;
    }

    s_tensor_arena = static_cast<uint8_t *>(
        heap_caps_aligned_alloc(
            16,
            MWW_TENSOR_ARENA_SIZE,
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        )
    );

    s_variable_arena = static_cast<uint8_t *>(
        heap_caps_aligned_alloc(
            16,
            MWW_VARIABLE_ARENA_SIZE,
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        )
    );

    if (!s_tensor_arena || !s_variable_arena) {
        ESP_LOGE(TAG, "Failed to allocate TFLite arenas");
        return ESP_ERR_NO_MEM;
    }

    memset(s_tensor_arena, 0, MWW_TENSOR_ARENA_SIZE);
    memset(s_variable_arena, 0, MWW_VARIABLE_ARENA_SIZE);

    s_allocator = tflite::MicroAllocator::Create(
        s_variable_arena,
        MWW_VARIABLE_ARENA_SIZE
    );
    if (!s_allocator) {
        ESP_LOGE(TAG, "Failed to create MicroAllocator");
        return ESP_FAIL;
    }

    s_resource_variables = tflite::MicroResourceVariables::Create(
        s_allocator,
        MWW_RESOURCE_VARIABLES
    );
    if (!s_resource_variables) {
        ESP_LOGE(TAG, "Failed to create resource variables");
        return ESP_FAIL;
    }

    s_interpreter = new tflite::MicroInterpreter(
        model,
        s_resolver,
        s_tensor_arena,
        MWW_TENSOR_ARENA_SIZE,
        s_resource_variables
    );
    if (!s_interpreter) {
        ESP_LOGE(TAG, "Failed to create interpreter");
        return ESP_ERR_NO_MEM;
    }

    if (s_interpreter->AllocateTensors() != kTfLiteOk) {
        ESP_LOGE(TAG, "AllocateTensors failed");
        return ESP_FAIL;
    }

    s_input = s_interpreter->input(0);
    s_output = s_interpreter->output(0);
    if (!s_input || !s_output) {
        ESP_LOGE(TAG, "Input/output tensor is NULL");
        return ESP_FAIL;
    }

    if (s_input->type != kTfLiteInt8 ||
        s_input->dims->size != 3 ||
        s_input->dims->data[0] != 1 ||
        s_input->dims->data[1] != MWW_STRIDE ||
        s_input->dims->data[2] != MWW_FEATURES) {
        ESP_LOGE(TAG, "Unexpected input tensor");
        return ESP_FAIL;
    }

    if (s_output->type != kTfLiteUInt8 ||
        s_output->dims->size != 2 ||
        s_output->dims->data[0] != 1 ||
        s_output->dims->data[1] != 1) {
        ESP_LOGE(TAG, "Unexpected output tensor");
        return ESP_FAIL;
    }

    if (s_input->params.zero_point != -128 ||
        fabsf(s_input->params.scale - 0.1019607857f) > 0.0001f) {
        ESP_LOGE(TAG, "Unexpected input quantization: scale=%.8f zp=%d",
                 s_input->params.scale, static_cast<int>(s_input->params.zero_point));
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Model input: [1, %d, %d], INT8 (thr=%d, win=%d)",
             MWW_STRIDE, MWW_FEATURES, MWW_THRESHOLD, MWW_WINDOW_SIZE);
    ESP_LOGI(TAG, "Model output: UINT8");

    init_frontend_config();

    if (!FrontendPopulateState(&s_frontend_config, &s_frontend_state, 16000)) {
        ESP_LOGE(TAG, "Frontend initialization failed");
        return ESP_FAIL;
    }

    memset(s_feature_buffer, 0, sizeof(s_feature_buffer));
    memset(s_probabilities, 0, sizeof(s_probabilities));

    s_stride_index = 0;
    s_probability_index = 0;
    s_probability_count = 0;
    s_feature_count = 0;
    s_latched = false;
    s_last_detection_ms = 0;

    ESP_LOGI(TAG, "microWakeWord initialized successfully");
    return ESP_OK;
}

bool mww_runner_process(const int16_t *pcm, size_t samples)
{
    if (!pcm || samples == 0 || !s_interpreter) {
        return false;
    }

    bool detected = false;
    size_t consumed_total = 0;

    while (consumed_total < samples) {
        size_t processed_samples = 0;

        FrontendOutput frontend_output = FrontendProcessSamples(
            &s_frontend_state,
            pcm + consumed_total,
            samples - consumed_total,
            &processed_samples
        );

        if (processed_samples == 0) {
            break;
        }

        consumed_total += processed_samples;

        if (frontend_output.size == 0) {
            continue;
        }

        if (frontend_output.size % MWW_FEATURES != 0) {
            ESP_LOGE(TAG, "Invalid frontend output size: %u",
                     (unsigned)frontend_output.size);
            continue;
        }

        for (size_t offset = 0; offset < frontend_output.size; offset += MWW_FEATURES) {
            quantize_features(
                frontend_output.values + offset,
                MWW_FEATURES,
                s_feature_buffer
            );

            s_feature_count++;

            if (run_inference()) {
                detected = true;
            }
        }
    }

    return detected;
}