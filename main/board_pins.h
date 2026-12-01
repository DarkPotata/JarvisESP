#pragma once

// Аппаратный MUTE усилителя TPA3118 через оптопару PC817 (резерв)
// HIGH = усилитель заглушен, LOW = усилитель активен
#define PIN_AMP_MUTE        4
#define AMP_MUTE_LEVEL      1
#define AMP_UNMUTE_LEVEL    0

// ЦАП PCM5102A (I2S_0 — вывод звука)
#define PIN_DAC_BCK         5
#define PIN_DAC_LCK         6
#define PIN_DAC_DIN         7

// Микрофон INMP441 (I2S_1 — захват голоса)
#define PIN_MIC_SCK         15
#define PIN_MIC_WS          16
#define PIN_MIC_SD          17