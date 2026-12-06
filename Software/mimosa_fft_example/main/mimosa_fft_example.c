/*
 * MIMOSA - Ejemplo FFT (Transformada Rapida de Fourier)
 * ------------------------------------------------------
 * Plataforma : ESP32-S3 (proyecto MIMOSA usa ESP32-S3-WROOM-1(N16))
 * Framework  : ESP-IDF v5.5.4 (C)
 * DSP        : esp-dsp (espressif/esp-dsp) -> dsps_fft2r_fc32 (FFT real, float32)
 *
 * QUE HACE:
 *   1) Captura N muestras a Fs.
 *   2) FUENTE DE SENAL (se imprime claramente cual se usa PRIMERO):
 *        - FFT_SOURCE_SIM : senal SINTETICA por software (no necesita hardware) [POR DEFECTO]
 *        - FFT_SOURCE_ADC : ADC1 interno del ESP32-S3 (entrada analogica real)
 *        - FFT_SOURCE_I2S : ADC externo por I2S (MIMOSA TAA3020 / microfono acondicionado)
 *   3) Quita DC (resta la media), aplica ventana (Hann/Hamming/rectangular).
 *   4) Calcula FFT (esp-dsp), bit-reversal.
 *   5) Espectro de magnitud bins k=0..N/2, f_k = k*Fs/N.
 *      - amplitud = 2*|X[k]|/suma_ventana        (bin0 y bin Nyquist sin factor 2)
 *      - dB       = 20*log10(amplitud)
 *   6) Detecta picos dominantes, imprime tabla por UART + grafica ASCII (dsps_view),
 *      y deja mag[]/freq[] listos para dibujar en la pantalla de MIMOSA (req. IU-09/RF-11).
 *
 * Conceptos clave (ver manual): muestreo, teorema de Nyquist (Fs > 2*Fmax),
 * filtro antialiasing, N potencia de dos, resolucion dF = Fs/N, Nyquist = Fs/2,
 * componente DC, spectral leakage + ventana, magnitud vs dB, aliasing.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_system.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "esp_dsp.h"            // esp-dsp: dsps_fft2r_*, dsps_wind_*, dsps_tone_gen_*, dsps_view

#if CONFIG_FFT_SOURCE_ADC
#include "esp_adc/adc_oneshot.h"
#endif

#if CONFIG_FFT_SOURCE_I2S
#include "driver/i2s_std.h"
#include "driver/i2s_common.h"
#endif

static const char *TAG = "mimosa_fft";

/* --------------------------- Parametros --------------------------- */
#define FFT_N            CONFIG_FFT_N                 /* numero de muestras (potencia de dos) */
#define SAMPLE_RATE_HZ   CONFIG_SAMPLE_RATE_HZ        /* Fs */
#define NYQUIST_HZ       ((float)SAMPLE_RATE_HZ / 2.0f)
#define BIN_RES_HZ       ((float)SAMPLE_RATE_HZ / (float)FFT_N)   /* dF = Fs / N */

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* Buffers alineados a 16 bytes (requisito de esp-dsp). Estaticos para no usar pila. */
__attribute__((aligned(16))) static float x_buf[FFT_N];        /* muestras en el tiempo        */
__attribute__((aligned(16))) static float wind[FFT_N];         /* coeficientes de ventana      */
__attribute__((aligned(16))) static float y_cf[FFT_N * 2];     /* FFT compleja re/im entrelaz. */
__attribute__((aligned(16))) static float mag[FFT_N / 2 + 1];  /* |X[k]| k=0..N/2              */
__attribute__((aligned(16))) static float amp[FFT_N / 2 + 1];  /* amplitud normalizada         */
__attribute__((aligned(16))) static float db[FFT_N / 2 + 1];   /* 20*log10(|X|)                */
__attribute__((aligned(16))) static float freq[FFT_N / 2 + 1]; /* f_k = k*Fs/N                 */

/* ----------------------- Fuente de senal ------------------------- */
static const char *fft_source_name(void)
{
#if CONFIG_FFT_SOURCE_SIM
    return "SIM (sintetica)";
#elif CONFIG_FFT_SOURCE_ADC
    return "ADC1 (ESP32-S3)";
#elif CONFIG_FFT_SOURCE_I2S
    return "I2S (ADC externo / TAA3020)";
#else
    return "?";
#endif
}

#if CONFIG_FFT_SOURCE_ADC
static adc_oneshot_unit_handle_t s_adc1 = NULL;

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc1));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,          /* rango ~0..3.3 V (MIMOSA debe acondicionar 0..3.3V) */
        .bitwidth = ADC_BITWIDTH_12,       /* 12 bits -> 0..4095 */
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc1, (adc_channel_t)CONFIG_ADC_CHANNEL, &chan_cfg));
    ESP_LOGI(TAG, "ADC1 canal %d inicializado (12 bit, aten 12 dB). Fs asumida = %d Hz",
             CONFIG_ADC_CHANNEL, SAMPLE_RATE_HZ);
}
#endif

#if CONFIG_FFT_SOURCE_I2S
static i2s_chan_handle_t s_rx = NULL;

static void i2s_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &s_rx));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                        CONFIG_I2S_SAMPLE_BITS == 24 ? I2S_DATA_BIT_WIDTH_24BIT :
                        CONFIG_I2S_SAMPLE_BITS == 32 ? I2S_DATA_BIT_WIDTH_32BIT :
                        I2S_DATA_BIT_WIDTH_16BIT,
                        I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = CONFIG_I2S_BCLK_GPIO,
            .ws   = CONFIG_I2S_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din  = CONFIG_I2S_DIN_GPIO,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx));
    ESP_LOGI(TAG, "I2S RX iniciado: BCLK=%d WS=%d DIN=%d Fs=%d Hz",
             CONFIG_I2S_BCLK_GPIO, CONFIG_I2S_WS_GPIO, CONFIG_I2S_DIN_GPIO, SAMPLE_RATE_HZ);
}
#endif

/* Captura N muestras a Fs en x[0..N-1] normalizadas ~[-1,1]. */
static void capture_samples(float *x, size_t n, uint32_t fs_hz)
{
#if CONFIG_FFT_SOURCE_SIM
    /* ---- SENAL SINTETICA (SE USA PRIMERO; no necesita hardware) ----
       dos senoidales de frecuencia y amplitud conocidas (+ ruido opcional).      */
    const float f1 = (float)CONFIG_SIM_FREQ1_HZ;
    const float f2 = (float)CONFIG_SIM_FREQ2_HZ;
    const float a1 = (float)CONFIG_SIM_AMP1 / 100.0f;
    const float a2 = (float)CONFIG_SIM_AMP2 / 100.0f;
    for (size_t i = 0; i < n; i++) {
        float t = (float)i / (float)fs_hz;
        x[i] = a1 * sinf(2.0f * M_PI * f1 * t) + a2 * sinf(2.0f * M_PI * f2 * t + 0.5f);
#if CONFIG_SIM_NOISE
        x[i] += 0.02f * ((float)rand() / (float)RAND_MAX - 0.5f) * 2.0f;
#endif
    }
#elif CONFIG_FFT_SOURCE_ADC
    /* ---- ADC1 interno del ESP32-S3 (captura real; pines verificar en KiCAD) ---- */
    const float adc_mid = 2047.5f;   /* 12 bits, sin calibrar; ideal ~Vref/2. Ver manual. */
    int raw = 0;
    for (size_t i = 0; i < n; i++) {
        if (adc_oneshot_read(s_adc1, (adc_channel_t)CONFIG_ADC_CHANNEL, &raw) == ESP_OK) {
            x[i] = ((float)raw - adc_mid) / adc_mid;   /* aprox. [-1,1] */
        } else {
            x[i] = 0.0f;
        }
    }
    (void)fs_hz;   /* Fs real la fija el tiempo entre lecturas; se ASUME CONFIG_SAMPLE_RATE_HZ */
#elif CONFIG_FFT_SOURCE_I2S
    /* ---- I2S: ADC externo (MIMOSA TAA3020). Pines verificar en KiCAD ---- */
    int16_t *raw16 = (int16_t *)malloc(n * sizeof(int16_t) * 2);
    if (raw16 == NULL) { memset(x, 0, n * sizeof(float)); return; }
    size_t got = 0;
    if (i2s_channel_read(s_rx, raw16, n * sizeof(int16_t) * 2, &got, pdMS_TO_TICKS(1000)) == ESP_OK) {
        size_t samples = got / sizeof(int16_t);
        for (size_t i = 0; i < n; i++) {
            int16_t v = (i < samples) ? raw16[i] : 0;
            x[i] = (float)v / 32768.0f;    /* 16-bit signed -> [-1,1] */
        }
    } else {
        memset(x, 0, n * sizeof(float));
    }
    free(raw16);
    (void)fs_hz;
#else
    memset(x, 0, n * sizeof(float));
    (void)fs_hz;
#endif
}

/* --------------------------- Ventana ------------------------------ */
static float apply_window(float *x, float *w, size_t n)
{
    float sum = 0.0f;
#if CONFIG_FFT_WINDOW_HANN
    dsps_wind_hann_f32(w, (int)n);
#elif CONFIG_FFT_WINDOW_HAMMING
    dsps_wind_hamming_f32(w, (int)n);
#else
    for (size_t i = 0; i < n; i++) w[i] = 1.0f;
#endif
    for (size_t i = 0; i < n; i++) { sum += w[i]; x[i] *= w[i]; }
    return sum;
}

/* --------------------------- Espectro ----------------------------- */
/* Calcula |X[k]|, amplitud normalizada, dB y frecuencia para k=0..N/2. */
static void compute_spectrum(const float *win, size_t n, float win_sum, uint32_t fs_hz)
{
    for (size_t i = 0; i < n; i++) {
        y_cf[2 * i + 0] = x_buf[i];   /* NOTA: la ventana ya se aplico sobre x_buf */
        y_cf[2 * i + 1] = 0.0f;       /* parte imaginaria = 0 (senal real)         */
    }
    (void)win;

    /* FFT radix-2 + bit reversal (esp-dsp) */
    dsps_fft2r_fc32(y_cf, (int)n);
    dsps_bit_rev_fc32(y_cf, (int)n);
    /* NOTA: dsps_cplx2reC_fc32() NO hace falta para una sola senal real;
       solo sirve para extraer DOS espectros reales de una FFT compleja. */

    size_t half = n / 2;
    /* amplitud normalizada: |X| de una senoidal de amplitud 'a' en bin exacto = a*win_sum/2,
       luego amp = 2*|X|/win_sum = a. esp-dsp NO escala por 1/N; nosotros aplicamos la
       normalizacion. bin DC (k=0) y bin Nyquist (k=N/2) no llevan factor 2. */
    float norm = (win_sum > 0.0f) ? (1.0f / win_sum) : (1.0f / (float)n);
    for (size_t k = 0; k <= half; k++) {
        float re = y_cf[2 * k + 0];
        float im = y_cf[2 * k + 1];
        float m = sqrtf(re * re + im * im);
        mag[k] = m;                                 /* |X[k]| sin normalizar */
        float a = 2.0f * m * norm;
        if (k == 0 || k == half) a *= 0.5f;         /* sin factor 2 en DC/Nyquist */
        amp[k] = a;                                 /* amplitud normalizada ~[-1,1] */
        db[k] = 20.0f * log10f(a > 1e-12f ? a : 1e-12f);   /* dB sobre amplitud (0 dB = full scale) */
        freq[k] = (float)k * (float)fs_hz / (float)n;
    }
}

/* ------------------------- Picos dominantes ----------------------- */
static void print_top_peaks(size_t n, int top_k)
{
    size_t half = n / 2;
    ESP_LOGI(TAG, "---- %d picos dominantes (ignorando DC) ----", top_k);
    /* seleccion simple: marcar maximos locales */
    char *taken = (char *)calloc(half + 1, 1);
    if (taken == NULL) return;
    for (int p = 0; p < top_k; p++) {
        float best = -1.0f; size_t bestk = 0; bool found = false;
        for (size_t k = 1; k < half; k++) {              /* k=1..half-1, sin DC */
            if (taken[k]) continue;
            if (k > 1 && mag[k] < mag[k - 1]) continue;  /* maximo local */
            if (k < half - 1 && mag[k] < mag[k + 1]) continue;
            if (mag[k] > best) { best = mag[k]; bestk = k; found = true; }
        }
        if (!found) break;
        taken[bestk] = 1;
        ESP_LOGI(TAG, "  pico %d: k=%3u  f=%8.2f Hz   |X|=%.6f  amp=%.4f  %.2f dB",
                 p + 1, (unsigned)bestk, freq[bestk], mag[bestk], amp[bestk], db[bestk]);
    }
    free(taken);
}

/* ----------------------------- Tarea ------------------------------ */
static void fft_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(CONFIG_FFT_PERIOD_MS);
    size_t half = FFT_N / 2;

    while (1) {
        /* 1) adquirir N muestras */
        capture_samples(x_buf, FFT_N, SAMPLE_RATE_HZ);

#if CONFIG_FFT_REMOVE_DC
        /* 2) quitar componente DC (media) */
        double acc = 0.0;
        for (size_t i = 0; i < FFT_N; i++) acc += x_buf[i];
        float mean = (float)(acc / FFT_N);
        for (size_t i = 0; i < FFT_N; i++) x_buf[i] -= mean;
#endif

        /* 3) ventana + 4) FFT + 5) espectro */
        float win_sum = apply_window(x_buf, wind, FFT_N);
        compute_spectrum(wind, FFT_N, win_sum, SAMPLE_RATE_HZ);

        /* 6) salida */
        ESP_LOGI(TAG, "=== FFT N=%d Fs=%d Hz  dF=%.3f Hz  Nyquist=%.1f Hz  ventana=%s  fuente=%s ===",
                 FFT_N, SAMPLE_RATE_HZ, BIN_RES_HZ, NYQUIST_HZ,
#if CONFIG_FFT_WINDOW_HANN
                 "Hann",
#elif CONFIG_FFT_WINDOW_HAMMING
                 "Hamming",
#else
                 "rectangular",
#endif
                 fft_source_name());

#if CONFIG_FFT_PRINT_ALL_BINS
        ESP_LOGI(TAG, "k, freq_Hz, |X|, amp, dB");
        for (size_t k = 0; k <= half; k++) {
            printf("BIN,%u,%.3f,%.6f,%.6f,%.3f\n",
                   (unsigned)k, freq[k], mag[k], amp[k], db[k]);
        }
#endif
        print_top_peaks(FFT_N, CONFIG_FFT_TOP_PEAKS);

        /* grafica ASCII en terminal (dB) */
        dsps_view(db, (int)half, 64, 10, -80.0f, 0.0f, '|');

        vTaskDelay(period);
    }
}

/* ---------------------------- app_main ---------------------------- */
void app_main(void)
{
    ESP_LOGI(TAG, "MIMOSA FFT example - ESP32-S3 + ESP-IDF + esp-dsp");
    ESP_LOGI(TAG, "FFT_SOURCE=%s  (POR DEFECTO se usa PRIMERO señal sintetica; cambia con 'idf.py menuconfig')",
             fft_source_name());

    /* validar N potencia de dos y <= tabla esp-dsp */
    bool pow2 = (FFT_N > 0) && ((FFT_N & (FFT_N - 1)) == 0);
    if (!pow2) {
        ESP_LOGE(TAG, "FFT_N=%d no es potencia de dos. Ajusta CONFIG_FFT_N.", FFT_N);
        return;
    }
#ifdef CONFIG_DSP_MAX_FFT_SIZE
    if (FFT_N > CONFIG_DSP_MAX_FFT_SIZE) {
        ESP_LOGE(TAG, "FFT_N=%d > CONFIG_DSP_MAX_FFT_SIZE=%d. Ajusta menuconfig esp-dsp.",
                 FFT_N, CONFIG_DSP_MAX_FFT_SIZE);
        return;
    }
#endif

    /* inicializar esp-dsp FFT (tablas de seno/coseno) */
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "dsps_fft2r_init_fc32 fallo: %s", esp_err_to_name(ret));
        return;
    }

#if CONFIG_FFT_SOURCE_ADC
    adc_init();
#endif
#if CONFIG_FFT_SOURCE_I2S
    i2s_init();
#endif

    ESP_LOGI(TAG, "N=%d  Fs=%d Hz  dF=%.3f Hz  Nyquist=%.1f Hz",
             FFT_N, SAMPLE_RATE_HZ, BIN_RES_HZ, NYQUIST_HZ);

    xTaskCreate(fft_task, "fft_task", 8192, NULL, 5, NULL);
}
