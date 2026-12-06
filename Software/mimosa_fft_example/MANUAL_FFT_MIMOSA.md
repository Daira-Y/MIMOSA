# MANUAL DE USUARIO — Ejemplo FFT de MIMOSA

**Proyecto:** MIMOSA (plataforma didáctica de acondicionamiento y análisis de señales)
**Ejemplo:** `mimosa_fft_example` — Transformada Rápida de Fourier (FFT)
**Versión:** 1.0
**Estado del proyecto:** Ejemplo de software; **hardware no probado en placa**
**Plataforma principal:** ESP32-S3 (MIMOSA usa **ESP32-S3-WROOM-1(N16)**)
**Framework:** ESP-IDF **v5.5.4** (C)
**Biblioteca DSP:** **esp-dsp** (`espressif/esp-dsp`, componente oficial de Espressif)
**Aplicación:** Educación, experimentación y análisis de señales.

> Este manual es **solo para el ejemplo FFT**. No cubre el dispositivo MIMOSA completo
> (bocina, SD, ecualización, filtros, alimentación, carcasa, pantalla…). Para el
> equipo entero, consulta `Documentos\MANUAL DE USUARIO.pdf`. La estructura y el estilo
> se toman de ese manual, ajustados a lo que este ejemplo necesita.

---

## 1. Introducción

Este ejemplo muestra, en **C sobre ESP-IDF**, cómo realizar una **Transformada Rápida de
Fourier (FFT)** en un **ESP32-S3** usando la biblioteca oficial **esp-dsp**. Toma **N**
muestras a una frecuencia de muestreo **Fs**, limpia la señal, aplica una **ventana**,
calcula la FFT y entrega el **espectro de frecuencia** (magnitud/amplitud y dB, picos
dominantes) por el puerto serie (UART), con una gráfica ASCII y con los datos listos
para dibujar en la pantalla de **MIMOSA**.

**¿Cuál es la fuente de señal? Se usa PRIMERO señal sintética.** El ejemplo arranca en
modo **`FFT_SOURCE_SIM`**: genera por software una señal conocida (dos senoidales de
frecuencia y amplitud configurables + ruido opcional) para que puedas **compilar, grabar
y verificar la FFT sin conectar ningún hardware**. Si lo deseas, puedes usar **ambas**:
mantén `SIM` para aprender y, cuando tengas la placa, cambia a **`FFT_SOURCE_ADC`**
(entrada analógica real del ESP32-S3) o **`FFT_SOURCE_I2S`** (micrófono acondicionado /
ADC externo de MIMOSA). **Siempre se imprime en el log qué fuente está activa**
(`FFT_SOURCE=...`).

En **MIMOSA**, el objetivo es precisamente esto: captar una señal (micrófono analógico
o generador externo), digitalizarla y **mostrar la gráfica FFT** para estudiar
**muestreo (teorema de Nyquist)**, **frecuencia, amplitud y procesamiento digital**
(ver `Documentos\Documento Mimosa.pdf`, requisitos **RF-11**, **IU-09**, **RF-07**,
**RF-23/RF-24**, y `Preguntas.txt`).

---

## 2. Objetivo del ejemplo

Dar una base **mínima, clara y correcta** para:

1. **Capturar N muestras** a una frecuencia de muestreo definida **Fs**.
2. **Limpiar** la señal (quitar **DC**) y **aplicar ventana** (Hann por defecto).
3. **Calcular la FFT** con **esp-dsp** (`dsps_fft2r_fc32`, radix-2, float32, optimizada
   para ESP32-S3).
4. Obtener el **espectro de magnitud** (`|X[k]|`, amplitud normalizada, dB), la
   **frecuencia de cada bin** `f_k = k·Fs/N`, la **resolución** `Δf = Fs/N`, el
   **Nyquist** `Fs/2`, y los **picos dominantes**.
5. **Imprimir** resultados por UART y dejar `mag[]/amp[]/db[]/freq[]` listos para
   **dibujar en la pantalla** de MIMOSA.
6. Permitir elegir **fuente** (`SIM`/`ADC`/`I2S`), **N**, **Fs**, **ventana** y demás
   parámetros por **`menuconfig`** sin tocar el código.

---

## 3. Descripción del ejemplo

**Nombre:** `mimosa_fft_example` · **Componente main en C** · **Target `esp32s3`.**

### 3.1 Qué hace (flujo)

1. **Adquiere N muestras** `x[0..N-1]` a **Fs** (`capture_samples()`).
2. **Quita componente DC** (resta la media) — opcional `CONFIG_FFT_REMOVE_DC` (por defecto sí).
3. **Aplica ventana** (`dsps_wind_hann_f32`, `dsps_wind_hamming_f32`, o rectangular) —
   reduce *spectral leakage*.
4. **Empaqueta** señal real en array complejo entrelazado `re,im` (`im=0`), alineado a 16.
5. **FFT**: `dsps_fft2r_fc32(y_cf, N)` + `dsps_bit_rev_fc32(y_cf, N)`.
6. **Espectro** `k=0..N/2`: `|X[k]|`, **amplitud** `2·|X|/Σventana`
   (bins DC y Nyquist **sin** factor 2), **dB** `20·log10(amplitud)`, `f_k=k·Fs/N`.
7. **Picos dominantes** (máximos locales, sin contar DC).
8. **Salida**: `ESP_LOGI` (tabla + parámetros), `printf("BIN,...")` opcional,
   `dsps_view(...)` gráfica ASCII, y arrays `mag/amp/db/freq`.
9. **Bucle** FreeRTOS cada `CONFIG_FFT_PERIOD_MS`.

### 3.2 Fuente de señal (qué se usa PRIMERO)

| `FFT_SOURCE` (Kconfig) | Qué es | Hardware | Se usa… |
|---|---|---|---|
| `FFT_SOURCE_SIM` | **Señal sintética** (2 senoidales + ruido opcional) | **no** | **PRIMERO, por defecto** |
| `FFT_SOURCE_ADC` | **ADC1 interno ESP32-S3** (analógico real) | sí | "ambas": captura real simple |
| `FFT_SOURCE_I2S` | **I2S**, ADC externo (**MIMOSA TAA3020** / mic acondicionado) | sí | "ambas": hardware MIMOSA |

En el log de arranque siempre aparece: `FFT_SOURCE=SIM (sintetica)` / `ADC1 (ESP32-S3)` /
`I2S (ADC externo / TAA3020)`. Cambia con `idf.py menuconfig` → *MIMOSA FFT example* →
*Fuente de la senal*. **No tienes que desactivar `SIM` para usar hardware**: eliges la
fuente; lo que está activo se imprime.

**Modo sintético (SIM, por defecto):** `SIM_FREQ1_HZ=1000`, `SIM_AMP1=50`,
`SIM_FREQ2_HZ=2000`, `SIM_AMP2=25`, `SIM_NOISE=n`. Con `Fs=16000`, `N=1024`
(`Δf=15.625 Hz`), **1000 Hz cae en el bin 64** y **2000 Hz en el bin 128**; verás picos
de amplitud ≈0.50 y ≈0.25. (Verificado numéricamente con la misma tubería.)

---

## 4. Requisitos

### 4.1 Hardware
- **ESP32-S3** (MIMOSA: **ESP32-S3-WROOM-1(N16)**; cualquier placa ESP32-S3-DevKitC-1 sirve para SIM).
- Cable USB (datos) para **flashear/monitor**; puerto **COMx**.
- *(Solo para `FFT_SOURCE_ADC`)* señal **0..3.3 V** en un **ADC1** (ESP32-S3: **ADC1_CH0..CH9 = GPIO1..GPIO10**;
  **no ADC2**, se desactiva con Wi-Fi), **GND común**, respetando el **acondicionamiento de MIMOSA**.
- *(Solo para `FFT_SOURCE_I2S` / hardware MIMOSA real)* micrófono analógico acondicionado
  (**LMA2718B381-OA7** en el esquemático; **20 Hz–20 kHz, ≥60 dB SNR** objetivo) + **ADC externo
  (TAA3020 en MIMOSA; NAU8810 aparece como "considerado" en el SRS pero no en el esquemático)**;
  I2S `BCLK/FSYNC/SDOUT`. **VERIFICA la numeración de GPIO en el netlist de KiCAD** (`KiCAD\Mimosa\Mimosa.kicad_sch`);
  en este ejemplo los pines I2S son **configurables**. **No conectes señales peligrosas** (ver §17).

### 4.2 Software
- **ESP-IDF v5.5.4** (este equipo: `D:\Others\Descargas\.espressif\v5.5.4\esp-idf`; tools `C:\Espressif\tools`;
  venv `C:\Espressif\tools\python\v5.5.4\venv`; perfil `C:\Espressif\tools\Microsoft.v5.5.4.PowerShell_profile.ps1`).
- **esp-dsp** (`idf.py add-dependency espressif/esp-dsp`; ya está en `main/idf_component.yml`; se descarga la 1ª vez; necesita red).
- Toolchain Xtensa para `esp32s3`, CMake, Ninja (incluidos en ESP-IDF).

---

## 5. Conceptos básicos

### 5.1 Muestreo
Muestrear es tomar valores discretos de una señal continua a intervalos fijos. La
**frecuencia de muestreo Fs** (Hz) es el número de muestras por segundo.

### 5.2 Teorema de Nyquist–Shannon
Para representar sin pérdida una señal limitada en banda, **Fs > 2·Fmax**
(**Nyquist = Fs/2**). Con **Fs ≤ 2·Fmax** aparece **aliasing** (componentes reflejadas a
frecuencias falsas). Usa un **filtro antialiasing** analógico antes del ADC. MIMOSA
trabaja en audio 20 Hz–20 kHz → **Fs > 40 kHz** (44.1/48 kHz típico). El ejemplo usa
**Fs=16000** por defecto (ajustable) y es una práctica didáctica de muestreo/Nyquist
(**RF-23/RF-24**: submuestreo y aliasing; **RF-07**: Fs modificable).

### 5.3 FFT
La FFT es el algoritmo eficiente de la **Transformada Discreta de Fourier**: convierte N
muestras del dominio del tiempo al dominio de la frecuencia. **X[k]** complejo;
**magnitud |X[k]|** y **fase**. `O(N log N)` frente a `O(N²)`. Requiere **N potencia de
dos** (radix-2). (MIMOSA **RF-11/RF-13/IU-09**: análisis FFT y gráfica de espectro.)

### 5.4 Bins, resolución y Nyquist
- N muestras → N bins; se usan **k=0..N/2** (**N/2+1** bins) para señal real.
- **frecuencia del bin k:** `f_k = k·Fs/N`.
- **resolución:** `Δf = Fs/N`. (Más N o menos Fs → mejor resolución.)
- **k=0:** componente **DC** (media). **k=N/2:** **Nyquist** `Fs/2`.
- Para que una frecuencia `f` caiga **exactamente** en un bin, `f = k·Fs/N` (entero k).

### 5.5 Pre-proceso: DC y ventana
- **Quitar DC** (restar la media) evita que la energía en `k=0` tape los picos.
- **Ventana** (multiplicar antes de FFT) reduce **spectral leakage** cuando la señal no
  encaja en N periodos exactos. **Hann** (por defecto) es buena para espectros; el coste
  es ensanchar picos. **Rectangular** no altera pero tiene mucha fuga.
- **Amplitud correcta:** la ventana reduce la energía; se **normaliza** por `Σventana`
  (`amp = 2·|X[k]|/Σw`; bins DC/Nyquist sin factor 2). esp-dsp **no** escala por `1/N`.

### 5.6 Magnitud vs dB
- `|X[k]|`, **amplitud normalizada**, o **potencia** `|X|²`.
- **dB:** `20·log10(amplitud)` (0 dB = *full scale*; −6 dB = ½; −20 dB = 1/10).
  (esp-dsp, en su ejemplo oficial, usa potencia `10·log10(|X|²/N)`; aquí se usa
  `20·log10(amplitud normalizada)` para leer amplitud directa. Ver §10.)

---

## 6. Estructura del proyecto

```
software\mimosa_fft_example\
├── CMakeLists.txt                 # proyecto ESP-IDF
├── sdkconfig.defaults             # CONFIG_IDF_TARGET=esp32s3, pila, etc.
├── sdkconfig                      # generado (no editar a mano)
├── build\                         # artefactos (no versionar)
├── main\
│   ├── CMakeLists.txt             # idf_component_register(... REQUIRES esp-dsp esp_adc esp_driver_i2s)
│   ├── idf_component.yml          # espressif/esp-dsp
│   ├── Kconfig.projbuild          # parametros del menuconfig (ver §11)
│   └── mimosa_fft_example.c       # app_main + captura + FFT + salida
├── MANUAL_FFT_MIMOSA.md           # este manual
└── MANUAL_FFT_MIMOSA.pdf          # version PDF
```

---

## 7. Preparar el entorno (ESP-IDF v5.5.4, Windows / PowerShell)

**Paso a paso exacto (verificado en este equipo):**

```powershell
# 1) permitir scripts solo en este proceso
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass -Force

# 2) activar el entorno ESP-IDF v5.5.4 (perfil generado por Espressif Installation Manager)
. 'C:\Espressif\tools\Microsoft.v5.5.4.PowerShell_profile.ps1'

# 3) comprobar
idf.py --version          # -> ESP-IDF v5.5.4
```

Esto define `IDF_PATH`, `IDF_TOOLS_PATH=C:\Espressif\tools`,
`IDF_PYTHON_ENV_PATH=C:\Espressif\tools\python\v5.5.4\venv`, pone `idf.py` en el PATH
(alias `idf.py`; EIM también ofrece `eim select v5.5.4`).

---

## 8. Compilar y grabar

```powershell
cd C:\Users\alexr\Desktop\MIMOSA\software\mimosa_fft_example

idf.py set-target esp32s3                  # target ESP32-S3
idf.py add-dependency espressif/esp-dsp    # ya está en main/idf_component.yml (1ª vez)
idf.py menuconfig                          # opcional: ajustar "MIMOSA FFT example"
idf.py build                               # compilar
idf.py -p COMx flash                        # grabar (cambia COMx; ver Administrador de dispositivos)
idf.py -p COMx monitor                      # ver salida (o: idf.py -p COMx flash monitor)
```

Salir del monitor: `Ctrl+]`. `idf.py fullclean` limpia. Sin placa conectada, **`idf.py
build` siempre funciona** en modo SIM. Los **tres modos** (`SIM`/`ADC`/`I2S`) compilan.

---

## 9. Salida esperada

Modo **SIM** (por defecto), `N=1024`, `Fs=16000`, Hann, `Fs`…, por UART:

```
mimosa_fft: MIMOSA FFT example - ESP32-S3 + ESP-IDF + esp-dsp
mimosa_fft: FFT_SOURCE=SIM (sintetica)  (POR DEFECTO se usa PRIMERO senal sintetica; cambia con 'idf.py menuconfig')
mimosa_fft: N=1024  Fs=16000 Hz  dF=15.625 Hz  Nyquist=8000.0 Hz
mimosa_fft: === FFT N=1024 Fs=16000 Hz  dF=15.625 Hz  Nyquist=8000.0 Hz  ventana=Hann  fuente=SIM (sintetica) ===
mimosa_fft: ---- 5 picos dominantes (ignorando DC) ----
mimosa_fft:   pico 1: k= 64  f= 1000.00 Hz   |X|=128.000000  amp=0.5000  -6.02 dB
mimosa_fft:   pico 2: k=128  f= 2000.00 Hz   |X|= 64.000000  amp=0.2500  -12.04 dB
mimosa_fft:   pico 3: ...
... (gráfica ASCII dsps_view) ...
```

- **Con `CONFIG_FFT_PRINT_ALL_BINS=y`** además imprime `BIN,k,freq_Hz,|X|,amp,dB` para k=0..N/2.
- Con `SIM`, picos en **k=64 (1000 Hz)** y **k=128 (2000 Hz)**, amp ≈0.50/0.25, DC≈0
  (verificado con la misma tubería numérica). (En esp-dsp, los valores exactos los da el
  hardware; la corrección del algoritmo la garantiza esp-dsp.)

---

## 10. Explicación del código (`main/mimosa_fft_example.c`)

### 10.1 Includes y esp-dsp
```c
#include "esp_dsp.h"          // dsps_fft2r_*, dsps_wind_*, dsps_tone_gen_*, dsps_view
#include "esp_adc/adc_oneshot.h"   // solo FFT_SOURCE_ADC
#include "driver/i2s_std.h"        // solo FFT_SOURCE_I2S
```

### 10.2 Buffers (alineados 16, estáticos)
```c
__attribute__((aligned(16))) static float x_buf[FFT_N];        // muestras tiempo
__attribute__((aligned(16))) static float wind[FFT_N];         // ventana
__attribute__((aligned(16))) static float y_cf[FFT_N*2];       // FFT compleja re/im
__attribute__((aligned(16))) static float mag[FFT_N/2+1];      // |X[k]|
__attribute__((aligned(16))) static float amp[FFT_N/2+1];      // amplitud normalizada
__attribute__((aligned(16))) static float db[FFT_N/2+1];       // 20log10(amp)
__attribute__((aligned(16))) static float freq[FFT_N/2+1];     // f_k
```

### 10.3 Inicialización (app_main)
- Comprueba **N potencia de dos** y `FFT_N <= CONFIG_DSP_MAX_FFT_SIZE`.
- `esp_err_t ret = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);` (tablas FFT;
  `ESP_ERROR_CHECK`-style; `NULL` = tabla interna).
- FFT_SOURCE: `adc_init()` / `i2s_init()`.
- `xTaskCreate(fft_task, ...)`.

### 10.4 Adquisición `capture_samples(float *x, n, fs)`
- **SIM:** `x[i] = a1·sin(2πf1 t) + a2·sin(2πf2 t + φ) (+ ruido)`, `t=i/Fs`.
- **ADC1:** `adc_oneshot_read(...)`, normaliza `(raw-2047.5)/2047.5` (12 bit ~[0,3.3 V];
  **sin calibración**; ver §14). **Fs real depende del tiempo entre lecturas; se ASUME `CONFIG_SAMPLE_RATE_HZ`.**
- **I2S:** `i2s_channel_read(...)`, int16→`v/32768`. Pines `CONFIG_I2S_*`. Fs la marca el ADC. **Hardware no verificado.**

### 10.5 Quitar DC + ventana
```c
// quitar DC
float mean = ...; for (i) x_buf[i] -= mean;
// ventana: dsps_wind_hann_f32(wind,N) | dsps_wind_hamming_f32 | rectangular=1
// suma ventana (win_sum) para normalizar amplitud; x[i] *= w[i]
```

### 10.6 FFT (esp-dsp)
```c
for (i=0;i<n;i++){ y_cf[2*i+0]=x_buf[i]; y_cf[2*i+1]=0.0f; }
dsps_fft2r_fc32(y_cf, n);        // radix-2, float32, NO escala 1/N
dsps_bit_rev_fc32(y_cf, n);      // reordenar bit-reversal
// dsps_cplx2reC_fc32(y_cf,n);   // NO necesario para UNA senal real;
//                               // sirve para extraer DOS espectros reales de una FFT compleja
```

### 10.7 Espectro
```c
float norm = 1.0f / win_sum;                 // amplitud: a = 2*|X|/win_sum
for (k=0;k<=n/2;k++){
  float re=y_cf[2*k], im=y_cf[2*k+1], m=sqrtf(re*re+im*im);
  mag[k]=m; amp[k]=2.0f*m*norm; if(k==0||k==n/2) amp[k]*=0.5f;
  db[k]=20.0f*log10f(fmaxf(amp[k],1e-12f)); freq[k]=k*(float)fs/n;
}
```

### 10.8 Picos y salida
- `print_top_peaks()`: máximos locales `k=1..N/2-1`, sin DC, `CONFIG_FFT_TOP_PEAKS`.
- `ESP_LOGI(...)`, `printf("BIN,...")` si `CONFIG_FFT_PRINT_ALL_BINS`,
- `dsps_view(db, n/2, 64, 10, -80.0f, 0.0f, '|')` (gráfica ASCII dB).
- `vTaskDelay(period)`.

---

## 11. Parámetros configurables (`idf.py menuconfig` → "MIMOSA FFT example"; también `#define`/`Kconfig`)

| Símbolo | Defecto | Significado |
|---|---|---|
| `CONFIG_FFT_N` | 1024 | N muestras; **potencia de dos**; `N ≤ CONFIG_DSP_MAX_FFT_SIZE`; `Δf=Fs/N` |
| `CONFIG_SAMPLE_RATE_HZ` | 16000 | Fs (Hz); Nyquist=Fs/2; debe coincidir con la Fs real; audio→Fs>40 kHz |
| `CONFIG_FFT_SOURCE_SIM/ADC/I2S` | SIM | **fuente** (se imprime `FFT_SOURCE=...`); **SIM primero** |
| `CONFIG_FFT_WINDOW_HANN/HAMMING/RECT` | Hann | ventana |
| `CONFIG_FFT_REMOVE_DC` | y | restar media |
| `CONFIG_FFT_PRINT_ALL_BINS` | n | imprimir todos los bins |
| `CONFIG_FFT_TOP_PEAKS` | 5 | nº de picos |
| `CONFIG_FFT_PERIOD_MS` | 500 | periodo entre FFTs |
| `CONFIG_SIM_FREQ1_HZ` / `_AMP1` | 1000 / 50 | comp.1 sintética (Hz / %FS) |
| `CONFIG_SIM_FREQ2_HZ` / `_AMP2` | 2000 / 25 | comp.2 sintética |
| `CONFIG_SIM_NOISE` | n | ruido sintético |
| `CONFIG_ADC_CHANNEL` | 0 | ADC1 canal (0..9→GPIO1..10 S3); verificar KiCAD |
| `CONFIG_ADC_ATTEN_DB_12` | y | aten 12 dB ~0..3.3 V |
| `CONFIG_I2S_BCLK_GPIO` / `_WS_GPIO` / `_DIN_GPIO` | 4/5/6 | I2S pines; **verificar KiCAD** |
| `CONFIG_I2S_SAMPLE_BITS` | 16 | bits I2S |
| `CONFIG_DSP_MAX_FFT_SIZE` | (esp-dsp) | tabla FFT máxima; `N` ≤ este valor |
| `CONFIG_ESP_MAIN_TASK_STACK_SIZE` | 8192 | pila |

---

## 12. Procedimiento de uso

### 12.1 Sin hardware (PRIMERO; modo sintético)
1. Activa ESP-IDF (§7). 2. `idf.py set-target esp32s3`. 3. `idf.py build`. 4. `idf.py -p COMx flash monitor`.
5. Confirma en el log `FFT_SOURCE=SIM (sintetica)`. 6. Verifica picos en k=64/128 (§9).
7. `idf.py menuconfig`: cambia `SIM_FREQ1_HZ`, `SIM_AMP1`, `CONFIG_FFT_N`, `CONFIG_SAMPLE_RATE_HZ`, ventana…; recompila.

### 12.2 Con señal real (captura; "ambas")
1. Asegura que todo sigue funcionando en SIM. 2. Conecta la señal (§14). 3. `idf.py menuconfig`:
   `Fuente de la senal` → `ADC1` o `I2S`. 4. Ajusta pines/canal, `CONFIG_SAMPLE_RATE_HZ` **= Fs real**. 5. Recompila/graba.
6. Confirma `FFT_SOURCE=...`. 7. Observa picos reales. (Señal real sin acondicionar puede saturar; revisa niveles.)

---

## 13. Interpretar el espectro

- **Eje X:** `f_k=k·Fs/N` (Hz). **Resolución** `Δf=Fs/N`. **Máximo** `Fs/2`. **k=0**=DC. **k=N/2**=Nyquist.
- **Eje Y:** `|X|`, **amplitud**, **dB** (`20·log10(amp)`, 0 dB=full scale).
- **Pico en f_k** → componente de frecuencia `f_k`. **Simetría** alrededor de Nyquist (aquí solo se muestra `k≤N/2`).
- **Fuga (leakage):** si la señal no completa ciclos enteros en N, el pico se reparte → ventana.
- **Aliasing:** contenido sobre `Fs/2` se refleja; sube Fs / antialiasing.
- **DC:** `k=0` alto → offset; se elimina restando media.

---

## 14. Conexión a hardware MIMOSA (captura real)

- **`FFT_SOURCE_ADC`:** mic acondicionado/entrada analógica a **ADC1** (ESP32-S3 **GPIO1..GPIO10**; `CONFIG_ADC_CHANNEL`).
  **0..3.3 V**, **GND común**, respetar acondicionamiento; **no** conectar señales peligrosas.
  12 bit; **sin calibrar** (`adc_cali` recomendado); **Fs asumida** (usa timer/ADC continuous para Fs exacta; ver §18).
- **`FFT_SOURCE_I2S` / MIMOSA real:** mic **LMA2718B381-OA7** + acondicionamiento → **TAA3020** (ADC; `IN1P/IN2P`, `MICBIAS`)
  → **I2S `SDOUT/BCLK/FSYNC`** al ESP32-S3. **VERIFICA pines GPIO en KiCAD** (`Mimosa.kicad_sch`); en este ejemplo son
  `CONFIG_I2S_*`. **NAU8810** es "considerado" en el SRS, **no** aparece en el esquemático. **Hardware no probado aquí.**
- **MIMOSA no es hardware finalizado** ("diseño y desarrollo virtual"); confirma el cableado real antes de conectar.
- **Fs para audio:** mic 20 Hz–20 kHz → **Fs > 40 kHz** (44.1/48 kHz); `CONFIG_SAMPLE_RATE_HZ`=Fs real; antialiasing.

---

## 15. Experimentos sugeridos

1. **SIM:** verifica k=64 (1000 Hz) y k=128 (2000 Hz), amp 0.5/0.25. 2. Cambia `SIM_FREQ1_HZ`; mira mover el pico.
3. **Resolución:** `Δf=Fs/N`. Sube N (2048) o baja Fs; compara. 4. **Bin exacto vs entre bins**; compara ventana **rectangular vs Hann**.
5. **Aliasing** (práctica MIMOSA RF-23/RF-24): con `SIM`, pon `SIM_FREQ1_HZ` > Fs/2; observa reflejo. Baja Fs.
6. **DC:** añade offset; observa k=0; activa `FFT_REMOVE_DC`. 7. **Ruido:** `SIM_NOISE`. 8. **Amplitud:** `SIM_AMP1`; compara `amp` vs dB.
9. Con hardware: señal de **generador** de frecuencia conocida; compara medido vs esperado; micrófono con silbido/tono.
10. **MIMOSA:** reúne `mag/amp/db/freq` para dibujar espectro en pantalla (**IU-09/RF-11**); guarda CSV `BIN,...` (y luego SD).

---

## 16. Solución de problemas

| Problema | Causa posible | Recomendación |
|---|---|---|
| No compila | ESP-IDF no activado / sin `esp-dsp` | §7; `idf.py add-dependency espressif/esp-dsp`; `idf.py set-target esp32s3`; `idf.py fullclean` |
| `Failed to resolve component 'esp-dsp'` | manifiesto mal ubicado | `main/idf_component.yml`, no en raíz; rebuild |
| Fallo ejecución de scripts PowerShell | política | `Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass -Force` |
| `CONFIG_DSP_MAX_FFT_SIZE` / `FFT_N` | N no potencia de 2 o N>tabla | `FFT_N` potencia de dos; `N ≤ CONFIG_DSP_MAX_FFT_SIZE` (menuconfig esp-dsp) |
| `dsps_fft2r_init_fc32` falla | sin memoria | reduce N; `CONFIG_DSP_MAX_FFT_SIZE`; pila/`heap` |
| No abre puerto `COMx` | puerto ocupado/incorrecto | Administrador de dispositivos; cierra otros monitores; `idf.py -p COMx` |
| No aparece log | baud/monitor | `idf.py monitor`; reset; `CONFIG_LOG_DEFAULT_LEVEL_INFO` |
| FFT no muestra resultados | sin muestras / fuente | primero SIM; verifica captura; remite a `MANUAL DE USUARIO.pdf` §9 |
| No hay pico / pico en bin equivocado | Fs incorrecta, DC, leakage, saturación, aliasing | `CONFIG_SAMPLE_RATE_HZ`=Fs real; DC removal; Hann; N; nivel de entrada; Nyquist |
| Pico en k=0 grande | offset DC | `FFT_REMOVE_DC=y`; centra señal ~1.65 V (hw); ignora k=0 al buscar picos |
| Saturación / distorsión | nivel de entrada | reduce amplitud; acondicionamiento MIMOSA; no exceder 3.3 V; antialiasing |
| Amplitud no coincide | ventana/escalado | usa `amp=2·|X|/Σw`; bin exacto; DC; compara con SIM |
| `ADC1` no lee | pin/canal/ADC2/Wi-Fi | GPIO1..10 ADC1; `CONFIG_ADC_CHANNEL`; no ADC2; verificar KiCAD; nivel |
| I2S no recibe | pines/Fs/formato | verificar `BCLK/WS/DIN` en KiCAD; Fs; `I2S_SAMPLE_BITS`; hardware |
| Mala Fs real (ADC/I2S) | timing no garantizado | usar ADC continuous/timer o Fs del ADC; `CONFIG_SAMPLE_RATE_HZ`=Fs real |
| Velocidad | N grande / prints | menor N; `FFT_PRINT_ALL_BINS=n`; ESP32-S3 esp-dsp @240 MHz; periodo |
| Se reinicia (watchdog/pila) | pila insuficiente | `CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192`; `xTaskCreate` pila; buffers estáticos |

---

## 17. Recomendaciones de seguridad

Ejemplo educativo de laboratorio. **No excedas límites de tensión/corriente** de las
entradas; **no conectes equipos de potencia** ni señales peligrosas; **no excedas
3.3 V** en ADC1; verifica **tierra común** con instrumentos externos; evita cortos;
**desconecta fuentes** antes de modificar; alimentación según MIMOSA (3.7 V Li-Ion +
carga + LDO; ver `MANUAL DE USUARIO.pdf` §7/§11). Remite a **RS-01..RS-04** del SRS.

---

## 18. Notas honestas / limitaciones

- **ESP-IDF v5.5.4** verificado; **build de los 3 modos** (SIM/ADC/I2S) verificado aquí;
  **no se grabó en placa ni se probó con hardware real**.
- **Correctitud numérica** (SIM + mi tubería) verificada contra una implementación
  independiente (misma señal/ventana/normalización → mismos bins/amplitudes). La
  **FFT en sí la garantiza esp-dsp**.
- **ADC1 sin calibrar** (`adc_cali` recomendado); **Fs asumida** en modo ADC; **Fs real**
  depende del hardware/I2S; **pines GPIO verificar en KiCAD**; **NAU8810** no confirmado.
- **`CONFIG_DSP_MAX_FFT_SIZE`** y nombres exactos de esp-dsp pueden variar con su versión;
  si algo no coincide, revisa `esp-dsp` en `managed_components`.
- **PDF** generado desde este Markdown. Original `Documentos\MANUAL DE USUARIO.pdf` intacto.

---

## 19. Conclusión

Este ejemplo mínimo muestra, con **C + ESP-IDF v5.5.4 + esp-dsp** en **ESP32-S3**, cómo
pasar de **N muestras a Fs** a un **espectro FFT** limpio (**DC + ventana + `dsps_fft2r_fc32`
+ magnitud/amplitud/dB + picos**), **primero con señal sintética** (sin hardware) y
**opcionalmente con captura real** (**ADC1** o **I2S/TAA3020 de MIMOSA**), con parámetros
por `menuconfig` y salida lista para la **gráfica FFT de MIMOSA**. Sienta la base para
filtrado, ecualización, visualización y almacenamiento del proyecto.

**Fin del manual.**
