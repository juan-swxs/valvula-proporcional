#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/dac_oneshot.h"
#include "esp_log.h"

/* ─────────────── DEFINICIÓN DE PINES ─────────────── */
#define PIN_DAC             DAC_CHAN_1      // GPIO25 — Señal proporcional
#define PIN_RELAY_AVANCE    GPIO_NUM_5    // Relé bobina A (avance)
#define PIN_RELAY_RETROCESO GPIO_NUM_17   // Relé bobina B (retroceso)

#define PIN_SENSOR_RETRAIDO  GPIO_NUM_4  // Sensor posición retraída
#define PIN_SENSOR_MITAD     GPIO_NUM_12  // Sensor posición media
#define PIN_SENSOR_EXTENDIDO GPIO_NUM_16  // Sensor posición extendida

#define PIN_BTN_START       GPIO_NUM_18   // Botón START (LOW activo)
#define PIN_BTN_STOP        GPIO_NUM_19   // Botón STOP  (LOW activo)

/* ─────────────── TIEMPOS (ms) ─────────────── */
#define TIEMPO_ESPERA_MITAD_MS   2000  // Pausa en posición media (avance)
#define TIEMPO_ESPERA_FIN_MS     1000  // Pausa en posición extendida
#define TIEMPO_ESPERA_RETRO_MS   2000  // Pausa en posición media (retroceso)
#define TIEMPO_PULSO_RELE_MS      800  // Duración del pulso al relé biestable
#define TIEMPO_SENSOR_TIMEOUT_MS 8000  // Tiempo máximo esperando un sensor

/* ─────────────── VALOR DAC (0–255 → 0V–3.3V) ─────────────── */
#define DAC_VAL_CERO      0     //   0% → 0.00 V  (retraído)
#define DAC_VAL_MITAD   127     //  50% → 1.65 V  (posición media)
#define DAC_VAL_MAXIMO  255     // 100% → 3.30 V  (extendido)

/* ─────────────── ESTADOS DE LA MÁQUINA ─────────────── */
typedef enum {
    ESTADO_REPOSO = 0,       // Esperando START
    ESTADO_RETRAIDO,         // Cilindro retraído confirmado
    ESTADO_AVANCE_MITAD,     // Avanzando hacia la mitad
    ESTADO_ESPERA_MITAD,     // Pausado en la mitad
    ESTADO_AVANCE_TOTAL,     // Avanzando hacia extensión total
    ESTADO_ESPERA_FIN,       // Pausado completamente extendido
    ESTADO_RETROCESO_MITAD,  // Retrocediendo hacia la mitad
    ESTADO_ESPERA_RETRO,     // Pausado en la mitad (retroceso)
    ESTADO_RETROCESO_TOTAL,  // Retrocediendo a posición retraída
    ESTADO_FIN_CICLO,        // Ciclo completo
    ESTADO_EMERGENCIA        // STOP pulsado
} estado_t;

/* ─────────────── TAG DE LOG ─────────────── */
static const char *TAG = "NEUMATICA";

/* ─────────────── HANDLE DEL DAC ─────────────── */
static dac_oneshot_handle_t dac_handle;

/* ═══════════════════════════════════════════════
   FUNCIONES DE BAJO NIVEL
═══════════════════════════════════════════════ */

/**
 * @brief Escribe un valor en el DAC (0–255)
 */
static void dac_escribir(uint8_t valor)
{
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(dac_handle, valor));
    ESP_LOGI(TAG, "DAC → %d (%.1f%%)", valor, (valor / 255.0f) * 100.0f);
}

/**
 * @brief Envía un pulso al relé de avance (bobina A)
 *        La válvula 5/2 biestable retiene el estado.
 */
static void activar_avance(void)
{
    ESP_LOGI(TAG, "RELÉ AVANCE: ON");
    gpio_set_level(PIN_RELAY_AVANCE, 1);
    vTaskDelay(pdMS_TO_TICKS(TIEMPO_PULSO_RELE_MS));
    gpio_set_level(PIN_RELAY_AVANCE, 0);
    ESP_LOGI(TAG, "RELÉ AVANCE: OFF (biestable activo)");
}

/**
 * @brief Envía un pulso al relé de retroceso (bobina B)
 */
static void activar_retroceso(void)
{
    ESP_LOGI(TAG, "RELÉ RETROCESO: ON");
    gpio_set_level(PIN_RELAY_RETROCESO, 1);
    vTaskDelay(pdMS_TO_TICKS(TIEMPO_PULSO_RELE_MS));
    gpio_set_level(PIN_RELAY_RETROCESO, 0);
    ESP_LOGI(TAG, "RELÉ RETROCESO: OFF (biestable activo)");
}

/**
 * @brief Apaga ambos relés (seguridad)
 */
static void apagar_reles(void)
{
    gpio_set_level(PIN_RELAY_AVANCE, 0);
    gpio_set_level(PIN_RELAY_RETROCESO, 0);
}

/**
 * @brief Lee el estado de un sensor (devuelve 1 si activo)
 */
static int leer_sensor(gpio_num_t pin)
{
    return gpio_get_level(pin);
}

/**
 * @brief Espera a que un sensor se active, con timeout y verificación de STOP.
 * @return 1 si sensor activo, 0 si timeout o STOP pulsado
 */
static int esperar_sensor(gpio_num_t pin_sensor)
{
    uint32_t inicio = xTaskGetTickCount();
    uint32_t limite = pdMS_TO_TICKS(TIEMPO_SENSOR_TIMEOUT_MS);

    while (!gpio_get_level(pin_sensor)) {
        // Verificar STOP
        if (gpio_get_level(PIN_BTN_STOP)) {
            ESP_LOGW(TAG, "STOP pulsado durante espera de sensor");
            return 0;
        }
        // Verificar timeout
        if ((xTaskGetTickCount() - inicio) >= limite) {
            ESP_LOGE(TAG, "Timeout esperando sensor en GPIO%d", pin_sensor);
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return 1;
}

/* ═══════════════════════════════════════════════
   INICIALIZACIÓN DE PERIFÉRICOS
═══════════════════════════════════════════════ */

static void init_gpio(void)
{
    /* Salidas: relés */
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << PIN_RELAY_AVANCE) | (1ULL << PIN_RELAY_RETROCESO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));
    apagar_reles();

    /* Entradas: sensores (GPIO34/35/36 solo input, sin pull interno) */
    gpio_config_t sen_cfg = {
        .pin_bit_mask = (1ULL << PIN_SENSOR_RETRAIDO)  |
                        (1ULL << PIN_SENSOR_MITAD)      |
                        (1ULL << PIN_SENSOR_EXTENDIDO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&sen_cfg));

    /* Entradas: botones con pull-up interno */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_START) | (1ULL << PIN_BTN_STOP),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));

    ESP_LOGI(TAG, "GPIO inicializado");
}

static void init_dac(void)
{
    dac_oneshot_config_t dac_cfg = {
        .chan_id = PIN_DAC
    };
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_cfg, &dac_handle));
    dac_escribir(DAC_VAL_CERO); // Iniciar en 0V
    ESP_LOGI(TAG, "DAC inicializado");
}

/* ═══════════════════════════════════════════════
   TAREA PRINCIPAL — MÁQUINA DE ESTADOS
═══════════════════════════════════════════════ */

static void tarea_secuencia(void *pvParameters)
{
    estado_t estado_actual = ESTADO_REPOSO;
    estado_t estado_anterior = -1;

    ESP_LOGI(TAG, "Máquina de estados iniciada");

    while (1) {

        /* ── Verificación global de STOP (excepto en REPOSO y EMERGENCIA) ── */
        if (estado_actual != ESTADO_REPOSO &&
            estado_actual != ESTADO_EMERGENCIA &&
            gpio_get_level(PIN_BTN_STOP)) {
            ESP_LOGW(TAG, "⛔ STOP detectado → EMERGENCIA");
            estado_actual = ESTADO_EMERGENCIA;
        }

        /* ── Log de cambio de estado ── */
        if (estado_actual != estado_anterior) {
            estado_anterior = estado_actual;
            ESP_LOGI(TAG, "════ ESTADO: %d ════", estado_actual);
        }

        /* ── Switch: Máquina de estados ── */
        switch (estado_actual) {

            /* ──────────────────────────────────────────
               REPOSO: Esperando pulsación de START
            ────────────────────────────────────────── */
            case ESTADO_REPOSO:
                dac_escribir(DAC_VAL_CERO);
                apagar_reles();

                if (gpio_get_level(PIN_BTN_START)) {
                    ESP_LOGI(TAG, "▶ START pulsado");
                    vTaskDelay(pdMS_TO_TICKS(50)); // Debounce
                    estado_actual = ESTADO_RETRAIDO;
                }
                break;

            /* ──────────────────────────────────────────
               RETRAIDO: Confirmar posición inicial
            ────────────────────────────────────────── */
            case ESTADO_RETRAIDO:
                dac_escribir(DAC_VAL_CERO);

                if (leer_sensor(PIN_SENSOR_RETRAIDO)) {
                    ESP_LOGI(TAG, "✔ Cilindro retraído confirmado");
                    vTaskDelay(pdMS_TO_TICKS(200));
                    estado_actual = ESTADO_AVANCE_MITAD;
                } else {
                    /* Si no está retraído, mandarlo a retraer */
                    ESP_LOGW(TAG, "Cilindro no está retraído, retrocediendo...");
                    activar_retroceso();
                    if (!esperar_sensor(PIN_SENSOR_RETRAIDO)) {
                        estado_actual = ESTADO_EMERGENCIA;
                    }
                    /* La próxima iteración lo confirmará */
                }
                break;

            /* ──────────────────────────────────────────
               AVANCE_MITAD: Activar válvula y avanzar al 50%
            ────────────────────────────────────────── */
            case ESTADO_AVANCE_MITAD:
                ESP_LOGI(TAG, "→ Avanzando a posición media...");
                dac_escribir(DAC_VAL_MITAD);   // 50% señal proporcional
                activar_avance();               // Pulso bobina A

                if (!esperar_sensor(PIN_SENSOR_MITAD)) {
                    estado_actual = ESTADO_EMERGENCIA;
                    break;
                }
                ESP_LOGI(TAG, "✔ Posición media alcanzada");
                estado_actual = ESTADO_ESPERA_MITAD;
                break;

            /* ──────────────────────────────────────────
               ESPERA_MITAD: Pausa en posición media
            ────────────────────────────────────────── */
            case ESTADO_ESPERA_MITAD:
                ESP_LOGI(TAG, "⏸ Esperando en posición media (%d ms)...",
                         TIEMPO_ESPERA_MITAD_MS);
                vTaskDelay(pdMS_TO_TICKS(TIEMPO_ESPERA_MITAD_MS));
                estado_actual = ESTADO_AVANCE_TOTAL;
                break;

            /* ──────────────────────────────────────────
               AVANCE_TOTAL: Extender completamente al 100%
            ────────────────────────────────────────── */
            case ESTADO_AVANCE_TOTAL:
                ESP_LOGI(TAG, "→→ Avanzando a extensión total...");
                dac_escribir(DAC_VAL_MAXIMO);  // 100% señal proporcional
                /* La válvula biestable ya tiene bobina A activa,
                   solo cambiamos el caudal con el DAC proporcional */

                if (!esperar_sensor(PIN_SENSOR_EXTENDIDO)) {
                    estado_actual = ESTADO_EMERGENCIA;
                    break;
                }
                ESP_LOGI(TAG, "✔ Extensión total alcanzada");
                estado_actual = ESTADO_ESPERA_FIN;
                break;

            /* ──────────────────────────────────────────
               ESPERA_FIN: Pausa en extensión total
            ────────────────────────────────────────── */
            case ESTADO_ESPERA_FIN:
                ESP_LOGI(TAG, "⏸ Esperando extendido (%d ms)...",
                         TIEMPO_ESPERA_FIN_MS);
                vTaskDelay(pdMS_TO_TICKS(TIEMPO_ESPERA_FIN_MS));
                estado_actual = ESTADO_RETROCESO_MITAD;
                break;

            /* ──────────────────────────────────────────
               RETROCESO_MITAD: Retroceder hacia la mitad
            ────────────────────────────────────────── */
            case ESTADO_RETROCESO_MITAD:
                ESP_LOGI(TAG, "← Retrocediendo a posición media...");
                dac_escribir(DAC_VAL_MITAD);   // 50% señal proporcional
                activar_retroceso();            // Pulso bobina B

                if (!esperar_sensor(PIN_SENSOR_MITAD)) {
                    estado_actual = ESTADO_EMERGENCIA;
                    break;
                }
                ESP_LOGI(TAG, "✔ Posición media alcanzada (retroceso)");
                estado_actual = ESTADO_ESPERA_RETRO;
                break;

            /* ──────────────────────────────────────────
               ESPERA_RETRO: Pausa en posición media (retroceso)
            ────────────────────────────────────────── */
            case ESTADO_ESPERA_RETRO:
                ESP_LOGI(TAG, "⏸ Esperando en posición media retroceso (%d ms)...",
                         TIEMPO_ESPERA_RETRO_MS);
                vTaskDelay(pdMS_TO_TICKS(TIEMPO_ESPERA_RETRO_MS));
                estado_actual = ESTADO_RETROCESO_TOTAL;
                break;

            /* ──────────────────────────────────────────
               RETROCESO_TOTAL: Regresar completamente
            ────────────────────────────────────────── */
            case ESTADO_RETROCESO_TOTAL:
                ESP_LOGI(TAG, "←← Retrocediendo a posición retraída...");
                dac_escribir(DAC_VAL_CERO);    // 0% señal proporcional

                if (!esperar_sensor(PIN_SENSOR_RETRAIDO)) {
                    estado_actual = ESTADO_EMERGENCIA;
                    break;
                }
                ESP_LOGI(TAG, "✔ Cilindro retraído");
                estado_actual = ESTADO_FIN_CICLO;
                break;

            /* ──────────────────────────────────────────
               FIN_CICLO: Ciclo completo, volver a REPOSO
            ────────────────────────────────────────── */
            case ESTADO_FIN_CICLO:
                ESP_LOGI(TAG, "✅ Ciclo completo. Volviendo a REPOSO...");
                dac_escribir(DAC_VAL_CERO);
                apagar_reles();
                vTaskDelay(pdMS_TO_TICKS(500));
                estado_actual = ESTADO_REPOSO;
                break;

            /* ──────────────────────────────────────────
               EMERGENCIA: STOP pulsado o fallo de sensor
            ────────────────────────────────────────── */
            case ESTADO_EMERGENCIA:
                dac_escribir(DAC_VAL_CERO);
                apagar_reles();
                ESP_LOGE(TAG, "🚨 EMERGENCIA — Sistema detenido");
                ESP_LOGE(TAG, "   Suelte STOP y pulse START para reiniciar");

                /* Esperar a que se suelte STOP y luego presione START */
                while (gpio_get_level(PIN_BTN_STOP)) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                vTaskDelay(pdMS_TO_TICKS(200)); // Debounce

                while (!gpio_get_level(PIN_BTN_START)) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                ESP_LOGI(TAG, "Reiniciando desde REPOSO...");
                vTaskDelay(pdMS_TO_TICKS(200));
                estado_actual = ESTADO_REPOSO;
                break;

            /* ──────────────────────────────────────────
               DEFAULT: Estado desconocido → Emergencia
            ────────────────────────────────────────── */
            default:
                ESP_LOGE(TAG, "Estado desconocido: %d → EMERGENCIA", estado_actual);
                estado_actual = ESTADO_EMERGENCIA;
                break;
        }

        vTaskDelay(pdMS_TO_TICKS(10)); // Pequeña pausa para WDT
    }
}

/* ═══════════════════════════════════════════════
   ENTRY POINT
═══════════════════════════════════════════════ */

void app_main(void)
{
    init_gpio();
    init_dac();

    xTaskCreate(
        tarea_secuencia,    // Función de la tarea
        "tarea_neumatica",  // Nombre
        4096,               // Stack (bytes)
        NULL,               // Parámetros
        5,                  // Prioridad
        NULL                // Handle (no requerido)
    );
}