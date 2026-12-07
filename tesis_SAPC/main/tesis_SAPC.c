
/* TESIS */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "esp_random.h"
#include "wifi_portal.h"

static const char *TAG = "tesis";

//====================================================================
// MODO SIMULACIÓN
//====================================================================
// 1 = no se leen los sensores: se usa patron_sim + offset_sim (+ ruido)
// 0 = lectura real del ADC (comportamiento original)
#define SIMULAR_SENSORES   0

// Amplitud del ruido simulado en cuentas ADC (±). 0 = sin ruido.
#define RUIDO_SIM          40
 
//====================================================================
// CONFIGURACIÓN MQTT
// (la red Wi-Fi y la IP/puerto del broker ya no van acá: se cargan desde
//  el portal de configuración y quedan guardadas en NVS, ver wifi_portal.c)
//====================================================================
// Los tópicos los define la interfaz (receptor_mqtt.py); la ESP32 se
// suscribe a ambos al conectarse y publica los datos en TOPIC_DATOS.
#define TOPIC_DATOS    "cama01/vector_datos"
#define TOPIC_OFFSET   "cama01/offset"

 
//====================================================================
// MATRIZ
//====================================================================
#define NUM_FILAS      4
#define NUM_COLS       8
#define NUM_SENSORES   (NUM_FILAS * NUM_COLS)      // 32
 
// Peor caso del mensaje: cada valor ocupa hasta 4 dígitos ("4095") + 1 coma
// -> 32 * 5 = 160 caracteres (la última coma no está, pero deja lugar al '\0').
// Para 12x8 (96 sensores) serían 480: el tamaño se ajusta solo.
#define PAYLOAD_MAX    (NUM_SENSORES * 5 + 1)
 
static esp_mqtt_client_handle_t mqtt_client = NULL;
static volatile bool mqtt_connected = false;
 
//====================================================================
// CONFIGURACIÓN DE PINES DE LA ESP
//====================================================================
// Mux 1 (S0, S1, S2, S3): selecciona la FILA (0 a 3)
const gpio_num_t MUXFIL_PINS[4] = {GPIO_NUM_17, GPIO_NUM_16, GPIO_NUM_15, GPIO_NUM_7};
 
// Mux 2 (S0, S1, S2, S3): selecciona la COLUMNA (0 a 7)
const gpio_num_t MUXCOL_PINS[4] = {GPIO_NUM_11, GPIO_NUM_10, GPIO_NUM_9, GPIO_NUM_18};
 
// Pin ADC en ESP32-S3: GPIO4 corresponde a ADC1, Canal 3
#define ADC_UNIT    ADC_UNIT_1
#define ADC_CHANNEL ADC_CHANNEL_3
 
adc_oneshot_unit_handle_t adc1_handle;
 
//====================================================================
// VARIABLES COMPARTIDAS ENTRE TAREAS
//====================================================================
// Flujo de datos:
//   Task_Adquisicion --(cola_barridos)--> Task_Procesamiento
//       --(valores_procesados)--> Task_MQTT
//
// Cola de 1 elemento: Adquisición sobrescribe siempre con el barrido más
// reciente y Procesamiento se despierta cuando hay uno nuevo.
static QueueHandle_t cola_barridos = NULL;

// Último barrido ya procesado (offset restado, 0 a 4095). Se escribe y se
// lee con el spinlock tomado, para que la tarea MQTT nunca envíe una
// mezcla de dos barridos distintos.
static uint16_t valores_procesados[NUM_SENSORES];
static portMUX_TYPE lock_valores = portMUX_INITIALIZER_UNLOCKED;

// Offset por sensor (cuentas ADC, un barrido sin peso). Lo escribe
// Adquisición al recibir la orden y lo lee Procesamiento. Arranca en 0
// (sin offset) hasta que se lea por primera vez.
static uint16_t offset_sensores[NUM_SENSORES];
static portMUX_TYPE lock_offset = portMUX_INITIALIZER_UNLOCKED;

// La pone en true el handler MQTT al recibir "true" en TOPIC_OFFSET;
// la tarea de adquisición la atiende y la vuelve a false al terminar.
static volatile bool solicitud_offset = false;

//====================================================================
// FUNCIONES MQTT
//====================================================================
// Compara un buffer MQTT (no terminado en '\0') con un texto
static bool mqtt_igual(const char *buf, int len, const char *texto) {
    return len == (int)strlen(texto) && strncmp(buf, texto, len) == 0;
}

static void mqtt_procesar_mensaje(esp_mqtt_event_handle_t event) {
    if (mqtt_igual(event->topic, event->topic_len, TOPIC_OFFSET)) {
        if (mqtt_igual(event->data, event->data_len, "true")) {
            if (!solicitud_offset) {
                ESP_LOGI(TAG, "Orden recibida: iniciar lectura del offset");
                solicitud_offset = true;
            }
        }
        // "false" lo publica la propia ESP32 al terminar (eco): se ignora
    }
    // TOPIC_DATOS: la ESP32 está suscripta pero recibe sus propios datos (eco): se ignoran
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "Conectado al Broker MQTT");
            // Suscribirse en cada (re)conexión
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_DATOS, 0);
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_OFFSET, 1);
            ESP_LOGI(TAG, "Suscripta a '%s' y '%s'", TOPIC_DATOS, TOPIC_OFFSET);
            mqtt_connected = true;
            break;
        case MQTT_EVENT_DATA:
            mqtt_procesar_mensaje(event);
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "Desconectado del Broker MQTT");
            mqtt_connected = false;
            break;
        default:
            break;
    }
}
 
static void mqtt_app_start(void) {
    char broker_uri[96];
    if (!wifi_portal_broker_uri(broker_uri, sizeof(broker_uri))) {
        // No debería pasar: wifi_portal_conectar() no vuelve sin broker cargado
        ESP_LOGE(TAG, "No hay broker MQTT configurado");
        return;
    }
    ESP_LOGI(TAG, "Broker MQTT: %s", broker_uri);

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = broker_uri,   // el cliente copia el texto
    };
    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
}
 
//====================================================================
// FUNCIONES AUXILIARES (MUX Y ADC)
//====================================================================
static void configure_mux_gpios(void) {
    ESP_LOGI(TAG, "Configurando pines de los Multiplexores y adc1...");
    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(MUXFIL_PINS[i]);
        gpio_set_direction(MUXFIL_PINS[i], GPIO_MODE_OUTPUT);
 
        gpio_reset_pin(MUXCOL_PINS[i]);
        gpio_set_direction(MUXCOL_PINS[i], GPIO_MODE_OUTPUT);
    }
 
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));
 
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL, &config));
}
 
#if SIMULAR_SENSORES
//--------------------------------------------------------------------
// Patrón simulado (cuentas ADC 0-4095). Reproduce el mapa dibujado:
//   - C0 y C7 sin presión (0)
//   - anillo exterior (C1-C6, F0-F3) presión baja  -> ~0.5 V (azul)
//   - centro (C2-C5, F1-F2) presión alta           -> ~2.5 V (amarillo)
// Conversión usada: V = cuentas * 3.3 / 4095  ->  0.5 V ≈ 620, 2.5 V ≈ 3100
// Editá esta tabla para probar otras formas de apoyo.
//--------------------------------------------------------------------
#define SIM_BAJO   620
#define SIM_ALTO   3100

static const uint16_t patron_sim[NUM_FILAS][NUM_COLS] = {
    /*        C0  C1        C2        C3        C4        C5        C6        C7 */
    /* F0 */ { 0, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, 0 },
    /* F1 */ { 0, SIM_BAJO, SIM_ALTO, SIM_ALTO, SIM_ALTO, SIM_ALTO, SIM_BAJO, 0 },
    /* F2 */ { 0, SIM_BAJO, SIM_ALTO, SIM_ALTO, SIM_ALTO, SIM_ALTO, SIM_BAJO, 0 },
    /* F3 */ { 0, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, SIM_BAJO, 0 },
};

//--------------------------------------------------------------------
// Offset simulado (cuentas ADC): lo que mide cada sensor SIN peso.
// Se suma a patron_sim. Valores distintos por celda para que se note
// la resta en Procesamiento. Editá esta tabla para probar otros casos.
//--------------------------------------------------------------------
static const uint16_t offset_sim[NUM_FILAS][NUM_COLS] = {
    /*        C0   C1   C2   C3   C4   C5   C6   C7 */
    /* F0 */ { 120, 180, 150, 210, 130, 170, 140, 190 },
    /* F1 */ { 160, 110, 200, 140, 220, 120, 180, 150 },
    /* F2 */ { 140, 190, 130, 170, 150, 210, 110, 160 },
    /* F3 */ { 200, 150, 170, 120, 180, 140, 190, 130 },
};

// true mientras se lee el offset: el sensor simulado devuelve solo
// offset_sim (equivale a la cama sin peso). Solo la usa Task_Adquisicion.
static bool sim_sin_peso = false;

// Devuelve el valor simulado de una celda: patron_sim + offset_sim
// (+ ruido aleatorio ±RUIDO_SIM). Con sim_sin_peso se quita patron_sim.
static int leer_sensor_simulado(uint8_t fila, uint8_t col) {
    int base = offset_sim[fila][col];
    if (!sim_sin_peso) {
        base += patron_sim[fila][col];
    }
    if (RUIDO_SIM == 0) {
        return base;
    }
    int ruido = (int)(esp_random() % (2 * RUIDO_SIM + 1)) - RUIDO_SIM;
    ruido = 0;
    int valor = base + ruido;
    if (valor < 0)    valor = 0;
    if (valor > 4095) valor = 4095;
    return valor;
}
#endif

static void set_mux_channel(int mux_id, uint8_t channel) {
    const gpio_num_t *pins = (mux_id == 1) ? MUXFIL_PINS : MUXCOL_PINS;
    for (int i = 0; i < 4; i++) {
        int bit_value = (channel >> i) & 0x01;
        gpio_set_level(pins[i], bit_value);
    }
}
 
//====================================================================
// TAREAS FREERTOS
//====================================================================
// Recorre la matriz completa y deja los 32 valores crudos en 'barrido'
static void barrer_matriz(uint16_t barrido[NUM_SENSORES]) {
    int adc_raw = 0;
    int indice_lineal = 0;

    // Bucle exterior: MUX 1 -> filas Y0 a Y3
    for (uint8_t ch_fila = 0; ch_fila < NUM_FILAS; ch_fila++) {
        set_mux_channel(1, ch_fila);

        // Bucle interior: MUX 2 -> columnas Y0 a Y7
        for (uint8_t ch_col = 0; ch_col < NUM_COLS; ch_col++) {
            set_mux_channel(2, ch_col);

            // Pausa de 1 ms para estabilización antes de medir (32 sensores x 1 ms = 32 ms por matriz)
            vTaskDelay(pdMS_TO_TICKS(1));

#if SIMULAR_SENSORES
            // Valor simulado (no hace falta tener la manta conectada)
            adc_raw = leer_sensor_simulado(ch_fila, ch_col);
#else
            // Lectura directa sin promedio
            ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL, &adc_raw));
#endif
            barrido[indice_lineal] = (uint16_t)adc_raw;
            indice_lineal++;
        }
    }
}

// Lectura del offset: un solo barrido de la cama sin peso, guardado en
// offset_sensores. En simulación se quita patron_sim durante el barrido,
// así solo se mide offset_sim. Al terminar publica "false" en
// TOPIC_OFFSET para avisarle a la interfaz.
static void leer_offset(void) {
    uint16_t offset[NUM_SENSORES];

    ESP_LOGI(TAG, "Leyendo offset...");
#if SIMULAR_SENSORES
    sim_sin_peso = true;
#endif
    barrer_matriz(offset);
#if SIMULAR_SENSORES
    sim_sin_peso = false;
#endif

    portENTER_CRITICAL(&lock_offset);
    memcpy(offset_sensores, offset, sizeof(offset_sensores));
    portEXIT_CRITICAL(&lock_offset);

    ESP_LOGI(TAG, "Offset leído:");
    for (int f = 0; f < NUM_FILAS; f++) {
        ESP_LOGI(TAG, "  F%d: %4u %4u %4u %4u %4u %4u %4u %4u", f,
                 offset[f * NUM_COLS + 0], offset[f * NUM_COLS + 1],
                 offset[f * NUM_COLS + 2], offset[f * NUM_COLS + 3],
                 offset[f * NUM_COLS + 4], offset[f * NUM_COLS + 5],
                 offset[f * NUM_COLS + 6], offset[f * NUM_COLS + 7]);
    }

    solicitud_offset = false;
    if (mqtt_connected) {
        esp_mqtt_client_publish(mqtt_client, TOPIC_OFFSET, "false", 0, 1, 0);
    }
}

void Task_Adquisicion(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Adquisición iniciada.");
#if SIMULAR_SENSORES
    ESP_LOGW(TAG, "MODO SIMULACIÓN ACTIVO: no se lee el ADC");
#endif
    uint16_t barrido[NUM_SENSORES];   // barrido en curso (local)

    while (1) {
        // Orden de la interfaz: leer offset antes de seguir adquiriendo
        if (solicitud_offset) {
            leer_offset();
        }

        barrer_matriz(barrido);

        // Entregar el barrido completo a Procesamiento (pisa el anterior
        // si todavía no lo había tomado)
        xQueueOverwrite(cola_barridos, barrido);
    }
}

void Task_Procesamiento(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Procesamiento iniciada.");
    uint16_t barrido[NUM_SENSORES];
    uint16_t offset[NUM_SENSORES];
    uint16_t procesado[NUM_SENSORES];

    while (1) {
        // Espera el próximo barrido de Adquisición
        if (xQueueReceive(cola_barridos, barrido, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        portENTER_CRITICAL(&lock_offset);
        memcpy(offset, offset_sensores, sizeof(offset));
        portEXIT_CRITICAL(&lock_offset);

        // Restar el offset de cada sensor. Si la lectura queda por debajo
        // del offset (ruido), se recorta a 0: no hay presión negativa.
        for (int i = 0; i < NUM_SENSORES; i++) {
            int valor = (int)barrido[i] - (int)offset[i];
            procesado[i] = (valor > 0) ? (uint16_t)valor : 0;
        }

        // Dejar el resultado para Task_MQTT
        portENTER_CRITICAL(&lock_valores);
        memcpy(valores_procesados, procesado, sizeof(valores_procesados));
        portEXIT_CRITICAL(&lock_valores);
    }
}
 
void Task_MQTT(void *pvParameters) {
    char payload_buffer[PAYLOAD_MAX];
    uint16_t copia[NUM_SENSORES];
 
    while (1) {
        if (mqtt_connected) {
            // Copia del último barrido procesado (offset ya restado)
            portENTER_CRITICAL(&lock_valores);
            memcpy(copia, valores_procesados, sizeof(copia));
            portEXIT_CRITICAL(&lock_valores);
 
            // Arma "v0,v1,...,v31" con un bucle: sirve para cualquier tamaño de matriz
            int n = 0;
            for (int i = 0; i < NUM_SENSORES && n < (int)sizeof(payload_buffer); i++) {
                n += snprintf(payload_buffer + n, sizeof(payload_buffer) - n,
                              (i == 0) ? "%u" : ",%u", (unsigned)copia[i]);
            }
 
            if (n >= (int)sizeof(payload_buffer)) {
                ESP_LOGE(TAG, "payload_buffer chico: el mensaje se truncaría, no se envía");
            } else {
                esp_mqtt_client_publish(mqtt_client, TOPIC_DATOS, payload_buffer, n, 0, 0);
                ESP_LOGI(TAG, "TX MQTT (%d bytes): [%s]", n, payload_buffer);
            }
        }
        // Envío cada 1 segundo (1000 ms)
        vTaskDelay(pdMS_TO_TICKS(1000)); //CAMBIAR POR 10000 para 10 seg.
        //vTaskDelay(pdMS_TO_TICKS(3000)); //CADA 32 SEG, CAMBIAR DEPSUES
    }
}
 
void app_main(void) {
    // Inicializar NVS para Wi-Fi
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
 
    ESP_LOGI(TAG, "Tick rate: %d Hz", configTICK_RATE_HZ);
    configure_mux_gpios();

    // Bloquea hasta tener Wi-Fi y broker configurados: usa la configuración
    // guardada o abre el portal. Nada de lo que sigue arranca sin conexión.
    wifi_portal_conectar();

    mqtt_app_start();
 
    cola_barridos = xQueueCreate(1, sizeof(uint16_t) * NUM_SENSORES);
    if (cola_barridos == NULL) {
        ESP_LOGE(TAG, "No se pudo crear la cola de barridos");
        return;
    }

    xTaskCreate(Task_Adquisicion, "Task_Adq", 4096, NULL, 5, NULL);
    xTaskCreate(Task_Procesamiento, "Task_Proc", 4096, NULL, 5, NULL);
    xTaskCreate(Task_MQTT, "Task_MQTT", 4096, NULL, 4, NULL);
}