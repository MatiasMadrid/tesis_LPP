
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
#include "nvs.h"
#include "mqtt_client.h"
#include "esp_random.h"
#include "wifi_portal.h"
#include "calibracion.h"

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
// Los tópicos se arman con el nombre de la cama cargado en el portal de
// configuración (ej. "cama01"), que tiene que ser igual al nombre de la
// cama en el plano del software de la PC (receptor_mqtt.py):
//     <cama>/vector_datos   ESP32 -> PC : respuesta calibrada de cada sensor, en
//                           gramos (-1 = sin calibrar, -2 = saturado)
//     <cama>/vector_medido  ESP32 -> PC : lo que mide cada sensor, sin offset y
//                           sin calibrar, en décimas de cuenta ADC
//                           (promedio del último segundo; 99999 = saturado)
//     <cama>/offset         PC -> ESP32 : "true" = leer offset (tarar)
//                           ESP32 -> PC : "false" = terminó la lectura
//     <cama>/calibrar       PC -> ESP32 : órdenes de calibración
//     <cama>/calibracion    ESP32 -> PC : respuestas (ver "CALIBRACIÓN")
// La ESP32 se suscribe a vector_datos, offset y calibrar al conectarse.
#define SUFIJO_DATOS   "/vector_datos"
#define SUFIJO_MEDIDO  "/vector_medido"
#define SUFIJO_OFFSET  "/offset"
#define SUFIJO_CAL     "/calibrar"
#define SUFIJO_CAL_RESP "/calibracion"
#define LARGO_TOPICO   64

static char nombre_cama[33];
static char topic_datos[LARGO_TOPICO];
static char topic_medido[LARGO_TOPICO];
static char topic_offset[LARGO_TOPICO];
static char topic_cal[LARGO_TOPICO];
static char topic_cal_resp[LARGO_TOPICO];

 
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
// Lo mismo para vector_medido: hasta 6 caracteres ("-40950") + 1 coma
#define PAYLOAD_MEDIDO_MAX  (NUM_SENSORES * 7 + 1)

// Valores especiales de los vectores que se envían
#define TX_PESO_MAX       9999      // tope en gramos (entra en 4 dígitos)
#define TX_SIN_CALIBRAR   (-1)
#define TX_SATURADO       (-2)
#define TX_MEDIDO_SATURADO  99999
 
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

// Último barrido ya procesado (offset restado y calibrado: gramos, o
// TX_SIN_CALIBRAR / TX_SATURADO). Se escribe y se lee con el spinlock
// tomado, para que la tarea MQTT nunca envíe una mezcla de dos barridos.
static int16_t valores_procesados[NUM_SENSORES];

// Acumulado de lo medido (sin offset, sin calibrar) desde el último envío de
// vector_medido. También protegido por lock_valores.
static int32_t medido_suma[NUM_SENSORES];
static bool    medido_saturado[NUM_SENSORES];
static int     medido_barridos = 0;
#define MEDIDO_BARRIDOS_MAX  100        // ~3 s: si no se envía, se descarta
static portMUX_TYPE lock_valores = portMUX_INITIALIZER_UNLOCKED;

// Offset por sensor (cuentas ADC, un barrido sin peso). Lo escribe
// Adquisición al recibir la orden y lo lee Procesamiento. Arranca en 0
// (sin offset) hasta que se lea por primera vez.
static uint16_t offset_sensores[NUM_SENSORES];
static portMUX_TYPE lock_offset = portMUX_INITIALIZER_UNLOCKED;

// La pone en true el handler MQTT al recibir "true" en topic_offset;
// la tarea de adquisición la atiende y la vuelve a false al terminar.
static volatile bool solicitud_offset = false;

// true cuando ya se taró al menos una vez desde que arrancó la placa. Sin
// tara no se calibra: a, b y c quedarían con el offset sumado.
static volatile bool offset_leido = false;

//====================================================================
// CALIBRACIÓN (la matemática está en calibracion.c)
//====================================================================
// Matriz de calibración: una fila por sensor con los tres valores de
// calibración (a, b, c, más los parámetros que salen de ellos) y el valor
// actual medido (x). Procesamiento transforma x en la respuesta calibrada.
//
// Órdenes que manda la interfaz en <cama>/calibrar:
//     "leer"                        pedir la calibración guardada
//     "sensor,<fila>,<col>,<a>,<b>,<c>"  calibrar un sensor
// Respuestas en <cama>/calibracion:
//     a "leer":   "tara,<0|1>"  (1 = la placa ya se taró)
//                 "sensor,<fila>,<col>,<a>,<b>,<c>,<modo>" por cada calibrado
//                 "fin"
//     a "sensor": "sensor,..." (igual que arriba: aceptado y guardado), o
//                 "error,<fila>,<col>,<motivo>"
//                  motivo: sensor | sin_tara | no_creciente | memoria
// a, b y c van en décimas de cuenta ADC, sin offset. <modo>: log | respaldo
typedef struct {
    cal_sensor_t cal;       // a, b, c y parámetros
    double x;               // valor actual medido, sin offset (cuentas ADC)
} fila_cal_t;

// Se carga de NVS en app_main antes de crear las tareas; después solo la
// toca Task_Procesamiento (no necesita lock).
static fila_cal_t matriz_cal[NUM_SENSORES];

typedef struct {
    bool leer;              // true = "leer"; false = "sensor,..."
    int fila, col;
    int a, b, c;            // décimas de cuenta
} cal_orden_t;

// Órdenes pendientes: las encola el handler MQTT, las atiende Procesamiento
static QueueHandle_t cola_cal = NULL;

#define CAL_NVS_ESPACIO  "calib"

//====================================================================
// FUNCIONES MQTT
//====================================================================
// Compara un buffer MQTT (no terminado en '\0') con un texto
static bool mqtt_igual(const char *buf, int len, const char *texto) {
    return len == (int)strlen(texto) && strncmp(buf, texto, len) == 0;
}

// Interpreta una orden de calibración y la deja para Task_Procesamiento
static void cal_encolar_orden(const char *data, int len) {
    char texto[48];
    if (len <= 0 || len >= (int)sizeof(texto)) {
        ESP_LOGW(TAG, "Orden de calibración inválida (%d bytes)", len);
        return;
    }
    memcpy(texto, data, len);
    texto[len] = '\0';

    cal_orden_t orden = {0};
    if (strcmp(texto, "leer") == 0) {
        orden.leer = true;
    } else if (sscanf(texto, "sensor,%d,%d,%d,%d,%d", &orden.fila, &orden.col,
                      &orden.a, &orden.b, &orden.c) != 5) {
        ESP_LOGW(TAG, "Orden de calibración desconocida: '%s'", texto);
        return;
    }
    if (xQueueSend(cola_cal, &orden, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de calibración llena: se descarta '%s'", texto);
    }
}

static void mqtt_procesar_mensaje(esp_mqtt_event_handle_t event) {
    if (mqtt_igual(event->topic, event->topic_len, topic_offset)) {
        if (mqtt_igual(event->data, event->data_len, "true")) {
            if (!solicitud_offset) {
                ESP_LOGI(TAG, "Orden recibida: iniciar lectura del offset");
                solicitud_offset = true;
            }
        }
        // "false" lo publica la propia ESP32 al terminar (eco): se ignora
    } else if (mqtt_igual(event->topic, event->topic_len, topic_cal)) {
        cal_encolar_orden(event->data, event->data_len);
    }
    // topic_datos: la ESP32 está suscripta pero recibe sus propios datos (eco): se ignoran
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "Conectado al Broker MQTT");
            // Suscribirse en cada (re)conexión
            esp_mqtt_client_subscribe(mqtt_client, topic_datos, 0);
            esp_mqtt_client_subscribe(mqtt_client, topic_offset, 1);
            esp_mqtt_client_subscribe(mqtt_client, topic_cal, 1);
            ESP_LOGI(TAG, "Suscripta a '%s', '%s' y '%s'", topic_datos, topic_offset, topic_cal);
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

    if (!wifi_portal_nombre_cama(nombre_cama, sizeof(nombre_cama))) {
        // No debería pasar: wifi_portal_conectar() no vuelve sin cama cargada
        ESP_LOGE(TAG, "No hay nombre de cama configurado");
        return;
    }
    snprintf(topic_datos, sizeof(topic_datos), "%s" SUFIJO_DATOS, nombre_cama);
    snprintf(topic_offset, sizeof(topic_offset), "%s" SUFIJO_OFFSET, nombre_cama);
    snprintf(topic_medido, sizeof(topic_medido), "%s" SUFIJO_MEDIDO, nombre_cama);
    snprintf(topic_cal, sizeof(topic_cal), "%s" SUFIJO_CAL, nombre_cama);
    snprintf(topic_cal_resp, sizeof(topic_cal_resp), "%s" SUFIJO_CAL_RESP, nombre_cama);
    ESP_LOGI(TAG, "Cama: \"%s\"  Tópicos: '%s' y '%s'", nombre_cama, topic_datos, topic_offset);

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
// topic_offset para avisarle a la interfaz.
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

    offset_leido = true;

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
        esp_mqtt_client_publish(mqtt_client, topic_offset, "false", 0, 1, 0);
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

// Cada sensor se guarda en NVS con su propia clave, por fila y columna
// ("f00c07"): siguen valiendo si se agranda la matriz.
static void cal_clave(int s, char clave[16]) {
    snprintf(clave, 16, "f%02dc%02d", s / NUM_COLS, s % NUM_COLS);
}

static void cal_cargar(void) {
    int calibrados = 0;
    nvs_handle_t h;
    memset(matriz_cal, 0, sizeof(matriz_cal));      // modo = CAL_INVALIDO
    if (nvs_open(CAL_NVS_ESPACIO, NVS_READONLY, &h) == ESP_OK) {
        for (int s = 0; s < NUM_SENSORES; s++) {
            char clave[16];
            cal_sensor_t guardado;
            size_t largo = sizeof(guardado);
            cal_clave(s, clave);
            if (nvs_get_blob(h, clave, &guardado, &largo) == ESP_OK &&
                largo == sizeof(guardado)) {
                matriz_cal[s].cal = guardado;
                calibrados++;
            }
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Calibración: %d de %d sensores calibrados", calibrados, NUM_SENSORES);
}

static esp_err_t cal_guardar(int s, const cal_sensor_t *cal) {
    char clave[16];
    nvs_handle_t h;
    cal_clave(s, clave);
    esp_err_t err = nvs_open(CAL_NVS_ESPACIO, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, clave, cal, sizeof(*cal));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static void cal_responder(const char *texto) {
    ESP_LOGI(TAG, "Calibración: %s", texto);
    if (mqtt_connected) {
        esp_mqtt_client_publish(mqtt_client, topic_cal_resp, texto, 0, 1, 0);
    }
}

static void cal_responder_sensor(int s) {
    const cal_sensor_t *cal = &matriz_cal[s].cal;
    char texto[64];
    snprintf(texto, sizeof(texto), "sensor,%d,%d,%d,%d,%d,%s", s / NUM_COLS, s % NUM_COLS,
             (int)(cal->a * 10.0 + 0.5), (int)(cal->b * 10.0 + 0.5), (int)(cal->c * 10.0 + 0.5),
             cal->modo == CAL_RESPALDO ? "respaldo" : "log");
    cal_responder(texto);
}

static void cal_atender_orden(const cal_orden_t *o) {
    if (o->leer) {
        cal_responder(offset_leido ? "tara,1" : "tara,0");
        for (int s = 0; s < NUM_SENSORES; s++) {
            if (matriz_cal[s].cal.modo != CAL_INVALIDO) {
                cal_responder_sensor(s);
            }
        }
        cal_responder("fin");
        return;
    }

    int s = o->fila * NUM_COLS + o->col;
    cal_sensor_t nueva = { .a = o->a / 10.0, .b = o->b / 10.0, .c = o->c / 10.0 };
    const char *motivo = NULL;
    if (o->fila < 0 || o->fila >= NUM_FILAS || o->col < 0 || o->col >= NUM_COLS) {
        motivo = "sensor";
    } else if (!offset_leido) {
        motivo = "sin_tara";
    } else if (!calibrar(&nueva)) {
        motivo = "no_creciente";
    } else {
        esp_err_t err = cal_guardar(s, &nueva);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo guardar la calibración: %s", esp_err_to_name(err));
            motivo = "memoria";
        }
    }

    if (motivo != NULL) {       // el sensor conserva la calibración que tenía
        char texto[64];
        snprintf(texto, sizeof(texto), "error,%d,%d,%s", o->fila, o->col, motivo);
        cal_responder(texto);
        return;
    }
    matriz_cal[s].cal = nueva;
    cal_responder_sensor(s);
}

void Task_Procesamiento(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Procesamiento iniciada.");
    uint16_t barrido[NUM_SENSORES];
    uint16_t offset[NUM_SENSORES];
    int16_t procesado[NUM_SENSORES];
    cal_orden_t orden;

    while (1) {
        // Espera el próximo barrido de Adquisición
        if (xQueueReceive(cola_barridos, barrido, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        portENTER_CRITICAL(&lock_offset);
        memcpy(offset, offset_sensores, sizeof(offset));
        portEXIT_CRITICAL(&lock_offset);

        while (xQueueReceive(cola_cal, &orden, 0) == pdTRUE) {
            cal_atender_orden(&orden);
        }

        for (int i = 0; i < NUM_SENSORES; i++) {
            // 1) Restar el offset. La saturación se mira en la lectura cruda:
            //    después de la resta ya no se llega al máximo del ADC.
            bool saturado = barrido[i] >= CAL_ADC_MAX;
            matriz_cal[i].x = saturado ? CAL_ADC_MAX
                                       : (double)barrido[i] - (double)offset[i];

            // 2) Transformar con los tres valores del sensor -> gramos
            peso_estado_t estado;
            double m = peso(&matriz_cal[i].cal, matriz_cal[i].x, &estado);
            if (estado == PESO_SIN_CALIBRAR) {
                procesado[i] = TX_SIN_CALIBRAR;
            } else if (estado == PESO_SATURADO) {
                procesado[i] = TX_SATURADO;
            } else {
                procesado[i] = (m > TX_PESO_MAX) ? TX_PESO_MAX : (int16_t)(m + 0.5);
            }
        }

        // Dejar el resultado para Task_MQTT
        portENTER_CRITICAL(&lock_valores);
        memcpy(valores_procesados, procesado, sizeof(valores_procesados));
        if (medido_barridos >= MEDIDO_BARRIDOS_MAX) {   // sin conexión nadie lo consume
            memset(medido_suma, 0, sizeof(medido_suma));
            memset(medido_saturado, 0, sizeof(medido_saturado));
            medido_barridos = 0;
        }
        for (int i = 0; i < NUM_SENSORES; i++) {
            medido_suma[i] += (int32_t)barrido[i] - (int32_t)offset[i];
            medido_saturado[i] |= barrido[i] >= 4095;
        }
        medido_barridos++;
        portEXIT_CRITICAL(&lock_valores);
    }
}
 
void Task_MQTT(void *pvParameters) {
    char payload_buffer[PAYLOAD_MAX];
    char payload_medido[PAYLOAD_MEDIDO_MAX];
    int16_t copia[NUM_SENSORES];
    int32_t suma[NUM_SENSORES];
    bool saturado[NUM_SENSORES];
    int barridos;
 
    while (1) {
        if (mqtt_connected) {
            // Copia del último barrido procesado (calibrado), y de lo medido
            // desde el envío anterior (se vuelve a acumular desde cero)
            portENTER_CRITICAL(&lock_valores);
            memcpy(copia, valores_procesados, sizeof(copia));
            memcpy(suma, medido_suma, sizeof(suma));
            memcpy(saturado, medido_saturado, sizeof(saturado));
            barridos = medido_barridos;
            memset(medido_suma, 0, sizeof(medido_suma));
            memset(medido_saturado, 0, sizeof(medido_saturado));
            medido_barridos = 0;
            portEXIT_CRITICAL(&lock_valores);
            if (barridos == 0) {            // todavía no hay datos nuevos
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
 
            // Arma "v0,v1,...,v31" con un bucle: sirve para cualquier tamaño de matriz
            int n = 0;
            for (int i = 0; i < NUM_SENSORES && n < (int)sizeof(payload_buffer); i++) {
                n += snprintf(payload_buffer + n, sizeof(payload_buffer) - n,
                              (i == 0) ? "%d" : ",%d", (int)copia[i]);
            }
 
            if (n >= (int)sizeof(payload_buffer)) {
                ESP_LOGE(TAG, "payload_buffer chico: el mensaje se truncaría, no se envía");
            } else {
                esp_mqtt_client_publish(mqtt_client, topic_datos, payload_buffer, n, 0, 0);
                ESP_LOGI(TAG, "TX MQTT (%d bytes): [%s]", n, payload_buffer);
            }

            // Lo mismo con el promedio de lo medido, en décimas de cuenta
            n = 0;
            for (int i = 0; i < NUM_SENSORES && n < (int)sizeof(payload_medido); i++) {
                int valor = saturado[i] ? TX_MEDIDO_SATURADO : (int)(suma[i] * 10 / barridos);
                n += snprintf(payload_medido + n, sizeof(payload_medido) - n,
                              (i == 0) ? "%d" : ",%d", valor);
            }
            if (n < (int)sizeof(payload_medido)) {
                esp_mqtt_client_publish(mqtt_client, topic_medido, payload_medido, n, 0, 0);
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
 
    int fallas = calibracion_probar();
    if (fallas > 0) {
        ESP_LOGE(TAG, "Pruebas de calibración: %d FALLAS", fallas);
    } else {
        ESP_LOGI(TAG, "Pruebas de calibración: OK");
    }
    cal_cargar();

    ESP_LOGI(TAG, "Tick rate: %d Hz", configTICK_RATE_HZ);
    configure_mux_gpios();

    // Bloquea hasta tener Wi-Fi y broker configurados: usa la configuración
    // guardada o abre el portal. Nada de lo que sigue arranca sin conexión.
    wifi_portal_conectar();

    // Antes de conectar al broker: el handler MQTT ya puede recibir órdenes
    cola_cal = xQueueCreate(4, sizeof(cal_orden_t));
    if (cola_cal == NULL) {
        ESP_LOGE(TAG, "No se pudo crear la cola de calibración");
        return;
    }

    mqtt_app_start();
 
    cola_barridos = xQueueCreate(1, sizeof(uint16_t) * NUM_SENSORES);
    if (cola_barridos == NULL) {
        ESP_LOGE(TAG, "No se pudo crear la cola de barridos");
        return;
    }

    xTaskCreate(Task_Adquisicion, "Task_Adq", 4096, NULL, 5, NULL);
    xTaskCreate(Task_Procesamiento, "Task_Proc", 6144, NULL, 5, NULL);
    xTaskCreate(Task_MQTT, "Task_MQTT", 4096, NULL, 4, NULL);
}