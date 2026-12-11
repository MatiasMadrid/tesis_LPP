
/* TESIS */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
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
#include "wifi_portal.h"
#include "calibracion.h"
#include "algoritmo.h"
#include "posicion.h"
#include "riesgo.h"
#include "leds.h"

static const char *TAG = "tesis";

//====================================================================
// CONFIGURACIÓN MQTT
// (la red Wi-Fi y la IP/puerto del broker ya no van acá: se cargan desde
//  el portal de configuración y quedan guardadas en NVS, ver wifi_portal.c)
//====================================================================
// Los tópicos se arman con el nombre de la cama cargado en el portal de
// configuración (ej. "cama01"), que tiene que ser igual al nombre de la
// cama en el plano del software de la PC (receptor_mqtt.py):
//     <cama>/vector_datos   ESP32 -> PC : respuesta calibrada de cada sensor, en
//                           gramos, filtrada con un promedio móvil; cada
//                           ENVIO_DATOS_S (-1 = sin calibrar, -2 = saturado).
//                           Con el menú de calibración abierto: cada 1 s y
//                           sin filtrar
//     <cama>/vector_medido  ESP32 -> PC : lo que mide cada sensor, sin offset y
//                           sin calibrar, en décimas de cuenta ADC
//                           (promedio del último segundo; 99999 = saturado).
//                           Va cada 1 s: lo usa el menú de calibración
//     <cama>/vector_presion ESP32 -> PC : cada 10 s, salida del algoritmo de
//                           riesgo: presión filtrada de cada sensor en mmHg,
//                           con un decimal (-1 = sin calibrar)
//     <cama>/vector_nivel   ESP32 -> PC : junto con el anterior, nivel de
//                           riesgo de cada sensor, 0 a 4 (-1 = sin calibrar)
//     <cama>/posicion       ESP32 -> PC : cada 10 s, posición del paciente:
//                           "<informada>,<lectura>,<picos>,<ancha>,<pareja>"
//                           informada (confirmada) y lectura (este mapa):
//                           boca_arriba | de_lado | sin_paciente | indefinida
//                           los otros tres: chequeos de este mapa (0 o 1)
//     <cama>/paciente       ESP32 -> PC : cada 10 s, si hay un paciente en la cama:
//                           SI | NO. Con NO no se aplican los umbrales y no se
//                           mandan vector_presion ni vector_nivel. No se manda
//                           si no se sabe (calibrando o sin calibrar)
//     <cama>/offset         PC -> ESP32 : "true" = leer offset (tarar)
//                           ESP32 -> PC : "false" = terminó la lectura
//     <cama>/calibrar       PC -> ESP32 : órdenes de calibración
//     <cama>/calibracion    ESP32 -> PC : respuestas (ver "CALIBRACIÓN")
// La ESP32 se suscribe a vector_datos, offset y calibrar al conectarse.
#define SUFIJO_DATOS   "/vector_datos"
#define SUFIJO_MEDIDO  "/vector_medido"
#define SUFIJO_PRESION "/vector_presion"
#define SUFIJO_NIVEL   "/vector_nivel"
#define SUFIJO_POSICION "/posicion"
#define SUFIJO_PACIENTE "/paciente"
#define SUFIJO_OFFSET  "/offset"
#define SUFIJO_CAL     "/calibrar"
#define SUFIJO_CAL_RESP "/calibracion"
#define LARGO_TOPICO   64

static char nombre_cama[33];
static char topic_datos[LARGO_TOPICO];
static char topic_medido[LARGO_TOPICO];
static char topic_presion[LARGO_TOPICO];
static char topic_nivel[LARGO_TOPICO];
static char topic_posicion[LARGO_TOPICO];
static char topic_paciente[LARGO_TOPICO];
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
// Y para vector_presion ("353.1") y vector_nivel ("-1")
#define PAYLOAD_PRESION_MAX (NUM_SENSORES * 6 + 1)
#define PAYLOAD_NIVEL_MAX   (NUM_SENSORES * 3 + 1)

_Static_assert(ALG_FILAS == NUM_FILAS && ALG_COLS == NUM_COLS,
               "algoritmo.h y tesis_SAPC.c tienen distinto tamaño de matriz");

// Valores especiales de los vectores que se envían
#define TX_PESO_MAX       9999      // tope en gramos (entra en 4 dígitos)
#define TX_SIN_CALIBRAR   (-1)
#define TX_SATURADO       (-2)
#define TX_MEDIDO_SATURADO  99999

//====================================================================
// TARA, FILTRO Y ENVÍO
//====================================================================
// Un barrido de la matriz tarda 1 ms por sensor (ver barrer_matriz)
#define BARRIDO_MS      NUM_SENSORES

// Tara: tiempo durante el que se promedian barridos para obtener el offset
#define TARA_MS         4000

// Promedio móvil a la salida de la calibración: ventana y cantidad de
// barridos que entran en ella (~156)
#define FILTRO_MS       5000
#define FILTRO_VENTANA  (FILTRO_MS / BARRIDO_MS)

// Cada cuánto se envía vector_datos, en segundos
#define ENVIO_DATOS_S   5
 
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
//   Task_Procesamiento --(cola_cuadros)--> Task_Algoritmo
//       --(cola_riesgo)--> Task_MQTT
//   Task_Algoritmo --(cola_mapa)--> Task_Posicion
//       --(cola_posicion)--> Task_MQTT
//
// Cola de 1 elemento: Adquisición sobrescribe siempre con el barrido más
// reciente y Procesamiento se despierta cuando hay uno nuevo.
static QueueHandle_t cola_barridos = NULL;

// También de 1 elemento: el último vector para el algoritmo (alg_cuadro_t,
// promedio de BARRIDOS_POR_CUADRO barridos) y su último resultado.
static QueueHandle_t cola_cuadros = NULL;
static QueueHandle_t cola_riesgo = NULL;
#define BARRIDOS_POR_CUADRO  10

// También de 1 elemento: el último mapa para detectar la posición
// (float[NUM_SENSORES], mmHg) y la posición detectada.
static QueueHandle_t cola_mapa = NULL;
static QueueHandle_t cola_posicion = NULL;

// También de 1 elemento: si hay paciente (presencia_t), de Task_Algoritmo a Task_MQTT
static QueueHandle_t cola_presencia = NULL;

typedef struct {
    posicion_t informada;       // la confirmada
    pos_lectura_t lectura;      // la del último mapa
} msg_posicion_t;

// Criticidad para la barra LED: la escribe Task_Algoritmo y la lee Task_Leds
static volatile riesgo_nivel_t barra_nivel = RIESGO_NINGUNO;
static volatile int barra_encendidos = 0;

// Salida de Procesamiento: offset restado, calibrado y filtrado (gramos, o
// TX_SIN_CALIBRAR / TX_SATURADO). Se escribe y se lee con el spinlock
// tomado, para que la tarea MQTT nunca envíe una mezcla de dos barridos.
static int16_t valores_procesados[NUM_SENSORES];

// true cuando la ventana del filtro ya se llenó (desde el arranque o desde
// la última tara). Hasta entonces no se envía vector_datos.
static bool filtro_listo = false;

// Acumulado de lo medido (sin offset, sin calibrar, en décimas de cuenta)
// desde el último envío de vector_medido. También protegido por lock_valores.
static int32_t medido_suma[NUM_SENSORES];
static bool    medido_saturado[NUM_SENSORES];
static int     medido_barridos = 0;
#define MEDIDO_BARRIDOS_MAX  100        // ~3 s: si no se envía, se descarta
static portMUX_TYPE lock_valores = portMUX_INITIALIZER_UNLOCKED;

// Offset por sensor, en décimas de cuenta ADC (promedio de varios barridos
// sin peso), y desvío estándar de esas mismas lecturas, en cuentas, que el
// algoritmo usa como piso de ruido. Los escribe Adquisición al recibir la
// orden y los leen Procesamiento y Algoritmo. Arrancan en 0 hasta la primera
// tara. num_tara cambia con cada tara: les avisa que descarten lo que
// acumularon con el offset anterior.
static int32_t  offset_sensores[NUM_SENSORES];
static float    sigma_sensores[NUM_SENSORES];
static uint32_t num_tara = 0;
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
//     "modo,1"                      el menú de calibración está abierto (lo
//                                   repite cada 10 s mientras siga abierto)
//     "modo,0"                      se cerró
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

// Modo calibración: vector_datos sale cada 1 s y sin filtrar. Si la interfaz
// se corta sin avisar ("modo,0"), se vuelve solo al modo normal.
#define CAL_MODO_MS      30000
static volatile bool cal_modo_activo = false;
static volatile TickType_t cal_modo_tick = 0;   // último "modo,1"

static bool cal_en_curso(void) {
    return cal_modo_activo &&
           xTaskGetTickCount() - cal_modo_tick < pdMS_TO_TICKS(CAL_MODO_MS);
}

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

    if (strcmp(texto, "modo,1") == 0) {
        cal_modo_tick = xTaskGetTickCount();
        cal_modo_activo = true;
        return;
    }
    if (strcmp(texto, "modo,0") == 0) {
        cal_modo_activo = false;
        return;
    }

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
    snprintf(topic_presion, sizeof(topic_presion), "%s" SUFIJO_PRESION, nombre_cama);
    snprintf(topic_nivel, sizeof(topic_nivel), "%s" SUFIJO_NIVEL, nombre_cama);
    snprintf(topic_posicion, sizeof(topic_posicion), "%s" SUFIJO_POSICION, nombre_cama);
    snprintf(topic_paciente, sizeof(topic_paciente), "%s" SUFIJO_PACIENTE, nombre_cama);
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

            // Lectura directa sin promedio
            ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL, &adc_raw));
            barrido[indice_lineal] = (uint16_t)adc_raw;
            indice_lineal++;
        }
    }
}

// Lectura del offset: promedio y desvío estándar de todos los barridos de la
// cama sin peso que entran en TARA_MS, guardados en offset_sensores y
// sigma_sensores. Al terminar publica "false" en topic_offset para avisarle
// a la interfaz.
static void leer_offset(void) {
    uint16_t barrido[NUM_SENSORES];
    uint32_t suma[NUM_SENSORES] = {0};
    uint64_t suma_cuad[NUM_SENSORES] = {0};
    int32_t offset[NUM_SENSORES];       // décimas de cuenta
    float sigma[NUM_SENSORES];          // cuentas
    uint32_t barridos = 0;

    ESP_LOGI(TAG, "Leyendo offset (%d ms)...", TARA_MS);
    TickType_t inicio = xTaskGetTickCount();
    do {
        barrer_matriz(barrido);
        for (int i = 0; i < NUM_SENSORES; i++) {
            suma[i] += barrido[i];
            suma_cuad[i] += (uint32_t)barrido[i] * barrido[i];
        }
        barridos++;
    } while (xTaskGetTickCount() - inicio < pdMS_TO_TICKS(TARA_MS));
    for (int i = 0; i < NUM_SENSORES; i++) {
        double media = (double)suma[i] / barridos;
        double var = (double)suma_cuad[i] / barridos - media * media;
        offset[i] = (int32_t)(media * 10.0 + 0.5);
        sigma[i] = (var > 0.0) ? (float)sqrt(var) : 0.0f;
    }

    portENTER_CRITICAL(&lock_offset);
    memcpy(offset_sensores, offset, sizeof(offset_sensores));
    memcpy(sigma_sensores, sigma, sizeof(sigma_sensores));
    num_tara++;
    portEXIT_CRITICAL(&lock_offset);

    offset_leido = true;

    ESP_LOGI(TAG, "Offset leído en cuentas (promedio de %d barridos):", (int)barridos);
    for (int f = 0; f < NUM_FILAS; f++) {
        char linea[NUM_COLS * 8 + 1];
        int n = 0;
        for (int c = 0; c < NUM_COLS && n < (int)sizeof(linea); c++) {
            n += snprintf(linea + n, sizeof(linea) - n, " %6.1f",
                          offset[f * NUM_COLS + c] / 10.0);
        }
        ESP_LOGI(TAG, "  F%d:%s", f, linea);
    }

    solicitud_offset = false;
    if (mqtt_connected) {
        esp_mqtt_client_publish(mqtt_client, topic_offset, "false", 0, 1, 0);
    }
}

void Task_Adquisicion(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Adquisición iniciada.");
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
    memset(matriz_cal, 0, sizeof(matriz_cal));      // modo = CAL_INVALIDO
    nvs_handle_t h;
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

//--------------------------------------------------------------------
// Filtro: promedio móvil de los últimos FILTRO_VENTANA pesos de cada sensor.
// Solo lo usa Task_Procesamiento (no necesita lock).
//--------------------------------------------------------------------
static int16_t filtro_muestras[FILTRO_VENTANA][NUM_SENSORES];
static int     filtro_pos = 0;                  // fila que toca pisar
static int32_t filtro_suma[NUM_SENSORES];       // suma de las no saturadas
static int     filtro_n[NUM_SENSORES];          // muestras en la ventana
static int     filtro_saturadas[NUM_SENSORES];  // cuántas de ellas saturaron

static void filtro_reiniciar(int s) {
    filtro_suma[s] = 0;
    filtro_n[s] = 0;
    filtro_saturadas[s] = 0;
}

// Agrega un valor (gramos o código TX_*) y devuelve el promedio del sensor s.
// Si al menos la mitad de la ventana está saturada devuelve TX_SATURADO; si
// son menos, se promedian las demás. El que llama avanza filtro_pos.
static int16_t filtrar(int s, int16_t valor) {
    if (valor == TX_SIN_CALIBRAR) {
        filtro_reiniciar(s);
        return valor;
    }
    int16_t *celda = &filtro_muestras[filtro_pos][s];
    if (filtro_n[s] < FILTRO_VENTANA) {
        filtro_n[s]++;
    } else if (*celda == TX_SATURADO) {         // sale la muestra más vieja
        filtro_saturadas[s]--;
    } else {
        filtro_suma[s] -= *celda;
    }
    *celda = valor;
    if (valor == TX_SATURADO) {
        filtro_saturadas[s]++;
    } else {
        filtro_suma[s] += valor;
    }

    if (2 * filtro_saturadas[s] >= filtro_n[s]) {
        return TX_SATURADO;
    }
    int validas = filtro_n[s] - filtro_saturadas[s];
    return (int16_t)((filtro_suma[s] + validas / 2) / validas);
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
    filtro_reiniciar(s);        // no mezclar con pesos de la calibración anterior
    cal_responder_sensor(s);
}

void Task_Procesamiento(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Procesamiento iniciada.");
    uint16_t barrido[NUM_SENSORES];
    int32_t offset[NUM_SENSORES];       // décimas de cuenta
    int16_t procesado[NUM_SENSORES];
    cal_orden_t orden;
    uint32_t tara, tara_vista = 0;
    int barridos_filtrados = 0;         // desde el arranque o la última tara

    // Acumulado para el próximo vector del algoritmo
    static alg_cuadro_t cuadro;                 // static: no entra en la pila
    float suma_x[NUM_SENSORES] = {0};
    uint8_t n_saturado[NUM_SENSORES] = {0};
    int n_barridos = 0;

    while (1) {
        // Espera el próximo barrido de Adquisición
        if (xQueueReceive(cola_barridos, barrido, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        portENTER_CRITICAL(&lock_offset);
        memcpy(offset, offset_sensores, sizeof(offset));
        tara = num_tara;
        portEXIT_CRITICAL(&lock_offset);

        bool tara_nueva = (tara != tara_vista);
        if (tara_nueva) {
            tara_vista = tara;
            barridos_filtrados = 0;
            for (int i = 0; i < NUM_SENSORES; i++) {
                filtro_reiniciar(i);
            }
            memset(suma_x, 0, sizeof(suma_x));
            memset(n_saturado, 0, sizeof(n_saturado));
            n_barridos = 0;
        }

        while (xQueueReceive(cola_cal, &orden, 0) == pdTRUE) {
            cal_atender_orden(&orden);
        }

        bool calibrando = cal_en_curso();
        for (int i = 0; i < NUM_SENSORES; i++) {
            // 1) Restar el offset. La saturación se mira en la lectura cruda:
            //    después de la resta ya no se llega al máximo del ADC.
            bool saturado = barrido[i] >= CAL_ADC_MAX;
            matriz_cal[i].x = saturado ? CAL_ADC_MAX
                                       : (double)barrido[i] - offset[i] / 10.0;
            suma_x[i] += (float)matriz_cal[i].x;
            n_saturado[i] += saturado;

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

            // 3) Promedio móvil de los pesos sucesivos. Calibrando se
            //    sigue llenando la ventana, pero se entrega sin filtrar.
            int16_t filtrado = filtrar(i, procesado[i]);
            if (!calibrando) {
                procesado[i] = filtrado;
            }
        }
        filtro_pos = (filtro_pos + 1) % FILTRO_VENTANA;
        if (barridos_filtrados < FILTRO_VENTANA) {
            barridos_filtrados++;
        }

        // Dejar el resultado para Task_MQTT
        portENTER_CRITICAL(&lock_valores);
        memcpy(valores_procesados, procesado, sizeof(valores_procesados));
        filtro_listo = (barridos_filtrados >= FILTRO_VENTANA);
        // Sin conexión nadie lo consume; con tara nueva lo acumulado no sirve
        if (tara_nueva || medido_barridos >= MEDIDO_BARRIDOS_MAX) {
            memset(medido_suma, 0, sizeof(medido_suma));
            memset(medido_saturado, 0, sizeof(medido_saturado));
            medido_barridos = 0;
        }
        for (int i = 0; i < NUM_SENSORES; i++) {
            medido_suma[i] += (int32_t)barrido[i] * 10 - offset[i];
            medido_saturado[i] |= barrido[i] >= 4095;
        }
        medido_barridos++;
        portEXIT_CRITICAL(&lock_valores);

        // Vector promediado para Task_Algoritmo
        if (++n_barridos >= BARRIDOS_POR_CUADRO) {
            for (int i = 0; i < NUM_SENSORES; i++) {
                peso_estado_t estado;
                cuadro.x[i] = suma_x[i] / n_barridos;
                double m = peso(&matriz_cal[i].cal, cuadro.x[i], &estado);
                if (estado != PESO_SIN_CALIBRAR &&
                    (estado == PESO_SATURADO || 2 * n_saturado[i] >= n_barridos ||
                     m > ALG_PESO_MAX_G)) {
                    m = ALG_PESO_MAX_G;         // presión muy alta: no se puede perder
                }
                cuadro.gramos[i] = (float)m;    // NAN si está sin calibrar
            }
            xQueueOverwrite(cola_cuadros, &cuadro);
            memset(suma_x, 0, sizeof(suma_x));
            memset(n_saturado, 0, sizeof(n_saturado));
            n_barridos = 0;
        }
    }
}
 
#define RIESGO_DT_MAX_S  25.0f      // T_SIN_ALGORITMO de receptor_mqtt.py

// Algoritmo de detección de riesgo, etapas E1 a E5 (la matemática está en
// algoritmo.c). Junta los vectores de Procesamiento durante 10 s, calcula la
// presión y el nivel de cada sensor y los deja para Task_MQTT. Sin paciente en
// la cama solo calcula la presión, que es lo que dice si hay alguien o no.
void Task_Algoritmo(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Algoritmo iniciada.");
    static alg_cuadro_t cuadros[ALG_MAX_CUADROS];       // 10 kB: no entran en la pila
    static alg_resultado_t resultado;
    static riesgo_t riesgo;
    pres_estado_t estado_presencia = {0};
    TickType_t tick_riesgo = 0;         // resultado anterior (0 = todavía ninguno)
    float sigma[NUM_SENSORES];
    const TickType_t ventana = pdMS_TO_TICKS(ALG_VENTANA_MS);

    while (1) {
        TickType_t inicio = xTaskGetTickCount();
        portENTER_CRITICAL(&lock_offset);
        uint32_t tara = num_tara;
        portEXIT_CRITICAL(&lock_offset);
        int n = 0;
        while (n < ALG_MAX_CUADROS) {
            TickType_t pasado = xTaskGetTickCount() - inicio;
            if (pasado >= ventana) {
                break;
            }
            if (xQueueReceive(cola_cuadros, &cuadros[n], ventana - pasado) != pdTRUE) {
                break;
            }
            n++;
            vTaskDelay(pdMS_TO_TICKS(ALG_PASO_MS));
        }
        if (n == 0) {
            ESP_LOGW(TAG, "Algoritmo: no llegaron datos en la ventana");
            continue;
        }

        portENTER_CRITICAL(&lock_offset);
        memcpy(sigma, sigma_sensores, sizeof(sigma));
        bool hubo_tara = (tara != num_tara);
        portEXIT_CRITICAL(&lock_offset);
        if (hubo_tara) {        // la ventana mezcla dos offsets distintos
            continue;
        }

        algoritmo_presion(cuadros, n, sigma, &resultado);
        xQueueOverwrite(cola_mapa, resultado.mapa);

        bool calibrando = cal_en_curso();   // se miden las pesas, no al paciente
        presencia_t presencia = presencia_confirmar(&estado_presencia,
            calibrando ? PRES_DESCONOCIDA : presencia_detectar(resultado.mapa));
        if (presencia == PRES_DESCONOCIDA) {
            xQueueReset(cola_presencia);
        } else {
            xQueueOverwrite(cola_presencia, &presencia);
        }

        if (presencia == PRES_NO) {
            // Cama vacía: sin umbrales. Con presión 0 los tiempos acumulados se
            // reinician recién tras RIESGO_T_ALIVIO_S, como cualquier alivio.
            memset(resultado.presion, 0, sizeof(resultado.presion));
            memset(resultado.nivel, 0, sizeof(resultado.nivel));
            xQueueReset(cola_riesgo);
        } else {
            algoritmo_umbrales(&resultado);
            xQueueOverwrite(cola_riesgo, &resultado);
        }

        // Tiempo bajo presión, para la barra LED. Si faltaron resultados, del
        // corte solo se cuentan RIESGO_DT_MAX_S segundos (igual que la PC).
        TickType_t ahora = xTaskGetTickCount();
        float dt = (tick_riesgo == 0) ? 0.0f : (ahora - tick_riesgo) / (float)configTICK_RATE_HZ;
        tick_riesgo = ahora;
        if (!calibrando) {
            riesgo_actualizar(&riesgo, resultado.presion, fminf(dt, RIESGO_DT_MAX_S));
            barra_encendidos = riesgo_leds(&riesgo, LED_BARRA_N);
            barra_nivel = riesgo.nivel;
        }

        int en_riesgo = 0;
        for (int i = 0; i < NUM_SENSORES; i++) {
            en_riesgo += resultado.nivel[i] >= 2;
            if (resultado.piso_alto[i]) {
                ESP_LOGW(TAG, "Sensor (%d,%d): el piso de ruido supera los 15 mmHg, revisarlo",
                         i / NUM_COLS, i % NUM_COLS);
            }
        }
        if (presencia == PRES_NO) {
            ESP_LOGI(TAG, "Algoritmo: sin paciente, en pausa");
        } else {
            ESP_LOGI(TAG, "Algoritmo: %d vectores, %d sensores sobre el cierre capilar", n, en_riesgo);
        }
    }
}

static const char *nombre_posicion(posicion_t p) {
    switch (p) {
        case POS_SIN_PACIENTE: return "sin_paciente";
        case POS_BOCA_ARRIBA:  return "boca_arriba";
        case POS_DE_LADO:      return "de_lado";
        default:               return "indefinida";
    }
}

// Detección de posición (la matemática está en posicion.c): con cada mapa que
// deja Task_Algoritmo (uno cada 10 s) decide si el paciente está boca arriba
// o de lado, y deja el resultado para Task_MQTT.
void Task_Posicion(void *pvParameters) {
    ESP_LOGI(TAG, "Tarea de Posición iniciada.");
    float mapa[NUM_SENSORES];
    pos_estado_t estado = {0};

    while (1) {
        if (xQueueReceive(cola_mapa, mapa, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        msg_posicion_t msg;
        msg.lectura = posicion_detectar(mapa);
        msg.informada = posicion_confirmar(&estado, msg.lectura.posicion);
        xQueueOverwrite(cola_posicion, &msg);
        ESP_LOGI(TAG, "Posición: %s (lectura: %s; picos %d, ancha %d, pareja %d)",
                 nombre_posicion(msg.informada), nombre_posicion(msg.lectura.posicion),
                 msg.lectura.dos_picos, msg.lectura.mas_ancha, msg.lectura.pareja);
    }
}

static void publicar_posicion(const msg_posicion_t *m) {
    char texto[48];
    int n = snprintf(texto, sizeof(texto), "%s,%s,%d,%d,%d", nombre_posicion(m->informada),
                     nombre_posicion(m->lectura.posicion), m->lectura.dos_picos,
                     m->lectura.mas_ancha, m->lectura.pareja);
    esp_mqtt_client_publish(mqtt_client, topic_posicion, texto, n, 0, 0);
}

// Publica el último resultado del algoritmo: presiones y niveles
static void publicar_riesgo(const alg_resultado_t *r) {
    char presion[PAYLOAD_PRESION_MAX];
    char nivel[PAYLOAD_NIVEL_MAX];
    int np = 0, nn = 0;
    for (int i = 0; i < NUM_SENSORES; i++) {
        const char *coma = (i == 0) ? "" : ",";
        if (r->nivel[i] == ALG_SIN_CALIBRAR) {
            np += snprintf(presion + np, sizeof(presion) - np, "%s-1", coma);
        } else {
            int dec = (int)(r->presion[i] * 10.0f + 0.5f);      // décimas de mmHg
            np += snprintf(presion + np, sizeof(presion) - np, "%s%d.%d", coma, dec / 10, dec % 10);
        }
        nn += snprintf(nivel + nn, sizeof(nivel) - nn, "%s%d", coma, r->nivel[i]);
    }
    esp_mqtt_client_publish(mqtt_client, topic_presion, presion, np, 0, 0);
    esp_mqtt_client_publish(mqtt_client, topic_nivel, nivel, nn, 0, 0);
    ESP_LOGI(TAG, "TX MQTT niveles: [%s]", nivel);
}

void Task_MQTT(void *pvParameters) {
    static alg_resultado_t riesgo;
    char payload_buffer[PAYLOAD_MAX];
    char payload_medido[PAYLOAD_MEDIDO_MAX];
    int16_t copia[NUM_SENSORES];
    int32_t suma[NUM_SENSORES];
    bool saturado[NUM_SENSORES];
    int barridos;
    bool listo;
    int segundos = ENVIO_DATOS_S;       // desde el último envío de vector_datos
 
    while (1) {
        if (mqtt_connected) {
            // Copia de la salida del filtro (calibrada), y de lo medido
            // desde el envío anterior (se vuelve a acumular desde cero)
            portENTER_CRITICAL(&lock_valores);
            memcpy(copia, valores_procesados, sizeof(copia));
            memcpy(suma, medido_suma, sizeof(suma));
            memcpy(saturado, medido_saturado, sizeof(saturado));
            barridos = medido_barridos;
            listo = filtro_listo;
            memset(medido_suma, 0, sizeof(medido_suma));
            memset(medido_saturado, 0, sizeof(medido_saturado));
            medido_barridos = 0;
            portEXIT_CRITICAL(&lock_valores);
            if (barridos == 0) {            // todavía no hay datos nuevos
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
 
            int n;
            if (cal_en_curso() || (listo && segundos >= ENVIO_DATOS_S)) {
                segundos = 0;
                // Arma "v0,v1,...,v31" con un bucle: sirve para cualquier tamaño de matriz
                n = 0;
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
            }

            // Lo mismo con el promedio de lo medido, en décimas de cuenta
            n = 0;
            for (int i = 0; i < NUM_SENSORES && n < (int)sizeof(payload_medido); i++) {
                int valor = saturado[i] ? TX_MEDIDO_SATURADO : (int)(suma[i] / barridos);
                n += snprintf(payload_medido + n, sizeof(payload_medido) - n,
                              (i == 0) ? "%d" : ",%d", valor);
            }
            if (n < (int)sizeof(payload_medido)) {
                esp_mqtt_client_publish(mqtt_client, topic_medido, payload_medido, n, 0, 0);
            }

            // Y el resultado del algoritmo, cuando hay uno nuevo (cada 10 s)
            if (xQueueReceive(cola_riesgo, &riesgo, 0) == pdTRUE) {
                publicar_riesgo(&riesgo);
            }
            msg_posicion_t posicion;
            if (xQueueReceive(cola_posicion, &posicion, 0) == pdTRUE) {
                publicar_posicion(&posicion);
            }
            presencia_t presencia;
            if (xQueueReceive(cola_presencia, &presencia, 0) == pdTRUE) {
                esp_mqtt_client_publish(mqtt_client, topic_paciente,
                                        presencia == PRES_SI ? "SI" : "NO", 0, 0, 0);
            }
        }
        // vector_medido cada 1 s; vector_datos cada ENVIO_DATOS_S
        // (también cada 1 s mientras se calibra)
        vTaskDelay(pdMS_TO_TICKS(1000));
        segundos++;
    }
}
 
// LEDs del módulo. Corre desde el arranque, también durante el portal de
// configuración, y no depende de que haya conexión.
//   LED RGB: rojo = encendido, azul intermitente = conectando (Wi-Fi, portal o
//            broker), verde = conectado
//   Barra:   se llena con el tiempo bajo presión del sensor más comprometido.
//            Verde = normal, amarilla = alerta, toda roja intermitente = hay
//            que cambiar de posición al paciente, apagada = sin presión.
//            Al encender, toda blanca unos segundos (prueba)
#define LEDS_PASO_MS       500      // medio período del parpadeo
#define LEDS_ENCENDIDO_MS  3000     // al encender: LED en rojo y prueba de la barra

static void Task_Leds(void *pvParameters) {
    bool prendido = false;
    while (1) {
        prendido = !prendido;

        // mqtt_connected va primero: antes de conectar no se puede consultar el Wi-Fi
        bool conectado = mqtt_connected && wifi_portal_conectado();
        if (xTaskGetTickCount() < pdMS_TO_TICKS(LEDS_ENCENDIDO_MS)) {
            leds_rgb(true, false, false);
        } else if (conectado) {
            leds_rgb(false, true, false);
        } else {
            leds_rgb(false, false, prendido);
        }

        // Prueba al encender: toda la barra en blanco. Si no se ve, revisar el cableado
        if (xTaskGetTickCount() < pdMS_TO_TICKS(LEDS_ENCENDIDO_MS)) {
            leds_barra(LED_BARRA_N, 255, 255, 255);
            vTaskDelay(pdMS_TO_TICKS(LEDS_PASO_MS));
            continue;
        }

        switch (barra_nivel) {
            case RIESGO_NORMAL:
                leds_barra(barra_encendidos, 0, 255, 0);
                break;
            case RIESGO_ALERTA:
                leds_barra(barra_encendidos, 255, 160, 0);
                break;
            case RIESGO_CRITICO:
                leds_barra(prendido ? LED_BARRA_N : 0, 255, 0, 0);
                break;
            default:
                leds_barra(0, 0, 0, 0);
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(LEDS_PASO_MS));
    }
}

void app_main(void) {
    // Lo primero: LED rojo = encendido
    leds_iniciar();
    leds_rgb(true, false, false);
    xTaskCreate(Task_Leds, "Task_Leds", 3072, NULL, 3, NULL);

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
    fallas = algoritmo_probar();
    if (fallas > 0) {
        ESP_LOGE(TAG, "Pruebas del algoritmo: %d FALLAS", fallas);
    } else {
        ESP_LOGI(TAG, "Pruebas del algoritmo: OK");
    }
    fallas = posicion_probar();
    if (fallas > 0) {
        ESP_LOGE(TAG, "Pruebas de posición: %d FALLAS", fallas);
    } else {
        ESP_LOGI(TAG, "Pruebas de posición: OK");
    }
    fallas = riesgo_probar();
    if (fallas > 0) {
        ESP_LOGE(TAG, "Pruebas de riesgo: %d FALLAS", fallas);
    } else {
        ESP_LOGI(TAG, "Pruebas de riesgo: OK");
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
    cola_cuadros = xQueueCreate(1, sizeof(alg_cuadro_t));
    cola_riesgo = xQueueCreate(1, sizeof(alg_resultado_t));
    cola_mapa = xQueueCreate(1, sizeof(float) * NUM_SENSORES);
    cola_posicion = xQueueCreate(1, sizeof(msg_posicion_t));
    cola_presencia = xQueueCreate(1, sizeof(presencia_t));
    if (cola_barridos == NULL || cola_cuadros == NULL || cola_riesgo == NULL ||
        cola_mapa == NULL || cola_posicion == NULL || cola_presencia == NULL) {
        ESP_LOGE(TAG, "No se pudieron crear las colas entre tareas");
        return;
    }

    xTaskCreate(Task_Adquisicion, "Task_Adq", 4096, NULL, 5, NULL);
    xTaskCreate(Task_Procesamiento, "Task_Proc", 6144, NULL, 5, NULL);
    xTaskCreate(Task_Algoritmo, "Task_Alg", 4096, NULL, 4, NULL);
    xTaskCreate(Task_Posicion, "Task_Pos", 4096, NULL, 4, NULL);
    xTaskCreate(Task_MQTT, "Task_MQTT", 5120, NULL, 4, NULL);
}