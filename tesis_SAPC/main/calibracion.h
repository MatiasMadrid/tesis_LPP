#pragma once

#include <stdbool.h>

// Calibración de los sensores (ver logica_normalizacion.md).
//
// Todos los sensores usan la misma función; lo único propio de cada uno son
// tres tensiones a, b y c medidas con tres pesos de referencia. Con ellas
// y la lectura actual x se obtiene el peso en gramos:
//
//     m(x) = exp((x - A) / B) - k       (A, B y k se calculan de a, b y c)
//
// a, b, c y x van YA SIN OFFSET y en la misma unidad (acá, cuentas del ADC).
// Este módulo no depende de la ESP32: solo usa la biblioteca matemática.

// Pesos de referencia en gramos (iguales a PESOS_CAL_G en receptor_mqtt.py)
#define CAL_PESO_A     100.0
#define CAL_PESO_B     272.0      // cierre capilar (32 mmHg)
#define CAL_PESO_C     1264.0

// Búsqueda de k por bisección
#define CAL_K_MAX      1e6
#define CAL_K_TOL      1e-6
#define CAL_ITER_MAX   100

// Lectura de fondo de escala: el peso no es confiable
#define CAL_ADC_MAX    4095.0

typedef enum {
    CAL_INVALIDO = 0,       // sin calibrar o calibración rechazada
    CAL_LOG,                // curva logarítmica
    CAL_RESPALDO,           // interpolación lineal por tramos (revisar el sensor)
} cal_modo_t;

typedef enum {
    PESO_DENTRO,
    PESO_BAJO_RANGO,        // m < CAL_PESO_A
    PESO_EXTRAPOLADO,       // m > CAL_PESO_C
    PESO_SIN_CARGA,         // x <= 0
    PESO_SATURADO,          // x en el máximo del ADC
    PESO_SIN_CALIBRAR,
} peso_estado_t;

// Se usa double: con k grande la bisección resta logaritmos casi iguales y
// en float no llega a la tolerancia pedida.
typedef struct {
    double a, b, c;         // tensiones medidas con cada peso, sin offset
    double A, B, k;         // parámetros calculados (solo CAL_LOG)
    cal_modo_t modo;
} cal_sensor_t;

// Calcula A, B, k y modo a partir de a, b y c. Devuelve false (y deja
// CAL_INVALIDO) si no se cumple 0 < a < b < c.
bool calibrar(cal_sensor_t *s);

// Peso en gramos para la lectura x. Solo tiene sentido el resultado si el
// estado no es PESO_SATURADO ni PESO_SIN_CALIBRAR (en esos casos da NaN).
double peso(const cal_sensor_t *s, double x, peso_estado_t *estado);

// Pruebas de logica_normalizacion.md. Devuelve la cantidad de fallas.
int calibracion_probar(void);
