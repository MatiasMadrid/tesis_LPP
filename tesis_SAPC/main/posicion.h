#pragma once

#include <stdbool.h>
#include "algoritmo.h"

// Detección de posición: boca arriba o de lado, por la forma de la mancha de
// presión de los hombros (ver instrucciones_deteccion_posicion.md).
//
// La placa cubre por ahora solo los hombros (4 filas): la zona son todas.
// Este módulo no depende de la ESP32: solo usa la biblioteca estándar.

#define POS_FILAS              ALG_FILAS
#define POS_COLS               ALG_COLS
#define POS_SENSORES           ALG_SENSORES

// Parámetros (valores iniciales, a ajustar con pruebas)
#define POS_RUIDO_CELDA        3.0f     // mmHg: por debajo la celda no tiene carga
#define POS_RUIDO_SUMA         20.0f    // mmHg: suma del mapa con la manta vacía (medirla)
#define POS_UMBRAL_VACIO       (3.0f * POS_RUIDO_SUMA)
// mmHg: con un sensor así la cama no está vacía aunque la suma sea baja. Es
// RIESGO_P_ALIVIO: sin nadie por encima, ningún tiempo bajo presión avanza.
#define POS_MAX_VACIO          25.0f
#define POS_N_FILAS_HOMBROS    4
#define POS_PCT_CONTACTO       0.15f    // del máximo de la zona
#define POS_PCT_PICO           0.50f    // del máximo de la zona
#define POS_SEP_MIN_COLUMNAS   2
#define POS_MAX_DIF_FILAS      1
#define POS_UMBRAL_ASIMETRIA   0.30f
#define POS_LECTURAS_CONFIRMAR 2        // lecturas iguales para cambiar el estado (20 s)
#define POS_MAX_SIN_CALIBRAR   8        // con más sensores sin calibrar no se decide

typedef enum {
    POS_INDEFINIDA = 0,     // todavía sin confirmar, o faltan calibrar sensores
    POS_SIN_PACIENTE,
    POS_BOCA_ARRIBA,
    POS_DE_LADO,
} posicion_t;

// ¿Hay un paciente en la cama?
typedef enum {
    PRES_DESCONOCIDA = 0,   // todavía sin confirmar, o faltan calibrar sensores
    PRES_NO,
    PRES_SI,
} presencia_t;

// Confirmación (arranca en cero)
typedef struct {
    presencia_t informada;
    int vacias;             // lecturas seguidas sin paciente
} pres_estado_t;

// Resultado de un mapa
typedef struct {
    posicion_t posicion;
    bool dos_picos;         // chequeo 1: dos picos lado a lado
    bool mas_ancha;         // chequeo 2: mancha más ancha que alta
    bool pareja;            // chequeo 3: peso repartido parejo
} pos_lectura_t;

// Confirmación (arranca en cero)
typedef struct {
    posicion_t informada;
    posicion_t ultima;
    int repeticiones;
} pos_estado_t;

// Si hay o no paciente según un mapa
presencia_t presencia_detectar(const float mapa[POS_SENSORES]);

// "SI" se informa con la primera lectura; "NO", recién con
// POS_LECTURAS_CONFIRMAR seguidas: sin paciente se deja de vigilar.
presencia_t presencia_confirmar(pres_estado_t *e, presencia_t nueva);

// Pasos 1 a 7. mapa: mmHg, fila por fila desde la cabecera (negativo = sin calibrar)
pos_lectura_t posicion_detectar(const float mapa[POS_SENSORES]);

// Paso 8. Devuelve la posición que se informa.
posicion_t posicion_confirmar(pos_estado_t *e, posicion_t nueva);

// Pruebas. Devuelve la cantidad de fallas.
int posicion_probar(void);
