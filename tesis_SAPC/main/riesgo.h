#pragma once

#include <stdbool.h>
#include "algoritmo.h"

// Tiempo bajo presión de cada sensor (etapa E6 de "Algoritmo de detección de
// riesgo de lesiones por presión.md"), para que la barra LED de la cama
// funcione aunque no haya conexión con la PC (CU2).
//
// Es la misma cuenta que hace receptor_mqtt.py: si se cambia un parámetro acá,
// cambiarlo también allá (T_ALARMA_MIN, T_ALIVIO_MIN, etc.).
// Este módulo no depende de la ESP32: solo usa la biblioteca estándar.

#define RIESGO_P_CC         ALG_P_CC    // mmHg: empieza a contar (cierre capilar)
#define RIESGO_P_ALIVIO     25.0f       // mmHg: por debajo, el sensor se está aliviando
#define RIESGO_T_ALIVIO_S   15.0f       // PRUEBA (igual que la PC): el documento dice 300 (5 min)
#define RIESGO_T_ALARMA_S   60.0f       // PRUEBA (igual que la PC): el valor real es 7200 (120 min)
#define RIESGO_FRAC_ALERTA  0.75f       // alerta a esta fracción de RIESGO_T_ALARMA_S

typedef enum {
    RIESGO_NINGUNO = 0,     // ningún sensor bajo presión
    RIESGO_NORMAL,          // contando
    RIESGO_ALERTA,          // conviene preparar el cambio de posición
    RIESGO_CRITICO,         // hay que cambiar de posición al paciente
} riesgo_nivel_t;

// Arranca en cero
typedef struct {
    bool  contando[ALG_SENSORES];
    float t[ALG_SENSORES];          // s acumulados bajo presión
    float t_alivio[ALG_SENSORES];   // s seguidos de alivio
    riesgo_nivel_t nivel;           // el del sensor más comprometido
    float t_max;                    // s: el mayor de todos los sensores
} riesgo_t;

// Suma el último resultado del algoritmo, dt segundos después del anterior.
// presion: mmHg por sensor (negativo = sin calibrar: queda como estaba).
void riesgo_actualizar(riesgo_t *r, const float presion[ALG_SENSORES], float dt);

// Cuántos LEDs prender de una barra de 'total' (0 a total).
int riesgo_leds(const riesgo_t *r, int total);

// Pruebas. Devuelve la cantidad de fallas.
int riesgo_probar(void);
