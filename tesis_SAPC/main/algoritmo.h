#pragma once

#include <stdbool.h>
#include <stdint.h>

// Algoritmo de detección de riesgo de lesiones por presión, etapas E1 a E5
// (ver "Algoritmo de detección de riesgo de lesiones por presión.md").
//
// Cada 10 s toma los vectores que entregó Procesamiento en esa ventana y
// calcula la presión (mmHg) y el nivel de cada sensor. Los tiempos, las
// regiones y las alarmas (E6 a E8) van en el software de la PC.
// Este módulo no depende de la ESP32: solo usa la biblioteca estándar.

#define ALG_FILAS        4
#define ALG_COLS         8
#define ALG_SENSORES     (ALG_FILAS * ALG_COLS)

// Parámetros
#define ALG_P_CC         32.0f      // cierre capilar (mmHg)
#define ALG_P_PISO       15.0f      // piso de diseño (mmHg)
#define ALG_K_SIGMA      3.0f       // factor del piso de ruido (3 a 5)
#define ALG_ALFA         0.5f       // factor de vecindad (0,3 a 0,6)
// Gramos -> mmHg con el área de 6,25 cm²: 0,73556 / 6,25. El documento lo
// redondea a 0,1176, pero así 272 g darían 31,99 y no llegarían a P_CC.
#define ALG_MMHG_POR_G   0.11769f
// Techo de diseño (g): valor de un sensor saturado o extrapolado por encima
#define ALG_PESO_MAX_G   3000.0f

#define ALG_VENTANA_MS   10000      // ventana de salida
#define ALG_PASO_MS      250        // cada cuánto se toma un vector
#define ALG_MAX_CUADROS  (ALG_VENTANA_MS / ALG_PASO_MS)

#define ALG_SIN_CALIBRAR (-1)       // en presion[] y nivel[]

// Un vector de Procesamiento (E0): promedio de varios barridos
typedef struct {
    float x[ALG_SENSORES];          // lectura sin offset (cuentas ADC)
    float gramos[ALG_SENSORES];     // peso calibrado; NAN = sin calibrar
} alg_cuadro_t;

typedef struct {
    float  mapa[ALG_SENSORES];      // mmHg sin el filtro de vecindad (E4): para la posición
    float  presion[ALG_SENSORES];   // mmHg ya filtrados, o ALG_SIN_CALIBRAR
    int8_t nivel[ALG_SENSORES];     // 0 a 4, o ALG_SIN_CALIBRAR
    bool   piso_alto[ALG_SENSORES]; // el piso de ruido pasa de ALG_P_PISO: revisar el sensor
} alg_resultado_t;

// Procesa una ventana de n vectores (1 a ALG_MAX_CUADROS). sigma: desvío de
// cada sensor sin carga, en cuentas ADC.
void algoritmo_ventana(const alg_cuadro_t *cuadros, int n,
                       const float sigma[ALG_SENSORES], alg_resultado_t *r);

// Lo mismo en dos partes, para no aplicar los umbrales con la cama vacía:
// E1 a E3 (mapa y piso_alto), que siempre hace falta para saber si hay paciente...
void algoritmo_presion(const alg_cuadro_t *cuadros, int n,
                       const float sigma[ALG_SENSORES], alg_resultado_t *r);
// ...y E4 y E5 (presion y nivel) a partir de r->mapa.
void algoritmo_umbrales(alg_resultado_t *r);

// Pruebas. Devuelve la cantidad de fallas.
int algoritmo_probar(void);
