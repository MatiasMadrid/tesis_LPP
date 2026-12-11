#include "algoritmo.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

// Mediana de v[0..n-1]. Ordena v (inserción: son pocos valores).
static float mediana(float *v, int n) {
    for (int i = 1; i < n; i++) {
        float valor = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > valor) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = valor;
    }
    return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0f;
}

// Máximo de los vecinos de arriba, abajo, izquierda y derecha (0 si no hay
// ninguno cargado; los sensores sin calibrar son negativos y no cuentan).
static float max_vecinos4(const float p[ALG_SENSORES], int f, int c) {
    float m = 0.0f;
    if (f > 0)             m = fmaxf(m, p[(f - 1) * ALG_COLS + c]);
    if (f < ALG_FILAS - 1) m = fmaxf(m, p[(f + 1) * ALG_COLS + c]);
    if (c > 0)             m = fmaxf(m, p[f * ALG_COLS + c - 1]);
    if (c < ALG_COLS - 1)  m = fmaxf(m, p[f * ALG_COLS + c + 1]);
    return m;
}

static int8_t clasificar(float p) {
    if (p < 0.0f)       return ALG_SIN_CALIBRAR;
    if (p < ALG_P_PISO) return 0;
    if (p < ALG_P_CC)   return 1;
    if (p < 60.0f)      return 2;
    if (p < 100.0f)     return 3;
    return 4;
}

// E4: lleva a 0 los sensores cuya carga es un derrame de la del vecino
static void filtrar_vecindad(float p[ALG_SENSORES]) {
    float copia[ALG_SENSORES];      // el resultado no depende del orden de recorrido
    memcpy(copia, p, sizeof(copia));
    for (int f = 0; f < ALG_FILAS; f++) {
        for (int c = 0; c < ALG_COLS; c++) {
            int i = f * ALG_COLS + c;
            if (copia[i] <= 0.0f || copia[i] >= ALG_P_CC) {
                continue;           // sin carga o sin calibrar; salvaguarda de 32 mmHg
            }
            if (copia[i] < ALG_ALFA * max_vecinos4(copia, f, c)) {
                p[i] = 0.0f;
            }
        }
    }
}

void algoritmo_presion(const alg_cuadro_t *cuadros, int n,
                       const float sigma[ALG_SENSORES], alg_resultado_t *r) {
    for (int i = 0; i < ALG_SENSORES; i++) {
        float x[ALG_MAX_CUADROS], g[ALG_MAX_CUADROS];
        int n_val = 0;
        for (int k = 0; k < n && k < ALG_MAX_CUADROS; k++) {
            if (!isnan(cuadros[k].gramos[i])) {
                x[n_val] = cuadros[k].x[i];
                g[n_val] = cuadros[k].gramos[i];
                n_val++;
            }
        }
        r->piso_alto[i] = false;
        if (n_val == 0) {
            r->mapa[i] = ALG_SIN_CALIBRAR;
            continue;
        }

        // E1: mediana de la ventana. E3: gramos -> mmHg (la conversión de
        // tensión a gramos ya la hizo Procesamiento con la curva del sensor).
        float v = mediana(x, n_val);
        float p = mediana(g, n_val) * ALG_MMHG_POR_G;

        // E2: piso de ruido. Con 32 mmHg o más no se filtra (salvaguarda).
        if (fabsf(v) < ALG_K_SIGMA * sigma[i]) {
            r->piso_alto[i] = p >= ALG_P_PISO;
            if (p < ALG_P_CC) {
                p = 0.0f;
            }
        }
        r->mapa[i] = p;
    }
}

void algoritmo_umbrales(alg_resultado_t *r) {
    memcpy(r->presion, r->mapa, sizeof(r->presion));
    filtrar_vecindad(r->presion);

    for (int i = 0; i < ALG_SENSORES; i++) {        // E5
        r->nivel[i] = clasificar(r->presion[i]);
    }
}

void algoritmo_ventana(const alg_cuadro_t *cuadros, int n,
                       const float sigma[ALG_SENSORES], alg_resultado_t *r) {
    algoritmo_presion(cuadros, n, sigma, r);
    algoritmo_umbrales(r);
}

//====================================================================
// PRUEBAS
//====================================================================
static int verificar(bool ok, const char *que) {
    if (!ok) {
        printf("algoritmo_probar: FALLA en %s\n", que);
    }
    return ok ? 0 : 1;
}

int algoritmo_probar(void) {
    static alg_cuadro_t q[3];       // static: no entran en la pila de main
    static alg_resultado_t r;
    static float sigma[ALG_SENSORES];
    int fallas = 0;

    // Ejemplo del documento: piso de ruido de 8 mmHg (acá x = mmHg)
    static const float entrada[3][4] = { {3, 12, 18, 4}, {6, 45, 110, 20}, {2, 14, 38, 5} };
    static const float salida[3][4]  = { {0,  0,  0, 0}, {0, 45, 110,  0}, {0,  0, 38, 0} };
    memset(q, 0, sizeof(q));
    for (int i = 0; i < ALG_SENSORES; i++) {
        sigma[i] = 8.0f / ALG_K_SIGMA;
    }
    for (int k = 0; k < 3; k++) {
        for (int f = 0; f < 3; f++) {
            for (int c = 0; c < 4; c++) {
                int i = f * ALG_COLS + c;
                q[k].x[i] = entrada[f][c];
                q[k].gramos[i] = entrada[f][c] / ALG_MMHG_POR_G;
            }
        }
    }
    q[1].gramos[ALG_SENSORES - 1] = 3000.0f;        // pico aislado: lo saca la mediana
    q[1].x[ALG_SENSORES - 1] = 4095.0f;
    algoritmo_ventana(q, 3, sigma, &r);
    for (int f = 0; f < 3; f++) {
        for (int c = 0; c < 4; c++) {
            fallas += verificar(fabsf(r.presion[f * ALG_COLS + c] - salida[f][c]) < 0.1f,
                                "ejemplo del documento");
        }
    }
    fallas += verificar(r.nivel[ALG_COLS + 1] == 2 && r.nivel[ALG_COLS + 2] == 4 &&
                        r.nivel[0] == 0, "niveles");
    fallas += verificar(r.presion[ALG_SENSORES - 1] == 0.0f, "mediana");

    // Sensor aislado, sin calibrar, cierre capilar y salvaguarda del piso
    memset(q, 0, sizeof(q));
    q[0].x[0] = 100.0f;  q[0].gramos[0] = 170.0f;       // 20 mmHg sin vecinos cargados
    q[0].x[1] = 100.0f;  q[0].gramos[1] = NAN;          // vecino sin calibrar
    q[0].x[31] = 100.0f; q[0].gramos[31] = 272.0f;      // 32 mmHg bajo el piso de ruido
    sigma[31] = 1000.0f;
    algoritmo_ventana(q, 1, sigma, &r);
    fallas += verificar(r.nivel[0] == 1, "sensor aislado");
    fallas += verificar(r.nivel[1] == ALG_SIN_CALIBRAR, "sin calibrar");
    fallas += verificar(r.nivel[31] == 2 && r.piso_alto[31], "salvaguarda de 32 mmHg");
    return fallas;
}
