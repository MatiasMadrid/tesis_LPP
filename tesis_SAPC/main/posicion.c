#include "posicion.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Paso 4: ¿hay dos picos a la misma altura y separados hacia los costados?
static bool hay_dos_picos(float z[][POS_COLS], int filas, float maximo) {
    int pico_f[POS_SENSORES], pico_c[POS_SENSORES], n = 0;
    for (int f = 0; f < filas; f++) {
        for (int c = 0; c < POS_COLS; c++) {
            bool pico = z[f][c] > POS_PCT_PICO * maximo;
            for (int vf = f - 1; vf <= f + 1 && pico; vf++) {
                for (int vc = c - 1; vc <= c + 1; vc++) {
                    if (vf >= 0 && vf < filas && vc >= 0 && vc < POS_COLS &&
                        z[vf][vc] > z[f][c]) {
                        pico = false;
                    }
                }
            }
            if (!pico) {
                continue;
            }
            for (int k = 0; k < n; k++) {
                if (abs(f - pico_f[k]) <= POS_MAX_DIF_FILAS &&
                    abs(c - pico_c[k]) >= POS_SEP_MIN_COLUMNAS) {
                    return true;
                }
            }
            pico_f[n] = f;
            pico_c[n] = c;
            n++;
        }
    }
    return false;
}

presencia_t presencia_detectar(const float mapa[POS_SENSORES]) {
    float suma = 0.0f, maximo = 0.0f;
    int sin_calibrar = 0;
    for (int i = 0; i < POS_SENSORES; i++) {
        if (mapa[i] < 0.0f) {
            sin_calibrar++;
            continue;
        }
        suma += mapa[i];
        maximo = fmaxf(maximo, mapa[i]);
    }
    if (maximo >= POS_MAX_VACIO) {
        return PRES_SI;
    }
    if (sin_calibrar > POS_MAX_SIN_CALIBRAR) {
        return PRES_DESCONOCIDA;
    }
    return (suma < POS_UMBRAL_VACIO || maximo <= POS_RUIDO_CELDA) ? PRES_NO : PRES_SI;
}

presencia_t presencia_confirmar(pres_estado_t *e, presencia_t nueva) {
    if (nueva != PRES_NO) {
        e->vacias = 0;
        e->informada = nueva;
    } else if (e->vacias < POS_LECTURAS_CONFIRMAR && ++e->vacias == POS_LECTURAS_CONFIRMAR) {
        e->informada = PRES_NO;
    }
    return e->informada;
}

pos_lectura_t posicion_detectar(const float mapa[POS_SENSORES]) {
    pos_lectura_t r = { .posicion = POS_INDEFINIDA };
    float m[POS_FILAS][POS_COLS];
    int sin_calibrar = 0;
    int primera = POS_FILAS;            // primera fila con carga

    for (int f = 0; f < POS_FILAS; f++) {
        for (int c = 0; c < POS_COLS; c++) {
            float p = mapa[f * POS_COLS + c];
            if (p < 0.0f) {
                sin_calibrar++;
                p = 0.0f;
            }
            m[f][c] = p;
            if (p > POS_RUIDO_CELDA && f < primera) {
                primera = f;
            }
        }
    }
    if (sin_calibrar > POS_MAX_SIN_CALIBRAR) {
        return r;
    }

    // Paso 1: cama vacía
    if (presencia_detectar(mapa) == PRES_NO) {
        r.posicion = POS_SIN_PACIENTE;
        return r;
    }

    // Paso 2: zona de los hombros
    float (*zona)[POS_COLS] = &m[primera];
    int filas = POS_FILAS - primera;
    if (filas > POS_N_FILAS_HOMBROS) {
        filas = POS_N_FILAS_HOMBROS;
    }

    // Paso 3: contacto. De paso, las sumas de cada mitad.
    float maximo = 0.0f, izq = 0.0f, der = 0.0f;
    for (int f = 0; f < filas; f++) {
        for (int c = 0; c < POS_COLS; c++) {
            maximo = fmaxf(maximo, zona[f][c]);
            if (c < POS_COLS / 2) {
                izq += zona[f][c];
            } else {
                der += zona[f][c];
            }
        }
    }
    bool fila_con[POS_FILAS] = {false}, col_con[POS_COLS] = {false};
    int alto = 0, ancho = 0;
    for (int f = 0; f < filas; f++) {
        for (int c = 0; c < POS_COLS; c++) {
            if (zona[f][c] > POS_PCT_CONTACTO * maximo) {
                alto += !fila_con[f];
                ancho += !col_con[c];
                fila_con[f] = col_con[c] = true;
            }
        }
    }

    // Pasos 4 a 7
    r.dos_picos = hay_dos_picos(zona, filas, maximo);
    r.mas_ancha = ancho >= alto;
    r.pareja = fabsf(izq - der) / (izq + der) < POS_UMBRAL_ASIMETRIA;
    r.posicion = (r.dos_picos + r.mas_ancha + r.pareja >= 2) ? POS_BOCA_ARRIBA : POS_DE_LADO;
    return r;
}

posicion_t posicion_confirmar(pos_estado_t *e, posicion_t nueva) {
    if (nueva == e->ultima) {
        e->repeticiones++;
    } else {
        e->ultima = nueva;
        e->repeticiones = 1;
    }
    if (e->repeticiones >= POS_LECTURAS_CONFIRMAR) {
        e->informada = nueva;
    }
    return e->informada;
}

//====================================================================
// PRUEBAS
//====================================================================
static int verificar(bool ok, const char *que) {
    if (!ok) {
        printf("posicion_probar: FALLA en %s\n", que);
    }
    return ok ? 0 : 1;
}

int posicion_probar(void) {
    // Matrices de prueba en mmHg
    static const float boca_arriba[POS_SENSORES] = {
        0,  8, 18, 15, 15, 18,  8, 0,
        5, 26, 50, 28, 28, 47, 26, 5,
        5, 22, 43, 25, 25, 40, 22, 5,
        0,  8, 18, 15, 15, 18,  8, 0,
    };
    static const float de_lado[POS_SENSORES] = {
        0, 0, 0, 0,  6,  29, 12, 0,
        0, 0, 0, 0, 19, 106, 32, 0,
        0, 0, 0, 0, 15,  75, 28, 0,
        0, 0, 0, 0,  6,  39, 15, 0,
    };
    // Cerca de 60°: dos picos, pero uno arriba del otro
    static const float dos_verticales[POS_SENSORES] = {
        0, 0, 0, 0, 20, 90, 25, 0,
        0, 0, 0, 0, 10, 40, 15, 0,
        0, 0, 0, 0, 10, 40, 15, 0,
        0, 0, 0, 0, 20, 85, 25, 0,
    };
    float m[POS_SENSORES];
    int fallas = 0;

    pos_lectura_t r = posicion_detectar(boca_arriba);
    fallas += verificar(r.posicion == POS_BOCA_ARRIBA && r.dos_picos && r.mas_ancha && r.pareja,
                        "boca arriba");
    r = posicion_detectar(de_lado);
    fallas += verificar(r.posicion == POS_DE_LADO && !r.dos_picos && !r.mas_ancha && !r.pareja,
                        "de lado");
    for (int i = 0; i < POS_SENSORES; i++) {        // hacia el otro lado
        m[i] = de_lado[i / POS_COLS * POS_COLS + POS_COLS - 1 - i % POS_COLS];
    }
    fallas += verificar(posicion_detectar(m).posicion == POS_DE_LADO, "del otro lado");
    r = posicion_detectar(dos_verticales);
    fallas += verificar(r.posicion == POS_DE_LADO && !r.dos_picos, "picos uno arriba del otro");

    // No depende del valor absoluto: otra persona, la mitad de presión
    for (int i = 0; i < POS_SENSORES; i++) {
        m[i] = boca_arriba[i] / 2.0f;
    }
    fallas += verificar(posicion_detectar(m).posicion == POS_BOCA_ARRIBA, "mitad de presión");

    memset(m, 0, sizeof(m));
    fallas += verificar(posicion_detectar(m).posicion == POS_SIN_PACIENTE &&
                        presencia_detectar(m) == PRES_NO, "cama vacía");
    m[5] = POS_MAX_VACIO;           // un solo sensor cargado: no está vacía
    fallas += verificar(presencia_detectar(m) == PRES_SI, "un sensor cargado");
    m[5] = 12.0f;                   // una pesa de 100 g no es un paciente
    fallas += verificar(presencia_detectar(m) == PRES_NO, "objeto liviano");
    fallas += verificar(presencia_detectar(boca_arriba) == PRES_SI &&
                        presencia_detectar(de_lado) == PRES_SI, "con paciente");
    for (int i = 0; i < POS_SENSORES; i++) {
        m[i] = -1.0f;
    }
    fallas += verificar(posicion_detectar(m).posicion == POS_INDEFINIDA &&
                        presencia_detectar(m) == PRES_DESCONOCIDA, "sin calibrar");

    pres_estado_t pe = {0};
    fallas += verificar(presencia_confirmar(&pe, PRES_NO) == PRES_DESCONOCIDA &&
                        presencia_confirmar(&pe, PRES_NO) == PRES_NO &&
                        presencia_confirmar(&pe, PRES_SI) == PRES_SI &&
                        presencia_confirmar(&pe, PRES_NO) == PRES_SI &&
                        presencia_confirmar(&pe, PRES_SI) == PRES_SI &&
                        presencia_confirmar(&pe, PRES_NO) == PRES_SI &&
                        presencia_confirmar(&pe, PRES_NO) == PRES_NO &&
                        presencia_confirmar(&pe, PRES_NO) == PRES_NO, "confirmación de presencia");

    // Confirmación: una sola lectura distinta no cambia el estado
    pos_estado_t e = {0};
    fallas += verificar(posicion_confirmar(&e, POS_BOCA_ARRIBA) == POS_INDEFINIDA &&
                        posicion_confirmar(&e, POS_BOCA_ARRIBA) == POS_BOCA_ARRIBA &&
                        posicion_confirmar(&e, POS_DE_LADO) == POS_BOCA_ARRIBA &&
                        posicion_confirmar(&e, POS_BOCA_ARRIBA) == POS_BOCA_ARRIBA &&
                        posicion_confirmar(&e, POS_DE_LADO) == POS_BOCA_ARRIBA &&
                        posicion_confirmar(&e, POS_DE_LADO) == POS_DE_LADO, "confirmación");
    return fallas;
}
