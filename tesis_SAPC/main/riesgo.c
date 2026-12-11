#include <stdio.h>
#include <string.h>
#include "riesgo.h"

static void contar_tiempo(riesgo_t *r, int i, float p, float dt) {
    if (p < 0.0f) {                     // sin calibrar: no se sabe
        return;
    }
    if (!r->contando[i]) {
        r->contando[i] = p >= RIESGO_P_CC;
        return;
    }
    r->t[i] += dt;                      // también durante el alivio
    if (p >= RIESGO_P_ALIVIO) {
        r->t_alivio[i] = 0.0f;          // alivio interrumpido
        return;
    }
    r->t_alivio[i] += dt;
    if (r->t_alivio[i] >= RIESGO_T_ALIVIO_S) {      // alivio sostenido: reinicio
        r->contando[i] = false;
        r->t[i] = r->t_alivio[i] = 0.0f;
    }
}

void riesgo_actualizar(riesgo_t *r, const float presion[ALG_SENSORES], float dt) {
    bool alguno = false;
    r->t_max = 0.0f;
    for (int i = 0; i < ALG_SENSORES; i++) {
        contar_tiempo(r, i, presion[i], dt);
        alguno |= r->contando[i];
        if (r->t[i] > r->t_max) {
            r->t_max = r->t[i];
        }
    }
    if (!alguno) {
        r->nivel = RIESGO_NINGUNO;
    } else if (r->t_max >= RIESGO_T_ALARMA_S) {
        r->nivel = RIESGO_CRITICO;
    } else if (r->t_max >= RIESGO_FRAC_ALERTA * RIESGO_T_ALARMA_S) {
        r->nivel = RIESGO_ALERTA;
    } else {
        r->nivel = RIESGO_NORMAL;
    }
}

int riesgo_leds(const riesgo_t *r, int total) {
    if (r->nivel == RIESGO_NINGUNO) {
        return 0;
    }
    if (r->nivel == RIESGO_CRITICO) {
        return total;
    }
    // El primero se prende apenas empieza a contar; la barra se completa con la alarma
    int n = (int)(total * r->t_max / RIESGO_T_ALARMA_S);
    if (n < 1) {
        return 1;
    }
    return n < total ? n : total - 1;
}

//====================================================================
// PRUEBAS
//====================================================================
static int verificar(bool ok, const char *que) {
    if (!ok) {
        printf("riesgo_probar: FALLA en %s\n", que);
    }
    return ok ? 0 : 1;
}

int riesgo_probar(void) {
    static riesgo_t r;              // static: no entran en la pila de main
    static float p[ALG_SENSORES];
    const float T = RIESGO_T_ALARMA_S;
    int fallas = 0;

    memset(&r, 0, sizeof(r));
    memset(p, 0, sizeof(p));
    p[3] = RIESGO_P_CC - 1.0f;
    riesgo_actualizar(&r, p, 10.0f);
    fallas += verificar(r.nivel == RIESGO_NINGUNO && riesgo_leds(&r, 8) == 0, "bajo el cierre capilar");

    p[3] = RIESGO_P_CC;
    riesgo_actualizar(&r, p, 10.0f);
    fallas += verificar(r.nivel == RIESGO_NORMAL && r.t_max == 0.0f && riesgo_leds(&r, 8) == 1, "empieza a contar");
    riesgo_actualizar(&r, p, T * 0.5f);
    fallas += verificar(r.nivel == RIESGO_NORMAL && riesgo_leds(&r, 8) == 4, "mitad del tiempo");
    p[3] = RIESGO_P_ALIVIO;         // entre alivio y cierre capilar sigue contando
    riesgo_actualizar(&r, p, T * 0.25f);
    fallas += verificar(r.nivel == RIESGO_ALERTA && riesgo_leds(&r, 8) == 6, "alerta");
    riesgo_actualizar(&r, p, T * 0.25f);
    fallas += verificar(r.nivel == RIESGO_CRITICO && riesgo_leds(&r, 8) == 8, "critico");

    p[3] = 0.0f;                    // alivio breve: no reinicia
    riesgo_actualizar(&r, p, RIESGO_T_ALIVIO_S * 0.6f);
    fallas += verificar(r.nivel == RIESGO_CRITICO, "alivio breve");
    p[3] = RIESGO_P_CC;             // interrumpido: el alivio vuelve a empezar
    riesgo_actualizar(&r, p, 1.0f);
    p[3] = 0.0f;
    riesgo_actualizar(&r, p, RIESGO_T_ALIVIO_S * 0.6f);
    fallas += verificar(r.nivel == RIESGO_CRITICO, "alivio interrumpido");
    p[3] = ALG_SIN_CALIBRAR;        // sin dato: queda como estaba
    riesgo_actualizar(&r, p, RIESGO_T_ALIVIO_S);
    fallas += verificar(r.nivel == RIESGO_CRITICO, "sin calibrar");
    p[3] = 0.0f;
    riesgo_actualizar(&r, p, RIESGO_T_ALIVIO_S * 0.6f);
    fallas += verificar(r.nivel == RIESGO_NINGUNO && r.t_max == 0.0f, "alivio sostenido");
    return fallas;
}
