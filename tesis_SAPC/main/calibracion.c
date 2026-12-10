#include "calibracion.h"
#include <math.h>
#include <stdio.h>

// Relación de saltos del modelo para un k dado. Es decreciente en k.
static double relacion(double k) {
    double la = log(CAL_PESO_A + k);
    double lb = log(CAL_PESO_B + k);
    double lc = log(CAL_PESO_C + k);
    return (lb - la) / (lc - lb);
}

bool calibrar(cal_sensor_t *s) {
    s->A = s->B = s->k = 0.0;
    if (!(0.0 < s->a && s->a < s->b && s->b < s->c)) {
        s->modo = CAL_INVALIDO;
        return false;
    }

    double r = (s->b - s->a) / (s->c - s->b);
    double r_min = (CAL_PESO_B - CAL_PESO_A) / (CAL_PESO_C - CAL_PESO_B);
    double lo = -CAL_PESO_A + 1e-6;
    double hi = CAL_K_MAX;

    // Sin raíz dentro del intervalo la bisección terminaría en un extremo
    // (no converge): mismo tratamiento que r <= r_min.
    if (r <= r_min || relacion(lo) < r || relacion(hi) > r) {
        s->modo = CAL_RESPALDO;
        return true;
    }

    for (int i = 0; i < CAL_ITER_MAX && hi - lo >= CAL_K_TOL; i++) {
        double medio = (lo + hi) / 2.0;
        if (relacion(medio) > r) {
            lo = medio;
        } else {
            hi = medio;
        }
    }
    s->k = (lo + hi) / 2.0;
    s->B = (s->c - s->b) / (log(CAL_PESO_C + s->k) - log(CAL_PESO_B + s->k));
    s->A = s->b - s->B * log(CAL_PESO_B + s->k);
    s->modo = CAL_LOG;
    return true;
}

// Interpolación lineal entre (0, 0), (a, mA), (b, mB) y (c, mC). Por encima
// de c sigue con la pendiente del último tramo.
static double interpolar_tramos(const cal_sensor_t *s, double x) {
    if (x < s->a) {
        return x / s->a * CAL_PESO_A;
    }
    if (x < s->b) {
        return CAL_PESO_A + (x - s->a) / (s->b - s->a) * (CAL_PESO_B - CAL_PESO_A);
    }
    return CAL_PESO_B + (x - s->b) / (s->c - s->b) * (CAL_PESO_C - CAL_PESO_B);
}

double peso(const cal_sensor_t *s, double x, peso_estado_t *estado) {
    if (s->modo == CAL_INVALIDO) {
        *estado = PESO_SIN_CALIBRAR;
        return NAN;
    }
    if (x >= CAL_ADC_MAX) {
        *estado = PESO_SATURADO;
        return NAN;
    }
    if (x <= 0.0) {
        *estado = PESO_SIN_CARGA;
        return 0.0;
    }

    double m = (s->modo == CAL_RESPALDO) ? interpolar_tramos(s, x)
                                         : exp((x - s->A) / s->B) - s->k;
    if (m < 0.0) {
        m = 0.0;
    }
    *estado = (m < CAL_PESO_A) ? PESO_BAJO_RANGO
            : (m > CAL_PESO_C) ? PESO_EXTRAPOLADO
                               : PESO_DENTRO;
    return m;
}

//====================================================================
// PRUEBAS
//====================================================================
static int verificar(bool ok, const char *que) {
    if (!ok) {
        printf("calibracion_probar: FALLA en %s\n", que);
    }
    return ok ? 0 : 1;
}

int calibracion_probar(void) {
    static const struct { double x, m; int estado; } tabla[] = {
        { 0.000,    0.0, PESO_SIN_CARGA },
        { 0.868,    1.9, PESO_BAJO_RANGO },
        { 0.928,  100.0, -1 },              // en los bordes el redondeo puede
        { 0.968,  179.3, PESO_DENTRO },     // caer de un lado u otro del rango
        { 1.008,  272.0, PESO_DENTRO },
        { 1.138,  695.1, PESO_DENTRO },
        { 1.248, 1264.0, -1 },
        { 1.388, 2446.4, PESO_EXTRAPOLADO },
        { -0.05,    0.0, PESO_SIN_CARGA },
    };
    int fallas = 0;
    peso_estado_t e;

    // Ejemplo numérico del documento
    cal_sensor_t s = { .a = 0.928, .b = 1.008, .c = 1.248 };
    fallas += verificar(calibrar(&s) && s.modo == CAL_LOG, "modo log");
    fallas += verificar(fabs(s.A + 0.6565) < 1e-3 && fabs(s.B - 0.2574) < 1e-3 &&
                        fabs(s.k - 371.80) < 0.5, "A, B, k");
    for (unsigned i = 0; i < sizeof(tabla) / sizeof(tabla[0]); i++) {
        double m = peso(&s, tabla[i].x, &e);
        fallas += verificar(fabs(m - tabla[i].m) <= 0.5 &&
                            (tabla[i].estado < 0 || (int)e == tabla[i].estado), "tabla x -> peso");
    }
    peso(&s, CAL_ADC_MAX, &e);
    fallas += verificar(e == PESO_SATURADO, "saturado");

    // No creciente: se rechaza
    cal_sensor_t mala = { .a = 1.008, .b = 0.928, .c = 1.248 };
    fallas += verificar(!calibrar(&mala) && mala.modo == CAL_INVALIDO, "no creciente");
    peso(&mala, 1.0, &e);
    fallas += verificar(e == PESO_SIN_CALIBRAR, "sin calibrar");

    // r <= r_min: respaldo. Los tres puntos se cumplen igual, y por encima
    // de c sigue la pendiente del último tramo.
    cal_sensor_t resp = { .a = 0.90, .b = 0.92, .c = 1.25 };
    fallas += verificar(calibrar(&resp) && resp.modo == CAL_RESPALDO, "respaldo");
    fallas += verificar(fabs(peso(&resp, 0.45, &e) - 50.0) < 0.5, "respaldo bajo a");
    fallas += verificar(fabs(peso(&resp, 1.58, &e) - 2256.0) < 0.5, "respaldo sobre c");

    // Tres puntos exactos, con valores en cuentas, en los distintos modos
    // (k > 0, k < 0, k muy grande, sin raíz en el intervalo)
    static const double casos[][3] = {
        { 1152, 1251, 1549 }, { 2147, 2594, 2891 }, { 900, 943.5, 1192 },
        { 900, 920, 1250 }, { 100, 1000, 1010 },
    };
    for (unsigned i = 0; i < sizeof(casos) / sizeof(casos[0]); i++) {
        cal_sensor_t q = { .a = casos[i][0], .b = casos[i][1], .c = casos[i][2] };
        fallas += verificar(calibrar(&q), "calibrar caso");
        fallas += verificar(fabs(peso(&q, q.a, &e) - CAL_PESO_A) < 0.5 &&
                            fabs(peso(&q, q.b, &e) - CAL_PESO_B) < 0.5 &&
                            fabs(peso(&q, q.c, &e) - CAL_PESO_C) < 0.5, "tres puntos");
    }
    return fallas;
}
