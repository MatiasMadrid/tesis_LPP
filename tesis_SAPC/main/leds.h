#pragma once

#include <stdbool.h>
#include <stdint.h>

// LEDs del módulo de la cama: LED RGB de estado (ánodo común) y barra LED
// direccionable (WS2812) de criticidad.

#define LED_PIN_ROJO    41
// Verde y azul según cómo quedó cableado el LED (al revés de lo previsto)
#define LED_PIN_VERDE   42
#define LED_PIN_AZUL    2
#define LED_ANODO_COMUN 1       // 1 = la pata común va a 3V3; 0 = va a GND
#define LED_PIN_BARRA   40
#define LED_BARRA_N     8       // LEDs de la barra
#define LED_BARRA_BRILLO 40     // 0 a 255

// Configura los pines y apaga todo. Si la barra falla, el resto sigue andando.
void leds_iniciar(void);

// LED RGB: prende o apaga cada color
void leds_rgb(bool rojo, bool verde, bool azul);

// Barra: prende los primeros n LEDs del color indicado y apaga los demás.
// r, g, b: 0 a 255 (se escalan con LED_BARRA_BRILLO)
void leds_barra(int n, uint8_t r, uint8_t g, uint8_t b);
