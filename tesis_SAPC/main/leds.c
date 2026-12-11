#include "driver/gpio.h"
#include "esp_log.h"
#include "led_strip.h"
#include "leds.h"

static const char *TAG = "leds";

static led_strip_handle_t s_barra = NULL;

void leds_iniciar(void) {
    const gpio_num_t pines[] = {LED_PIN_ROJO, LED_PIN_VERDE, LED_PIN_AZUL};
    for (int i = 0; i < 3; i++) {
        gpio_reset_pin(pines[i]);
        gpio_set_level(pines[i], LED_ANODO_COMUN);      // apagado
        gpio_set_direction(pines[i], GPIO_MODE_OUTPUT);
    }

    led_strip_config_t tira = {
        .strip_gpio_num = LED_PIN_BARRA,
        .max_leds = LED_BARRA_N,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    // Con DMA: si no, el Wi-Fi puede demorar las interrupciones y se ven destellos
    led_strip_rmt_config_t rmt = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 1024,
        .flags.with_dma = true,
    };
    esp_err_t err = led_strip_new_rmt_device(&tira, &rmt, &s_barra);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar la barra LED: %s", esp_err_to_name(err));
        s_barra = NULL;
        return;
    }
    led_strip_clear(s_barra);
    ESP_LOGI(TAG, "Barra LED iniciada: GPIO %d, %d LEDs", LED_PIN_BARRA, LED_BARRA_N);
}

void leds_rgb(bool rojo, bool verde, bool azul) {
    // Ánodo común: cada color se prende con el pin en 0
    gpio_set_level(LED_PIN_ROJO, rojo != LED_ANODO_COMUN);
    gpio_set_level(LED_PIN_VERDE, verde != LED_ANODO_COMUN);
    gpio_set_level(LED_PIN_AZUL, azul != LED_ANODO_COMUN);
}

void leds_barra(int n, uint8_t r, uint8_t g, uint8_t b) {
    if (s_barra == NULL) {
        return;
    }
    for (int i = 0; i < LED_BARRA_N; i++) {
        int k = (i < n) ? LED_BARRA_BRILLO : 0;
        led_strip_set_pixel(s_barra, i, r * k / 255, g * k / 255, b * k / 255);
    }
    led_strip_refresh(s_barra);
}
