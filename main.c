#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/ledc.h"
#include "driver/uart.h"

// --- Definiciones de Hardware ---
#define UART_PORT_NUM      UART_NUM_0
#define ADC_READ_PERIOD_US 1000
#define BOMBILLO           22
#define LED_PW             23
#define IN1                18
#define IN2                5
#define IN3                17
#define IN4                16

// Globales para el control del motor
volatile bool direccion_motor = 0; // 0: Horario, 1: Antihorario
adc_oneshot_unit_handle_t adc_handle;

// Matriz de secuencia Half-Step (8 estados)
const uint8_t secuencia_motor[8][4] = {
    {1, 0, 1, 0}, {1, 0, 0, 0}, {1, 0, 0, 1}, {0, 0, 0, 1},
    {0, 1, 0, 1}, {0, 1, 0, 0}, {0, 1, 1, 0}, {0, 0, 1, 0}
};

// Función para ejecutar un paso físico
void ejecutar_paso_motor(bool dir) {
    static int indice_paso = 0;
    indice_paso = (dir == 0) ? (indice_paso + 1) % 8 : (indice_paso - 1 + 8) % 8;

    gpio_set_level(IN1, secuencia_motor[indice_paso][0]);
    gpio_set_level(IN2, secuencia_motor[indice_paso][1]);
    gpio_set_level(IN3, secuencia_motor[indice_paso][2]);
    gpio_set_level(IN4, secuencia_motor[indice_paso][3]);
}

// ISR del Timer para el motor
static bool IRAM_ATTR on_motor_timer_alarm(void *arg) {
    ejecutar_paso_motor(direccion_motor);
    return false;
}

// --- Inicialización de Periféricos ---

void iniciar_uart() {
    uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    uart_param_config(UART_PORT_NUM, &uart_cfg);
    uart_driver_install(UART_PORT_NUM, 1024, 1024, 0, NULL, 0);
}

void configurar_hw() {
    // GPIOs de salida
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BOMBILLO) | (1ULL << IN1) |
                        (1ULL << IN2) | (1ULL << IN3) | (1ULL << IN4),
        .mode = GPIO_MODE_OUTPUT
    };
    gpio_config(&io_conf);

    // ADC para LDR (CH6) y LM35 (CH7)
    adc_oneshot_unit_init_cfg_t init_config = { .unit_id = ADC_UNIT_1 };
    adc_oneshot_new_unit(&init_config, &adc_handle);
    adc_oneshot_chan_cfg_t chan_cfg = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN_DB_12 };
    adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_6, &chan_cfg);
    adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_7, &chan_cfg);

    // PWM para el LED de potencia
    ledc_timer_config_t ledc_tim = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_12_BIT,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_tim);
    ledc_channel_config_t ledc_ch = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .gpio_num = LED_PW,
        .duty = 0
    };
    ledc_channel_config(&ledc_ch);
}

// --- Bucle Principal ---

void app_main(void) {
    iniciar_uart();
    configurar_hw();

    // Timers de sistema
    timer_config_t sys_tim_cfg = { .divider = 80, .counter_dir = TIMER_COUNT_UP, .auto_reload = false };
    timer_init(TIMER_GROUP_0, TIMER_0, &sys_tim_cfg); 
    timer_init(TIMER_GROUP_0, TIMER_1, &sys_tim_cfg); 
    timer_start(TIMER_GROUP_0, TIMER_0);
    timer_start(TIMER_GROUP_0, TIMER_1);

    // Timer para interrupción de motor
    timer_config_t motor_tim_cfg = { .divider = 80, .counter_dir = TIMER_COUNT_UP, .alarm_en = TIMER_ALARM_EN, .auto_reload = true };
    timer_init(TIMER_GROUP_1, TIMER_0, &motor_tim_cfg);
    timer_set_alarm_value(TIMER_GROUP_1, TIMER_0, 1000000);
    timer_isr_callback_add(TIMER_GROUP_1, TIMER_0, on_motor_timer_alarm, NULL, 0);
    timer_start(TIMER_GROUP_1, TIMER_0);

    // Variables de control en español
    int raw_ldr = 0, raw_lm35 = 0;
    int temp_objetivo = 0, temp_actual = 0, porcentaje_luz = 0;
    int velocidad_motor = 100;
    int ultima_velocidad = -1;
    uint64_t ticks_actuales = 0, ultimo_reporte = 0, ultimo_muestreo = 0;

    printf("\nSistema Iniciado. Ingrese Temp deseada en °C:\n");

    while (1) {
        timer_get_counter_value(TIMER_GROUP_0, TIMER_0, &ticks_actuales);
        timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &ultimo_muestreo);

        // Muestreo ADC cada 1ms
        if (ultimo_muestreo >= ADC_READ_PERIOD_US) {
            adc_oneshot_read(adc_handle, ADC_CHANNEL_6, &raw_ldr);
            adc_oneshot_read(adc_handle, ADC_CHANNEL_7, &raw_lm35);
            porcentaje_luz = (raw_ldr * 100) / 4095;
            temp_actual = (raw_lm35 * 330) / 4095;
            timer_set_counter_value(TIMER_GROUP_0, TIMER_1, 0);
        }

        // Control de Iluminación (PWM)
        int potencia_brillo = 0;
        if      (porcentaje_luz <= 20) potencia_brillo = 100;
        else if (porcentaje_luz <= 30) potencia_brillo = 80;
        else if (porcentaje_luz <= 40) potencia_brillo = 60;
        else if (porcentaje_luz <= 60) potencia_brillo = 50;
        else if (porcentaje_luz <= 80) potencia_brillo = 30;

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (potencia_brillo * 4095) / 100);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        // Lectura de comandos UART
        uint8_t car;
        static char buffer_rx[16];
        static int i_rx = 0;
        if (uart_read_bytes(UART_PORT_NUM, &car, 1, 0) > 0) {
            if (car == '\n' || car == '\r') {
                buffer_rx[i_rx] = '\0';
                int num = atoi(buffer_rx);
                if (num > 0 && num < 100) temp_objetivo = num;
                i_rx = 0;
            } else if (i_rx < sizeof(buffer_rx) - 1) {
                buffer_rx[i_rx++] = car;
            }
        }

        // Lógica Térmica (Bombillo y Motor)
        if (temp_actual >= temp_objetivo - 1 && temp_actual <= temp_objetivo + 1) {
            gpio_set_level(BOMBILLO, 0);
            velocidad_motor = 0; // Apagar motor
            gpio_set_level(IN1, 0); gpio_set_level(IN2, 0);
            gpio_set_level(IN3, 0); gpio_set_level(IN4, 0);
        } else if (temp_actual < temp_objetivo - 1) {
            gpio_set_level(BOMBILLO, 1);
            velocidad_motor = 100; direccion_motor = 0; // Calentar
        } else {
            gpio_set_level(BOMBILLO, 0);
            direccion_motor = 1; // Enfriar
            if      (temp_actual <= temp_objetivo + 3) velocidad_motor = 100;
            else if (temp_actual <= temp_objetivo + 5) velocidad_motor = 300;
            else                                       velocidad_motor = 600;
        }

        // Actualización de frecuencia del Timer
        if (velocidad_motor != ultima_velocidad) {
            timer_disable_intr(TIMER_GROUP_1, TIMER_0);
            if (velocidad_motor > 0) {
                uint64_t valor_alarma = 1000000 / (velocidad_motor * 2);
                timer_pause(TIMER_GROUP_1, TIMER_0);
                timer_set_counter_value(TIMER_GROUP_1, TIMER_0, 0);
                timer_set_alarm_value(TIMER_GROUP_1, TIMER_0, valor_alarma);
                timer_start(TIMER_GROUP_1, TIMER_0);
                timer_enable_intr(TIMER_GROUP_1, TIMER_0);
            } else {
                timer_pause(TIMER_GROUP_1, TIMER_0);
            }
            ultima_velocidad = velocidad_motor;
        }

        // Reporte serial cada 2 segundos
        if (ticks_actuales - ultimo_reporte >= 2000000) {
            printf("Consigna: %d C | Actual: %d C | Luz: %d%%\n", temp_objetivo, temp_actual, porcentaje_luz);
            ultimo_reporte = ticks_actuales;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
