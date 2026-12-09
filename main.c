/*
 * MÓDULO DE VEDAÇÃO (ESTAÇÃO 3 - LOTTUS SIMA / AMS)
 * Linguagem: ANSI C / C99 (Framework ESP-IDF)
 * Hardware: ESP32 + A4988 (NEMA 17) + Mini L298N (Motor DC) + INA219 (I2C)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_timer.h"

// ---------------- MAPEAMENTO DE PINOS (ESP32) ----------------
#define PIN_STEP        GPIO_NUM_14
#define PIN_DIR         GPIO_NUM_13
#define PIN_ENABLE      GPIO_NUM_27

#define PIN_DC_IN1      GPIO_NUM_25  // PWM Horário (Rosquear / Aperto)
#define PIN_DC_IN2      GPIO_NUM_26  // PWM Anti-Horário (Desrosquear / Alívio)

#define PIN_I2C_SDA     GPIO_NUM_21
#define PIN_I2C_SCL     GPIO_NUM_22

#define PIN_HOME        GPIO_NUM_34  // Input Only (Requer pull-up/down externo 10k)
#define PIN_BOTTLE      GPIO_NUM_35  // Input Only (Requer pull-up externo 10k)
#define PIN_DIR_ID      ADC1_CHANNEL_4 // GPIO 32 (Identificação via resistor DIR)

#define PIN_UART_TX     GPIO_NUM_17
#define PIN_UART_RX     GPIO_NUM_16

// ---------------- CONFIGURAÇÕES I2C / INA219 ----------------
#define I2C_PORT            I2C_NUM_0
#define INA219_ADDR         0x40
#define INA219_REG_CONFIG   0x00
#define INA219_REG_SHUNT_V  0x01
#define INA219_SHUNT_OHMS   0.1f     // Resistor R100 (0.1 Ohm) padrão do módulo

// ---------------- CONFIGURAÇÕES PWM (LEDC - PONTE H) ----------------
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_CH_IN1         LEDC_CHANNEL_0
#define LEDC_CH_IN2         LEDC_CHANNEL_1
#define LEDC_DUTY_RES       LEDC_TIMER_8_BIT // 0 a 255
#define LEDC_FREQUENCY      5000             // 5 kHz

// ---------------- ESTRUTURAS E ESTADOS ----------------
typedef enum {
    HOMING,
    IDLE,
    STOPPING,
    LOWERING,
    THREADING,   // Substitui HOLDING: rosqueamento ativo com leitura de torque
    RAISING,
    RELEASING,
    FAULT
} State;

static State state = HOMING;

// ---------------- PARÂMETROS DE CALIBRAÇÃO ----------------
static float    maxSpeedStepsPerSec  = 1000.0f;
static float    homeSpeedStepsPerSec = 400.0f;
static long     downSteps            = 13000;   // Ex: 65mm * 200 passos/mm (Fuso T8 1/8 passo)
static long     threadFollowSteps    = 600;     // Acompanhamento vertical suave da rosca (3mm)
static long     homeMaxSteps         = 20000;
static const int DIR_DOWN            = 1;

static float    targetCurrent_mA     = 420.0f;  // Limiar de torque nominal (corte de aperto)
static float    faultCurrent_mA      = 750.0f;  // Limiar de sobretorque (rosca torta/travada)
static uint32_t threadTimeoutMs      = 4000;    // Tempo máximo de rosqueamento
static uint32_t dcDutyAperto         = 210;     // ~82% PWM

static const uint32_t BOTTLE_DEBOUNCE_MS = 200;

static uint32_t tState        = 0;
static uint32_t tBottle       = 0;
static long     currentPosSteps = 0;
static uint16_t sealedCount   = 0;
static bool     manualTrigger = false;
static bool     inaOnline     = false;

// ---------------- FUNÇÕES DE TEMPO E GPIO ----------------
uint32_t get_millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void delay_us(uint32_t us) {
    esp_rom_delay_us(us);
}

bool is_home_active(void) {
    // Fim de curso NF: nível 1 (HIGH) indica acionamento ou rompimento seguro do fio
    return gpio_get_level(PIN_HOME) == 1;
}

bool is_bottle_active(void) {
    // Sensor óptico ativo em nível baixo (LOW)
    return gpio_get_level(PIN_BOTTLE) == 0;
}

// ---------------- DRIVER I2C PURO PARA INA219 ----------------
esp_err_t ina219_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000
    };
    i2c_param_config(I2C_PORT, &conf);
    i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);

    // Configura INA219 (0x399F = padrão 32V, +-320mV shunt, 12-bit contínuo)
    uint8_t cfg[3] = {INA219_REG_CONFIG, 0x39, 0x9F};
    esp_err_t err = i2c_master_write_to_device(I2C_PORT, INA219_ADDR, cfg, 3, pdMS_TO_TICKS(50));
    inaOnline = (err == ESP_OK);
    return err;
}

float ina219_read_current_mA(void) {
    if (!inaOnline) {
        return 150.0f; // Valor nominal de fallback caso sensor não esteja conectado (ex: Wokwi)
    }

    uint8_t reg = INA219_REG_SHUNT_V;
    uint8_t data[2] = {0};
    if (i2c_master_write_read_device(I2C_PORT, INA219_ADDR, &reg, 1, data, 2, pdMS_TO_TICKS(20)) != ESP_OK) {
        return 0.0f;
    }

    // Registrador Shunt Voltage tem LSB = 10 uV (0.01 mV)
    int16_t rawShunt = (int16_t)((data[0] << 8) | data[1]);
    float shuntVoltage_mV = rawShunt * 0.01f;
    float current_mA = shuntVoltage_mV / INA219_SHUNT_OHMS;

    return (current_mA < 0.0f) ? 0.0f : current_mA;
}

// ---------------- CONTROLE PWM DO MOTOR DC (MINI L298N) ----------------
void dc_motor_init(void) {
    ledc_timer_config_t timer_conf = {
        .speed_mode      = LEDC_MODE,
        .timer_num       = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz         = LEDC_FREQUENCY,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t ch1 = {
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CH_IN1,
        .timer_sel  = LEDC_TIMER,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = PIN_DC_IN1,
        .duty       = 0,
        .hpoint     = 0
    };
    ledc_channel_config(&ch1);

    ledc_channel_config_t ch2 = ch1;
    ch2.channel  = LEDC_CH_IN2;
    ch2.gpio_num = PIN_DC_IN2;
    ledc_channel_config(&ch2);
}

void set_dc_motor(uint32_t dutyCw, uint32_t dutyCcw) {
    ledc_set_duty(LEDC_MODE, LEDC_CH_IN1, dutyCw);
    ledc_update_duty(LEDC_MODE, LEDC_CH_IN1);
    ledc_set_duty(LEDC_MODE, LEDC_CH_IN2, dutyCcw);
    ledc_update_duty(LEDC_MODE, LEDC_CH_IN2);
}

void stop_dc_motor(void) {
    set_dc_motor(0, 0);
}

// ---------------- CONTROLE DO MOTOR DE PASSO (EIXO Z) ----------------
void set_state(State s) {
    state = s;
    tState = get_millis();
    printf("[ESTADO] -> %d\n", (int)s);

    if (s == HOMING) {
        gpio_set_level(PIN_ENABLE, 0); // Habilita A4988 (ativo em LOW)
    }
}

void step_motor(long steps, float speedStepsPerSec, int direction) {
    if (steps <= 0 || speedStepsPerSec <= 0) return;

    int dirValue = (direction > 0) ? 1 : 0;
    gpio_set_level(PIN_DIR, dirValue);

    uint32_t stepDelayUs = (uint32_t)(1000000.0f / (speedStepsPerSec * 2.0f));

    for (long i = 0; i < steps; i++) {
        // Intertravamento de segurança na subida
        if (direction < 0 && is_home_active()) {
            currentPosSteps = 0;
            break;
        }

        gpio_set_level(PIN_STEP, 1);
        delay_us(stepDelayUs);
        gpio_set_level(PIN_STEP, 0);
        delay_us(stepDelayUs);

        currentPosSteps += (direction > 0) ? 1 : -1;

        // Alimenta o Watchdog do FreeRTOS a cada 250 passos em movimentos longos
        if ((i % 250) == 0 && i > 0) {
            vTaskDelay(1);
        }
    }
}

// ---------------- COMUNICAÇÃO REDE LOTTUS (UART2 + VIA DIR) ----------------
uint8_t read_module_id_dir(void) {
    int raw = adc1_get_raw(PIN_DIR_ID);
    // Faixas baseadas na Tabela 1 do TCC (R_ref = 1k, Vcc = 3.3V)
    if (raw < 2400) return 0; // ~2048: Movimento
    if (raw < 3100) return 1; // ~2815: Pinça
    if (raw < 3550) return 2; // ~3377: Envase
    if (raw < 3900) return 3; // ~3723: Vedação / Injeção
    return 4;                 // ~4095: Desconectado
}

void handle_serial(void) {
    char buffer[32];
    if (fgets(buffer, sizeof(buffer), stdin) != NULL) {
        char cmd = buffer[0];
        float val = (float)atof(&buffer[1]);

        switch (cmd) {
            case 'v': maxSpeedStepsPerSec = val; break;
            case 'd': downSteps = (long)val; break;
            case 'c': targetCurrent_mA = val; break; // Ajusta corrente de torque alvo
            case 's': if (state == IDLE) manualTrigger = true; break;
            case 'h': set_state(HOMING); break;
            default: break;
        }
        printf("CFG: vel=%.0f passos=%ld torque_mA=%.0f\n",
               maxSpeedStepsPerSec, downSteps, targetCurrent_mA);
    }
}

// ---------------- CONFIGURAÇÃO INICIAL ----------------
void app_main(void) {
    // Saídas do A4988
    gpio_reset_pin(PIN_STEP);
    gpio_set_direction(PIN_STEP, GPIO_MODE_OUTPUT);
    gpio_reset_pin(PIN_DIR);
    gpio_set_direction(PIN_DIR, GPIO_MODE_OUTPUT);
    gpio_reset_pin(PIN_ENABLE);
    gpio_set_direction(PIN_ENABLE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_ENABLE, 0);

    // Entradas dos sensores (GPIO 34 e 35 são Input Only -> requerem resistor externo)
    gpio_reset_pin(PIN_HOME);
    gpio_set_direction(PIN_HOME, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_HOME, GPIO_FLOATING);

    gpio_reset_pin(PIN_BOTTLE);
    gpio_set_direction(PIN_BOTTLE, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_BOTTLE, GPIO_FLOATING);

    // ADC para identificação modular (via DIR)
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(PIN_DIR_ID, ADC_ATTEN_DB_11);

    // Inicializa periféricos
    dc_motor_init();
    stop_dc_motor();

    if (ina219_init() == ESP_OK) {
        printf("[INIT] INA219 conectado via I2C (0x40).\n");
    } else {
        printf("[AVISO] INA219 nao detectado. Usando modo fallback.\n");
    }

    // UART2 para comunicação com o Mestre LOTTUS SIMA
    uart_config_t uart_cfg = {
        .baud_rate = 19200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(UART_NUM_2, &uart_cfg);
    uart_set_pin(UART_NUM_2, PIN_UART_TX, PIN_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_2, 256, 0, 0, NULL, 0);

    printf("[INIT] Estacao 3 (Vedacao) pronta. ID Modulo DIR: %d\n", read_module_id_dir());
    set_state(HOMING);

    // ---------------- LOOP PRINCIPAL ----------------
    while (1) {
        handle_serial();
        float current_mA = ina219_read_current_mA();

        switch (state) {
            case HOMING: {
                long stepsTaken = 0;
                while (!is_home_active()) {
                    step_motor(1, homeSpeedStepsPerSec, -DIR_DOWN);
                    stepsTaken++;
                    if ((stepsTaken % 200) == 0) vTaskDelay(1);
                    if (stepsTaken > homeMaxSteps) {
                        printf("[FALHA] Fim de curso Z nao encontrado!\n");
                        set_state(FAULT);
                        break;
                    }
                }
                if (state != FAULT) {
                    currentPosSteps = 0;
                    printf("[HOMING] Eixo Z zerado.\n");
                    set_state(IDLE);
                }
                break;
            }

            case IDLE:
                stop_dc_motor();
                if (is_bottle_active()) {
                    if (tBottle == 0) tBottle = get_millis();
                    if (get_millis() - tBottle > BOTTLE_DEBOUNCE_MS) {
                        tBottle = 0;
                        set_state(STOPPING);
                    }
                } else {
                    tBottle = 0;
                }

                if (manualTrigger) {
                    manualTrigger = false;
                    set_state(STOPPING);
                }
                break;

            case STOPPING:
                if (get_millis() - tState > 300) {
                    set_state(LOWERING);
                }
                break;

            case LOWERING:
                step_motor(downSteps, maxSpeedStepsPerSec, DIR_DOWN);
                set_state(THREADING);
                break;

            case THREADING: {
                // Liga motor DC no sentido de aperto
                set_dc_motor(dcDutyAperto, 0);

                // Acompanha suavemente a descida da rosca enquanto gira
                if (currentPosSteps < (downSteps + threadFollowSteps)) {
                    step_motor(2, 300.0f, DIR_DOWN);
                }

                // 1. Verifica sobretorque crítico (tampa torta / travamento)
                if (current_mA >= faultCurrent_mA) {
                    stop_dc_motor();
                    printf("[ERRO] Sobretorque critico: %.1f mA! Aliviando...\n", current_mA);
                    set_dc_motor(0, 180); // Reverte 200ms para destravar mandril
                    vTaskDelay(pdMS_TO_TICKS(200));
                    stop_dc_motor();
                    set_state(RAISING);
                    break;
                }

                // 2. Verifica torque alvo atingido (ignora primeiros 400ms de pico de partida)
                if ((get_millis() - tState > 400) && (current_mA >= targetCurrent_mA)) {
                    stop_dc_motor();
                    sealedCount++;
                    printf("[OK] Torque atingido (%.1f mA). Total vedados: %u\n", current_mA, sealedCount);
                    set_state(RAISING);
                    break;
                }

                // 3. Timeout de segurança (frasco sem tampa)
                if (get_millis() - tState >= threadTimeoutMs) {
                    stop_dc_motor();
                    printf("[AVISO] Timeout rosqueamento (sem tampa). Recuando...\n");
                    set_state(RAISING);
                }
                break;
            }

            case RAISING:
                step_motor(currentPosSteps, maxSpeedStepsPerSec, -DIR_DOWN);
                set_state(RELEASING);
                break;

            case RELEASING:
                if (!is_bottle_active() && (get_millis() - tState > 500)) {
                    set_state(IDLE);
                }
                if (get_millis() - tState > 5000) {
                    set_state(IDLE);
                }
                break;

            case FAULT:
                stop_dc_motor();
                gpio_set_level(PIN_ENABLE, 1); // Desabilita driver A4988
                break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
