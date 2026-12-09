# LOTTUS SIMA / AMS — Estação 3: Módulo de Vedação Automatizado

Firmware embarcado desenvolvido em **ANSI C (ESP-IDF)** para o controle do subsistema de vedação do projeto **LOTTUS SIMA (Sistema Industrial Modular Adaptável)** — TCC do curso Técnico em Eletroeletrônica (**SENAI de Jandira**, 2026).

## ⚙️ Arquitetura de Hardware
* **Microcontrolador:** ESP32
* **Eixo Vertical (Z):** Motor de passo NEMA 17 + Driver A4988 + Fuso Trapezoidal T8 (estrutura *cantilever*)
* **Eixo de Rosqueamento ($\theta$):** Motor DC 12V com caixa de redução + Mini Driver Ponte H (L298N)
* **Controle de Torque:** Sensor de corrente I²C **INA219** (malha fechada por monitoramento de corrente)
* **Sensores:** Fim de curso NF (Home Z) e Sensor Óptico Reflexivo (presença de frasco)
* **Rede Modular:** Comunicação UART2 e identificação automática via divisor de tensão na via `DIR`

## 📌 Mapeamento de Pinos (ESP32)
| Função | Pino / Protocolo | GPIO |
| :--- | :--- | :---: |
| Driver A4988 (`STEP` / `DIR` / `ENABLE`) | Saída Digital | `14` / `13` / `27` |
| Mini Ponte H (`IN1` / `IN2`) | PWM (LEDC) | `25` / `26` |
| Sensor INA219 (`SDA` / `SCL`) | I²C (`0x40`) | `21` / `22` |
| Fim de Curso Home Z / Sensor Óptico | Input Only (Pull-up/down ext.) | `34` / `35` |
| Identificação Modular (`DIR`) | ADC1_CH4 | `32` |
| Barramento LOTTUS (`TX` / `RX`) | UART2 (19200 bps) | `17` / `16` |

## 🔄 Máquina de Estados Finitos (FSM)
1. `HOMING`: Referenciamento automático no topo do eixo Z.
2. `IDLE`: Aguarda detecção do frasco pelo sensor óptico (com *debounce*).
3. `STOPPING`: Acomodação mecânica do *carrier*.
4. `LOWERING`: Descida controlada até o gargalo do frasco.
5. `THREADING`: Acionamento PWM do motor DC com acompanhamento de passo e corte por limiar de corrente (`INA219`), incluindo proteção contra sobretorque e *timeout*.
6. `RAISING` / `RELEASING`: Retração para vão livre (*clearance*) e liberação do frasco.
