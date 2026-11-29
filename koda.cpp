#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"

// Sensor & Actuator Pins
constexpr uint PIN_MQ9_ADC     = 26; // ADC0
constexpr uint PIN_MQ9_DOUT    = 16; // Digital threshold pin
constexpr uint PIN_DHT22       = 15; // DHT22 data pin
constexpr uint PIN_LED_SAFE    = 14; // Green LED
constexpr uint PIN_LED_ALARM   = 13; // Red LED
constexpr uint PIN_BUZZER      = 12; // Piezo buzzer
constexpr uint PIN_RELAY_GAS   = 17; // Gas valve relay (1 = ON/OPEN, 0 = CUTOFF)
constexpr uint PIN_RELAY_POWER = 18; // Main power relay (1 = ON, 0 = CUTOFF)
constexpr uint PIN_RESET       = 22; // Reset button (to GND when pressed)

// UART0 for ESP32-S3 Edge/Voice Node communication
#define UART_ESP uart0
constexpr uint UART_BAUD_RATE  = 115200;
constexpr uint PIN_UART_TX     = 0;  // GP0 -> ESP32-S3 RX
constexpr uint PIN_UART_RX     = 1;  // GP1 <- ESP32-S3 TX

// Safety Thresholds & 10 Hz Sampling Config
constexpr uint16_t GAS_ADC_THRESHOLD   = 2800; // 0..4095
constexpr float    TEMP_HIGH_THRESHOLD = 50.0f; // Celsius
constexpr size_t   MA_WINDOW           = 10;    // 10 samples @ 10 Hz = 1.0 s moving average
constexpr uint8_t  CONFIRM_TICKS_REQ   = 10;    // 10 ticks @ 10 Hz = 1.0 s hazard confirmation

struct DhtReading {
    bool valid;
    float temperature_c;
    float humidity_rh;
};

static DhtReading read_dht22(uint pin) {
    uint8_t data[5] = {0, 0, 0, 0, 0};

    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
    sleep_ms(18);
    gpio_put(pin, 1);
    sleep_us(30);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);

    uint32_t guard = 0;
    while (gpio_get(pin) == 1) { if (++guard > 200) return {false, 0.0f, 0.0f}; sleep_us(1); }
    guard = 0;
    while (gpio_get(pin) == 0) { if (++guard > 200) return {false, 0.0f, 0.0f}; sleep_us(1); }
    guard = 0;
    while (gpio_get(pin) == 1) { if (++guard > 200) return {false, 0.0f, 0.0f}; sleep_us(1); }

    for (int bit = 0; bit < 40; ++bit) {
        guard = 0;
        while (gpio_get(pin) == 0) { if (++guard > 150) return {false, 0.0f, 0.0f}; sleep_us(1); }

        uint32_t high_us = 0;
        while (gpio_get(pin) == 1) { if (++high_us > 200) return {false, 0.0f, 0.0f}; sleep_us(1); }

        uint8_t byte_idx = static_cast<uint8_t>(bit / 8);
        data[byte_idx] <<= 1;
        if (high_us > 45) data[byte_idx] |= 1;
    }

    uint8_t checksum = static_cast<uint8_t>(data[0] + data[1] + data[2] + data[3]);
    if (checksum != data[4]) return {false, 0.0f, 0.0f};

    uint16_t raw_hum = static_cast<uint16_t>((data[0] << 8) | data[1]);
    uint16_t raw_tmp = static_cast<uint16_t>((data[2] << 8) | data[3]);

    float humidity = raw_hum / 10.0f;
    float temperature = (raw_tmp & 0x8000) ? -((raw_tmp & 0x7FFF) / 10.0f) : (raw_tmp / 10.0f);
    return {true, temperature, humidity};
}

static void init_out_pin(uint pin, bool initial_state) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, initial_state ? 1 : 0);
}

// ---- Framed UART protocol (see docs/uart_spec.md) ----
static int      last_seq = -1;
static char     last_reply[80] = "";
static uint32_t last_hb_ms = 0;

static uint8_t crc8(const char *s, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= static_cast<uint8_t>(s[i]);
        for (int b = 0; b < 8; ++b)
            c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x07) : static_cast<uint8_t>(c << 1);
    }
    return c;
}

static void send_frame(unsigned seq, const char *type, const char *payload) {
    char body[48];
    snprintf(body, sizeof(body), "%u,%s,%s", seq, type, payload);
    snprintf(last_reply, sizeof(last_reply), "$%s*%02X\n", body,
             crc8(body, strlen(body)));
    uart_puts(UART_ESP, last_reply);
}

static void handle_frame(const char *line, bool &gas_cut, bool &pwr_cut, bool hazard) {
    const char *star = strrchr(line, '*');
    if (line[0] != '$' || star == nullptr || strlen(star) != 3) return;

    char *end;
    unsigned long crc_rx = strtoul(star + 1, &end, 16);
    if (*end != '\0') return;

    size_t n = static_cast<size_t>(star - (line + 1));
    if (crc8(line + 1, n) != crc_rx) {
        printf("[UART RX] Bad CRC, frame dropped\n");
        return;
    }

    char body[56];
    if (n >= sizeof(body)) return;
    memcpy(body, line + 1, n);
    body[n] = '\0';

    char *c1 = strchr(body, ',');
    if (c1 == nullptr) return;
    *c1 = '\0';
    char *type = c1 + 1;

    char *c2 = strchr(type, ',');
    if (c2 == nullptr) return;
    *c2 = '\0';
    char *payload = c2 + 1;

    long seq = strtol(body, &end, 10);
    if (*end != '\0' || seq < 0 || seq > 255) return;

    if (strcmp(type, "HB") == 0) {
        last_hb_ms = to_ms_since_boot(get_absolute_time());
        return;
    }

    // Repeated seq: resend the earlier reply, do not apply the command again
    if (seq == last_seq) {
        uart_puts(UART_ESP, last_reply);
        return;
    }
    last_seq = static_cast<int>(seq);

    if (strcmp(type, "CMD") == 0) {
        if (strcmp(payload, "CUT_GAS") == 0) {
            gas_cut = true;
            send_frame(seq, "ACK", payload);
        } else if (strcmp(payload, "CUT_PWR") == 0) {
            pwr_cut = true;
            send_frame(seq, "ACK", payload);
        } else if (strcmp(payload, "RESTORE") == 0) {
            if (hazard) {
                send_frame(seq, "REFUSED", "HAZARD");
            } else {
                gas_cut = false;
                pwr_cut = false;
                send_frame(seq, "ACK", payload);
            }
        } else {
            send_frame(seq, "REFUSED", "UNKNOWN");
        }
    } else if (strcmp(type, "STATUS") == 0) {
        send_frame(seq, "STATUS", hazard ? "HAZARD" : "NORMAL");
    }
}

int main() {
    stdio_init_all();
    sleep_ms(1500);

    uart_init(UART_ESP, UART_BAUD_RATE);
    gpio_set_function(PIN_UART_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_UART_RX, GPIO_FUNC_UART);

    if (watchdog_caused_reboot()) {
        printf("[KODA] Recovered from Watchdog reboot!\n");
    }
    printf("[KODA] Safety node initialized (10 Hz MA + 1s Confirm + Latch + Framed UART).\n");

    // Outputs: Safe state on boot
    init_out_pin(PIN_LED_SAFE, true);
    init_out_pin(PIN_LED_ALARM, false);
    init_out_pin(PIN_BUZZER, false);
    init_out_pin(PIN_RELAY_GAS, true);
    init_out_pin(PIN_RELAY_POWER, true);

    gpio_init(PIN_RESET);
    gpio_set_dir(PIN_RESET, GPIO_IN);
    gpio_pull_up(PIN_RESET);

    bool manual_gas_cut   = false;
    bool manual_power_cut = false;

    gpio_init(PIN_DHT22);
    gpio_set_dir(PIN_DHT22, GPIO_IN);
    gpio_pull_up(PIN_DHT22);

    gpio_init(PIN_MQ9_DOUT);
    gpio_set_dir(PIN_MQ9_DOUT, GPIO_IN);
    gpio_pull_up(PIN_MQ9_DOUT);

    adc_init();
    adc_gpio_init(PIN_MQ9_ADC);
    adc_select_input(0);

    // Pre-fill 1-second moving average buffer with initial ADC reading
    uint16_t gas_buf[MA_WINDOW];
    uint32_t gas_sum = 0;
    size_t   gas_idx = 0;
    uint16_t init_adc = adc_read();
    for (size_t i = 0; i < MA_WINDOW; ++i) {
        gas_buf[i] = init_adc;
        gas_sum += init_adc;
    }

    watchdog_enable(2000, 1);

    char rx_line[64];
    size_t rx_len = 0;
    char uart_msg[112];

    DhtReading last_dht = {false, 0.0f, 0.0f};
    uint8_t confirm_ticks = 0;
    uint8_t tick_10hz     = 0;
    bool last_any_hazard  = false;
    bool hazard_latched   = false;
    bool link_was_ok      = true;

    while (true) {
        watchdog_update();

        // 1. Poll incoming UART commands at 10 Hz (fast <=100ms response for 200ms ESP retry)
        while (uart_is_readable(UART_ESP)) {
            char c = uart_getc(UART_ESP);
            if (c == '\n' || c == '\r') {
                if (rx_len > 0) {
                    rx_line[rx_len] = '\0';
                    printf("[UART RX RAW] %s\n", rx_line);
                    if (rx_line[0] == '$') {
                        handle_frame(rx_line, manual_gas_cut, manual_power_cut, last_any_hazard);
                    } else if (strcmp(rx_line, "CMD:CUT_GAS") == 0) {
                        manual_gas_cut = true;
                        uart_puts(UART_ESP, "ACK:CUT_GAS\n");
                    } else if (strcmp(rx_line, "CMD:CUT_PWR") == 0) {
                        manual_power_cut = true;
                        uart_puts(UART_ESP, "ACK:CUT_PWR\n");
                    } else if (strcmp(rx_line, "CMD:RESTORE") == 0) {
                        manual_gas_cut = false;
                        manual_power_cut = false;
                        uart_puts(UART_ESP, "ACK:RESTORE\n");
                    }
                    rx_len = 0;
                }
            } else if (rx_len < sizeof(rx_line) - 1) {
                rx_line[rx_len++] = c;
            }
        }

        // 2. Once per second (every 10 ticks): read DHT22 & send Heartbeat
        if (tick_10hz == 0) {
            last_dht = read_dht22(PIN_DHT22);

            uart_puts(UART_ESP, "$0,HB,*12\n");
            bool link_ok = (to_ms_since_boot(get_absolute_time()) - last_hb_ms) < 3000;
            if (link_ok != link_was_ok) {
                printf(link_ok ? "[LINK] OK\n" : "[LINK] LOST\n");
                link_was_ok = link_ok;
            }
        }

        // 3. 10 Hz MQ-9 sampling & 1.0 s moving average
        uint16_t raw_sample = adc_read();
        gas_sum -= gas_buf[gas_idx];
        gas_buf[gas_idx] = raw_sample;
        gas_sum += raw_sample;
        gas_idx = (gas_idx + 1) % MA_WINDOW;
        uint16_t gas_avg = static_cast<uint16_t>(gas_sum / MA_WINDOW);

        bool gas_dout_low = (gpio_get(PIN_MQ9_DOUT) == 0);
        bool gas_raw_hazard  = gas_dout_low || (gas_avg >= GAS_ADC_THRESHOLD);
        bool temp_raw_hazard = last_dht.valid && (last_dht.temperature_c >= TEMP_HIGH_THRESHOLD);
        bool raw_hazard      = gas_raw_hazard || temp_raw_hazard;

        // 4. 1.0 s confirmation window (10 consecutive 100ms ticks) & Latch
        if (raw_hazard) {
            if (confirm_ticks < CONFIRM_TICKS_REQ) confirm_ticks++;
        } else {
            confirm_ticks = 0;
        }

        bool confirmed_hazard = (confirm_ticks >= CONFIRM_TICKS_REQ);
        if (confirmed_hazard) {
            hazard_latched = true;
        }
        if (hazard_latched && !raw_hazard && gpio_get(PIN_RESET) == 0) {
            hazard_latched = false;
        }

        bool any_hazard = hazard_latched;
        last_any_hazard = any_hazard;

        // 5. Drive relays & indicators immediately (100ms responsiveness)
        bool gas_relay_on   = (!confirmed_hazard) && (!manual_gas_cut) && (!hazard_latched);
        bool power_relay_on = (!any_hazard) && (!manual_power_cut);

        gpio_put(PIN_RELAY_GAS, gas_relay_on ? 1 : 0);
        gpio_put(PIN_RELAY_POWER, power_relay_on ? 1 : 0);

        if (any_hazard) {
            gpio_put(PIN_LED_SAFE, 0);
            gpio_put(PIN_LED_ALARM, 1);
            gpio_put(PIN_BUZZER, 1);
        } else {
            gpio_put(PIN_LED_SAFE, 1);
            gpio_put(PIN_LED_ALARM, 0);
            gpio_put(PIN_BUZZER, 0);
        }

        // 6. Once per second (every 10 ticks): transmit telemetry & log status
        if (tick_10hz == 0) {
            if (any_hazard) {
                const char* reason = (gas_raw_hazard && temp_raw_hazard) ? "GAS+TEMP"
                                   : (gas_raw_hazard ? "GAS" : "TEMP");
                snprintf(uart_msg, sizeof(uart_msg),
                         "ALERT:%s|ADC_AVG=%u|T=%.1f|H=%.1f|GAS_RLY=%d|PWR_RLY=%d\n",
                         reason, gas_avg,
                         last_dht.valid ? last_dht.temperature_c : -1.0f,
                         last_dht.valid ? last_dht.humidity_rh : -1.0f,
                         gas_relay_on ? 1 : 0, power_relay_on ? 1 : 0);
                uart_puts(UART_ESP, uart_msg);
                printf("[ALARM:%s] GasRly=%s PwrRly=%s | AvgADC=%u | Temp=%.1fC Hum=%.1f%%\n",
                       reason,
                       gas_relay_on ? "ON" : "CUT",
                       power_relay_on ? "ON" : "CUT",
                       gas_avg,
                       last_dht.valid ? last_dht.temperature_c : -1.0f,
                       last_dht.valid ? last_dht.humidity_rh : -1.0f);
            } else {
                snprintf(uart_msg, sizeof(uart_msg),
                         "SAFE|ADC_AVG=%u|T=%.1f|H=%.1f|GAS_RLY=%d|PWR_RLY=%d\n",
                         gas_avg,
                         last_dht.valid ? last_dht.temperature_c : -1.0f,
                         last_dht.valid ? last_dht.humidity_rh : -1.0f,
                         gas_relay_on ? 1 : 0, power_relay_on ? 1 : 0);
                uart_puts(UART_ESP, uart_msg);
                printf("[SAFE] GasRly=%s PwrRly=%s | AvgADC=%u | Temp=%.1fC Hum=%.1f%%\n",
                       gas_relay_on ? "ON" : "CUT",
                       power_relay_on ? "ON" : "CUT",
                       gas_avg,
                       last_dht.valid ? last_dht.temperature_c : -1.0f,
                       last_dht.valid ? last_dht.humidity_rh : -1.0f);
            }
        }

        tick_10hz = (tick_10hz + 1) % 10;
        sleep_ms(100);
    }
}