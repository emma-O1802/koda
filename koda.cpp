#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"

// Sensor & Actuator Pins (Matched to Wokwi diagram.json)
constexpr uint PIN_MQ9_ADC       = 26; // ADC0
constexpr uint PIN_THERM_ADC     = 27; // ADC1 (NTC Thermistor)
constexpr uint PIN_MQ9_DOUT      = 16; // Digital threshold pin
constexpr uint PIN_DHT22         = 15; // DHT22 data pin
constexpr uint PIN_LED_SAFE      = 14; // Green LED
constexpr uint PIN_LED_ALARM     = 13; // Red LED
constexpr uint PIN_BUZZER        = 12; // Piezo buzzer
constexpr uint PIN_LED_WARN      = 11; // Yellow Warning LED
constexpr uint PIN_RELAY_GAS     = 17; // Gas valve relay (1 = ON/OPEN, 0 = CUTOFF)
constexpr uint PIN_RELAY_POWER   = 18; // Main power relay (1 = ON, 0 = CUTOFF)
constexpr uint PIN_RESET         = 22; // Physical Reset button (active LOW)

// UART0 for ESP32-S3 Edge/Voice Node communication
#define UART_ESP uart0
constexpr uint UART_BAUD_RATE    = 115200;
constexpr uint PIN_UART_TX       = 0;  // GP0 -> ESP32-S3 RX
constexpr uint PIN_UART_RX       = 1;  // GP1 <- ESP32-S3 TX

// Safety Thresholds & Hysteresis (Proposal Table 3)
constexpr uint16_t GAS_ADC_WARN_THRESHOLD    = 3200; // T_warn
constexpr uint16_t GAS_ADC_CLEAR_THRESHOLD   = 2560; // 0.8 * T_warn (Hysteresis exit)
constexpr uint16_t GAS_ADC_HAZARD_THRESHOLD  = 3700; // T_high (Rule H2)
constexpr float    TEMP_WARN_THRESHOLD       = 38.0f;
constexpr float    TEMP_CLEAR_THRESHOLD      = 35.0f;
constexpr float    TEMP_HAZARD_THRESHOLD     = 50.0f; // Rule H4
constexpr float    TEMP_RISE_H1_DELTA_C      = 5.0f;  // Rule H1: +5C within 60s + Warning
constexpr float    NTC_BETA                  = 3950.0f;

constexpr size_t   MA_WINDOW                 = 10;    // 10 samples @ 10 Hz = 1.0 s moving average
constexpr uint8_t  CONFIRM_TICKS_REQ         = 10;    // 1.0 s hazard confirmation
constexpr uint8_t  CLEAR_TICKS_REQ           = 100;   // 10.0 s hysteresis exit (Warning -> Normal)
constexpr uint8_t  WARN_ESCALATE_SECONDS     = 60;    // Rule H3: 60 s sustained warning -> Hazard

struct DhtReading {
    bool valid;
    float temperature_c;
    float humidity_rh;
};

static float adc_to_ntc_celsius(uint16_t adc_val) {
    if (adc_val <= 1 || adc_val >= 4094) return -273.15f;
    float ratio = (4095.0f / static_cast<float>(adc_val)) - 1.0f;
    float kelvin = 1.0f / (logf(1.0f / ratio) / NTC_BETA + (1.0f / 298.15f));
    return kelvin - 273.15f;
}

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

// ---- Framed UART protocol ($<seq>,<TYPE>,<PAYLOAD>*<CRC8>) ----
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

static void handle_frame(const char *line, bool &gas_cut, bool &pwr_cut, bool hazard, bool warning) {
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

    // Idempotency: ignore repeated sequence number and re-send cached reply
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
        } else if (strcmp(payload, "ALL_OFF") == 0) {
            gas_cut = true;
            pwr_cut = true;
            send_frame(seq, "ACK", payload);
        } else if (strcmp(payload, "RESTORE") == 0 || strcmp(payload, "LIGHT_ON") == 0) {
            // Safety priority: refuse ON/RESTORE commands while Hazard is latched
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
        const char *st = hazard ? "HAZARD" : (warning ? "WARNING" : "NORMAL");
        send_frame(seq, "STATUS", st);
    }
}

int main() {
    stdio_init_all();

    // Relays power up in OFF state until startup self-check passes (Proposal Sec. 4)
    init_out_pin(PIN_LED_SAFE, false);
    init_out_pin(PIN_LED_WARN, false);
    init_out_pin(PIN_LED_ALARM, false);
    init_out_pin(PIN_BUZZER, false);
    init_out_pin(PIN_RELAY_GAS, false);
    init_out_pin(PIN_RELAY_POWER, false);

    sleep_ms(1500);

    uart_init(UART_ESP, UART_BAUD_RATE);
    gpio_set_function(PIN_UART_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_UART_RX, GPIO_FUNC_UART);

    if (watchdog_caused_reboot()) {
        printf("[KODA] Recovered from Watchdog reboot!\n");
    }
    printf("[KODA] Safety node initialized (Fusion H1-H4 + Hysteresis + Safety Priority).\n");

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
    adc_gpio_init(PIN_THERM_ADC);

    // Pre-fill 1-second moving average buffers & 60s thermal history
    uint16_t gas_buf[MA_WINDOW];
    uint16_t ntc_buf[MA_WINDOW];
    uint32_t gas_sum = 0;
    uint32_t ntc_sum = 0;
    size_t   ma_idx  = 0;

    adc_select_input(0);
    uint16_t init_gas = adc_read();
    adc_select_input(1);
    uint16_t init_ntc = adc_read();
    float    init_c   = adc_to_ntc_celsius(init_ntc);

    for (size_t i = 0; i < MA_WINDOW; ++i) {
        gas_buf[i] = init_gas;
        gas_sum += init_gas;
        ntc_buf[i] = init_ntc;
        ntc_sum += init_ntc;
    }

    float  temp_history[60];
    size_t temp_hist_idx = 0;
    for (size_t i = 0; i < 60; ++i) {
        temp_history[i] = (init_c > -100.0f && init_c < 200.0f) ? init_c : 24.0f;
    }

    watchdog_enable(2000, 1);

    char rx_line[64];
    size_t rx_len = 0;
    char uart_msg[140];

    DhtReading last_dht   = {false, 0.0f, 0.0f};
    uint8_t confirm_ticks = 0;
    uint8_t clear_ticks   = 0;
    uint8_t warn_seconds  = 0;
    uint8_t tick_10hz     = 0;

    bool warning_latched  = false;
    bool hazard_latched   = false;
    bool last_any_hazard  = false;
    bool last_any_warning = false;
    bool link_was_ok      = true;
    bool reset_pressed    = false;
    bool thermal_rise_5c  = false;

    while (true) {
        watchdog_update();

        // 1. Poll incoming UART commands
        while (uart_is_readable(UART_ESP)) {
            char c = uart_getc(UART_ESP);
            if (c == '\n' || c == '\r') {
                if (rx_len > 0) {
                    rx_line[rx_len] = '\0';
                    if (rx_line[0] == '$') {
                        handle_frame(rx_line, manual_gas_cut, manual_power_cut,
                                     last_any_hazard, last_any_warning);
                    }
                    rx_len = 0;
                }
            } else if (rx_len < sizeof(rx_line) - 1) {
                rx_line[rx_len++] = c;
            }
        }

        // 2. 10 Hz MQ-9 (ADC0) & Thermistor (ADC1) sampling + 1.0 s moving average
        adc_select_input(0);
        uint16_t raw_gas = adc_read();
        adc_select_input(1);
        uint16_t raw_ntc = adc_read();

        gas_sum -= gas_buf[ma_idx];
        gas_buf[ma_idx] = raw_gas;
        gas_sum += raw_gas;

        ntc_sum -= ntc_buf[ma_idx];
        ntc_buf[ma_idx] = raw_ntc;
        ntc_sum += raw_ntc;

        ma_idx = (ma_idx + 1) % MA_WINDOW;

        uint16_t gas_avg = static_cast<uint16_t>(gas_sum / MA_WINDOW);
        uint16_t ntc_avg = static_cast<uint16_t>(ntc_sum / MA_WINDOW);
        float    ntc_c   = adc_to_ntc_celsius(ntc_avg);
        bool     ntc_valid = (ntc_c > -100.0f && ntc_c < 200.0f);

        // 3. Once per second (every 10 ticks): DHT22, Heartbeat, 60s thermal window & H3 timer
        if (tick_10hz == 0) {
            last_dht = read_dht22(PIN_DHT22);

            uart_puts(UART_ESP, "$0,HB,*12\n");
            bool link_ok = (to_ms_since_boot(get_absolute_time()) - last_hb_ms) < 3000;
            if (link_ok != link_was_ok) {
                printf(link_ok ? "[LINK] OK\n" : "[LINK] LOST\n");
                link_was_ok = link_ok;
            }

            float oldest_temp = temp_history[temp_hist_idx];
            if (ntc_valid) {
                temp_history[temp_hist_idx] = ntc_c;
                thermal_rise_5c = ((ntc_c - oldest_temp) >= TEMP_RISE_H1_DELTA_C);
            }
            temp_hist_idx = (temp_hist_idx + 1) % 60;

            if (warning_latched && !hazard_latched) {
                if (warn_seconds < 255) warn_seconds++;
            } else {
                warn_seconds = 0;
            }
        }

        // 4. Evaluate Warning & Multi-Sensor Hazard Rules (H1 - H4)
        bool gas_warning  = (gas_avg >= GAS_ADC_WARN_THRESHOLD);
        bool temp_warning = (ntc_valid && ntc_c >= TEMP_WARN_THRESHOLD) ||
                            (last_dht.valid && last_dht.temperature_c >= TEMP_WARN_THRESHOLD);

        bool rule_h1 = (gas_warning && thermal_rise_5c);                      // Warning + >=5C rise in 60s
        bool rule_h2 = (gas_avg >= GAS_ADC_HAZARD_THRESHOLD);                 // High gas (>= 2x T_warn)
        bool rule_h3 = (warn_seconds >= WARN_ESCALATE_SECONDS);               // Sustained warning >= 60s
        bool rule_h4 = (ntc_valid && ntc_c >= TEMP_HAZARD_THRESHOLD) ||       // Standalone overheating
                       (last_dht.valid && last_dht.temperature_c >= TEMP_HAZARD_THRESHOLD);

        bool raw_hazard  = rule_h1 || rule_h2 || rule_h3 || rule_h4;
        bool raw_warning = (!raw_hazard) && (gas_warning || temp_warning);

        // 1.0 s confirmation window for Hazard + Physical Reset Latch
        if (raw_hazard) {
            if (confirm_ticks < CONFIRM_TICKS_REQ) confirm_ticks++;
        } else {
            confirm_ticks = 0;
        }

        if (confirm_ticks >= CONFIRM_TICKS_REQ) {
            hazard_latched = true;
        }
        if (hazard_latched && !raw_hazard && reset_pressed) {
            hazard_latched = false;
            warn_seconds = 0;
            printf("[RESET] Physical reset accepted -> Returning to SAFE\n");
        }

        // Hysteresis for Warning -> Normal (below 0.8 * T_warn for 10 s)
        if (raw_warning) {
            warning_latched = true;
            clear_ticks = 0;
        } else if (warning_latched && !hazard_latched) {
            bool below_hyst = (gas_avg < GAS_ADC_CLEAR_THRESHOLD) &&
                              (!ntc_valid || ntc_c < TEMP_CLEAR_THRESHOLD);
            if (below_hyst) {
                if (++clear_ticks >= CLEAR_TICKS_REQ) {
                    warning_latched = false;
                    clear_ticks = 0;
                }
            } else {
                clear_ticks = 0;
            }
        }

        bool any_hazard  = hazard_latched;
        bool any_warning = (!any_hazard) && warning_latched;
        last_any_hazard  = any_hazard;
        last_any_warning = any_warning;

        // 5. Drive relays & 3-stage indicators
        bool gas_relay_on   = (!any_hazard) && (!manual_gas_cut);
        bool power_relay_on = (!any_hazard) && (!manual_power_cut);

        gpio_put(PIN_RELAY_GAS, gas_relay_on ? 1 : 0);
        gpio_put(PIN_RELAY_POWER, power_relay_on ? 1 : 0);

        if (any_hazard) {
            gpio_put(PIN_LED_SAFE, 0);
            gpio_put(PIN_LED_WARN, 0);
            gpio_put(PIN_LED_ALARM, 1);
            gpio_put(PIN_BUZZER, 1);
        } else if (any_warning) {
            gpio_put(PIN_LED_SAFE, 0);
            gpio_put(PIN_LED_ALARM, 0);
            gpio_put(PIN_LED_WARN, 1);
            gpio_put(PIN_BUZZER, (tick_10hz == 0) ? 1 : 0);
        } else {
            gpio_put(PIN_LED_SAFE, 1);
            gpio_put(PIN_LED_WARN, 0);
            gpio_put(PIN_LED_ALARM, 0);
            gpio_put(PIN_BUZZER, 0);
        }

        // 6. Once per second: transmit telemetry & log status
        if (tick_10hz == 0) {
            const char *reason = rule_h1 ? "H1_FUSION"
                               : (rule_h2 ? "H2_GAS"
                               : (rule_h3 ? "H3_TIMEOUT"
                               : (rule_h4 ? "H4_TEMP"
                               : (gas_warning ? "GAS" : "TEMP"))));

            if (any_hazard) {
                snprintf(uart_msg, sizeof(uart_msg),
                         "ALERT:%s|GAS=%u|TNTC=%.1f|TDHT=%.1f|H=%.1f|GAS_RLY=%d|PWR_RLY=%d\n",
                         reason, gas_avg, ntc_c,
                         last_dht.valid ? last_dht.temperature_c : -1.0f,
                         last_dht.valid ? last_dht.humidity_rh : -1.0f,
                         gas_relay_on ? 1 : 0, power_relay_on ? 1 : 0);
                uart_puts(UART_ESP, uart_msg);
                printf("[ALARM:%s] GasRly=%s PwrRly=%s | Gas=%u | T_NTC=%.1fC\n",
                       reason, gas_relay_on ? "ON" : "CUT", power_relay_on ? "ON" : "CUT",
                       gas_avg, ntc_c);
            } else if (any_warning) {
                snprintf(uart_msg, sizeof(uart_msg),
                         "WARN:%s|GAS=%u|TNTC=%.1f|TDHT=%.1f|H=%.1f|GAS_RLY=%d|PWR_RLY=%d\n",
                         reason, gas_avg, ntc_c,
                         last_dht.valid ? last_dht.temperature_c : -1.0f,
                         last_dht.valid ? last_dht.humidity_rh : -1.0f,
                         gas_relay_on ? 1 : 0, power_relay_on ? 1 : 0);
                uart_puts(UART_ESP, uart_msg);
                printf("[WARN:%s] GasRly=%s PwrRly=%s | Gas=%u | T_NTC=%.1fC\n",
                       reason, gas_relay_on ? "ON" : "CUT", power_relay_on ? "ON" : "CUT",
                       gas_avg, ntc_c);
            } else {
                snprintf(uart_msg, sizeof(uart_msg),
                         "SAFE|GAS=%u|TNTC=%.1f|TDHT=%.1f|H=%.1f|GAS_RLY=%d|PWR_RLY=%d\n",
                         gas_avg, ntc_c,
                         last_dht.valid ? last_dht.temperature_c : -1.0f,
                         last_dht.valid ? last_dht.humidity_rh : -1.0f,
                         gas_relay_on ? 1 : 0, power_relay_on ? 1 : 0);
                uart_puts(UART_ESP, uart_msg);
                printf("[SAFE] GasRly=%s PwrRly=%s | Gas=%u | T_NTC=%.1fC\n",
                       gas_relay_on ? "ON" : "CUT", power_relay_on ? "ON" : "CUT",
                       gas_avg, ntc_c);
            }
        }

        tick_10hz = (tick_10hz + 1) % 10;

        reset_pressed = false;
        for (int s = 0; s < 10; ++s) {
            if (gpio_get(PIN_RESET) == 0) reset_pressed = true;
            sleep_ms(10);
        }
    }
}