#pragma once
#include <SPI.h>
#include "esphome.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>

// === НАСТРОЙКИ ПОЛЬЗОВАТЕЛЯ ===
// Серийный номер вашего счётчика (для отображения в Home Assistant)
#define METER_SERIAL_FULL "0000000000000"

// === ПИНЫ ПОДКЛЮЧЕНИЯ CC1101 К ESP32 ===
#define CC1101_SCK  21
#define CC1101_MISO 17
#define CC1101_MOSI 22
#define CC1101_CSN  33
#define CC1101_GDO0 16
#define CC1101_GDO2 32

// Пин управления оптопарой (имитация нажатия кнопки на штатном пульте)
#define OPTO_PIN    25

struct MirtekData {
  float t1 = NAN, t2 = NAN, t_sum = NAN, p_sum = NAN;
  float u_a = NAN, u_b = NAN, u_c = NAN;
  float i_a = NAN, i_b = NAN, i_c = NAN;
  float freq = NAN;
  int meter_rssi = -100;
  uint32_t rx_packets = 0;
  std::string meter_serial = METER_SERIAL_FULL;
  std::string meter_time = "Ожидание пакета...";
  std::string last_cmd = "Нет данных";
  bool valid = false;
};

MirtekData mirtek_state;
bool mirtek_initialized = false;

uint8_t opto_pulses_left = 0;
bool opto_pin_active = false;
uint32_t opto_timer = 0;

// Программное дескремблирование PN9 (LFSR 0x1FF)
void pn9_dewhiten(uint8_t *buf, size_t len) {
  uint16_t lfsr = 0x1FF;
  for (size_t i = 0; i < len; i++) {
    buf[i] ^= (uint8_t)(lfsr & 0xFF);
    for (int b = 0; b < 8; b++) {
      uint16_t new_bit = ((lfsr >> 5) ^ lfsr) & 1;
      lfsr = (lfsr >> 1) | (new_bit << 8);
    }
  }
}

void set_rx_mirtek() {
  ELECHOUSE_cc1101.SpiStrobe(0x36); // SIDLE
  ELECHOUSE_cc1101.setSyncMode(3);  // Строго D3 91 D3 91
  ELECHOUSE_cc1101.setSyncWord(0xD3, 0x91);

  ELECHOUSE_cc1101.setLengthConfig(0);
  ELECHOUSE_cc1101.setPacketLength(48);
  ELECHOUSE_cc1101.setWhiteData(0);
  ELECHOUSE_cc1101.setCrc(0);
  ELECHOUSE_cc1101.setCRC_AF(0);

  uint8_t mdmcfg1 = ELECHOUSE_cc1101.SpiReadReg(0x13);
  ELECHOUSE_cc1101.SpiWriteReg(0x13, mdmcfg1 | 0x80); // FEC = 1

  ELECHOUSE_cc1101.SpiWriteReg(0x1B, 0x07);
  ELECHOUSE_cc1101.SpiWriteReg(0x1C, 0x00);
  ELECHOUSE_cc1101.SpiWriteReg(0x1D, 0x91);

  ELECHOUSE_cc1101.SpiStrobe(0x3A); // SFRX
  ELECHOUSE_cc1101.SetRx();
}

void mirtek_trigger_poll() {
  opto_pulses_left = 1;
  opto_pin_active = false;
  opto_timer = millis();
  ESP_LOGI("mirtek", "Single 250ms pulse triggered on GPIO %d", OPTO_PIN);
}

void handle_opto_sequence() {
  if (opto_pulses_left == 0 && !opto_pin_active) return;

  uint32_t now = millis();
  if (!opto_pin_active && opto_pulses_left > 0 && now >= opto_timer) {
    digitalWrite(OPTO_PIN, HIGH);
    opto_pin_active = true;
    opto_timer = now + 250;
    opto_pulses_left--;
  } else if (opto_pin_active && now >= opto_timer) {
    digitalWrite(OPTO_PIN, LOW);
    opto_pin_active = false;
    opto_timer = now + 2000;
  }
}

void mirtek_init() {
  if (mirtek_initialized) return;

  pinMode(OPTO_PIN, OUTPUT);
  digitalWrite(OPTO_PIN, LOW);

  ELECHOUSE_cc1101.setSpiPin(CC1101_SCK, CC1101_MISO, CC1101_MOSI, CC1101_CSN);
  ELECHOUSE_cc1101.setGDO(CC1101_GDO0, CC1101_GDO2);
  ELECHOUSE_cc1101.Init();

  ELECHOUSE_cc1101.SpiStrobe(0x36); // SIDLE
  ELECHOUSE_cc1101.setMHZ(433.920);
  ELECHOUSE_cc1101.setModulation(2); // ASK/OOK
  ELECHOUSE_cc1101.setDRate(19.2);
  ELECHOUSE_cc1101.setRxBW(200.0);
  ELECHOUSE_cc1101.setPktFormat(0);

  set_rx_mirtek();
  ESP_LOGI("mirtek", "CC1101 TRIPLE-CHECK MIRTEK DECODER READY!");
  mirtek_initialized = true;
}

uint32_t read_u32_le(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint8_t bcd_to_dec(uint8_t val) {
  return ((val >> 4) * 10) + (val & 0x0F);
}

void parse_mirtek_frame(const uint8_t *buf, size_t len, int rssi) {
  mirtek_state.meter_rssi = rssi;
  mirtek_state.rx_packets++;

  // Структура пакета энергии: [S1: 4B] [S2 (дубль суммы): 4B] [T1: 4B] [T2: 4B]
  for (size_t i = 0; i + 16 <= len; i++) {
    uint32_t s1 = read_u32_le(buf + i);
    uint32_t s2 = read_u32_le(buf + i + 4);
    uint32_t t1 = read_u32_le(buf + i + 8);
    uint32_t t2 = read_u32_le(buf + i + 12);

    bool s1_zero_hi = (buf[i + 3] == 0x00 && s1 > 100000UL);
    bool s2_zero_hi = (buf[i + 7] == 0x00 && s2 > 100000UL);
    bool t1_zero_hi = (buf[i + 11] == 0x00 && t1 > 100000UL);
    bool t2_zero_hi = (buf[i + 15] == 0x00 && t2 > 100000UL);

    // Вариант 1: Сумма S1 (или S2) строго равна T1 + T2 при всех 4 нулевых старших байтах
    // Это позволяет принять пакет даже если один из дублей суммы (S1 или S2) задет помехой
    uint32_t math_valid_sum = 0;
    if (t1_zero_hi && t2_zero_hi) {
      if (s1_zero_hi && (t1 + t2) == s1) math_valid_sum = s1;
      else if (s2_zero_hi && (t1 + t2) == s2) math_valid_sum = s2;
    }

    if (math_valid_sum > 0) {
      float new_sum = math_valid_sum / 100.0f;
      float cand_t1 = t1 / 100.0f;
      float cand_t2 = t2 / 100.0f;

      if (!isnan(mirtek_state.t_sum) && new_sum < mirtek_state.t_sum) continue;
      if (!isnan(mirtek_state.t1) && cand_t1 < mirtek_state.t1) continue;
      if (!isnan(mirtek_state.t2) && cand_t2 < mirtek_state.t2) continue;

      mirtek_state.t_sum = new_sum;
      mirtek_state.t1    = cand_t1;
      mirtek_state.t2    = cand_t2;
      mirtek_state.valid = true;

      char cmd_buf[40];
      snprintf(cmd_buf, sizeof(cmd_buf), "Энергия ОК (%d dBm)", rssi);
      mirtek_state.last_cmd = cmd_buf;

      ESP_LOGI("mirtek_ok", ">>> ENERGY MATH-OK: Sum=%.2f | T1=%.2f | T2=%.2f kWh <<<",
               mirtek_state.t_sum, mirtek_state.t1, mirtek_state.t2);
      break;
    }

    // Вариант 2: Полный 64-битный дубль суммы (s1 == s2), но задет один из тарифов в хвосте
    if (s1_zero_hi && s1 == s2) {
      float new_sum = s1 / 100.0f;
      if (!isnan(mirtek_state.t_sum) && new_sum < mirtek_state.t_sum) continue;

      float cand_t1 = t1 / 100.0f;
      float cand_t2 = t2 / 100.0f;
      bool t1_not_back = isnan(mirtek_state.t1) || (cand_t1 >= mirtek_state.t1);
      bool t2_not_back = isnan(mirtek_state.t2) || (cand_t2 >= mirtek_state.t2);

      if (t1_zero_hi && t1 < s1 && t1_not_back && (isnan(mirtek_state.t2) || (new_sum - cand_t1) >= mirtek_state.t2)) {
        mirtek_state.t_sum = new_sum;
        mirtek_state.t1    = cand_t1;
        mirtek_state.t2    = new_sum - cand_t1;
      } else if (t2_zero_hi && t2 < s1 && t2_not_back && (isnan(mirtek_state.t1) || (new_sum - cand_t2) >= mirtek_state.t1)) {
        mirtek_state.t_sum = new_sum;
        mirtek_state.t2    = cand_t2;
        mirtek_state.t1    = new_sum - cand_t2;
      } else if (!isnan(mirtek_state.t2) && new_sum >= (mirtek_state.t1 + mirtek_state.t2)) {
        mirtek_state.t_sum = new_sum;
        mirtek_state.t1    = new_sum - mirtek_state.t2;
      } else {
        continue;
      }

      mirtek_state.valid = true;
      char cmd_buf[40];
      snprintf(cmd_buf, sizeof(cmd_buf), "Энергия DUP (%d dBm)", rssi);
      mirtek_state.last_cmd = cmd_buf;

      ESP_LOGI("mirtek_ok", ">>> ENERGY DUP-OK: Sum=%.2f | T1=%.2f | T2=%.2f kWh <<<",
               mirtek_state.t_sum, mirtek_state.t1, mirtek_state.t2);
      break;
    }
  }

  // Поиск открытых ответов счётчика FF 18 14 [CMD]
  for (size_t i = 0; i + 8 < len; i++) {
    if (buf[i] == 0xFF && buf[i + 1] == 0x18 && buf[i + 2] == 0x14) {
      uint8_t cmd = buf[i + 3];

      char cmd_buf[40];
      snprintf(cmd_buf, sizeof(cmd_buf), "CMD 0x%02X (%d dBm)", cmd, rssi);
      mirtek_state.last_cmd = cmd_buf;

      if (cmd == 0x28 && (i + 12) <= len) {
        uint8_t sec  = bcd_to_dec(buf[i + 6]);
        uint8_t min  = bcd_to_dec(buf[i + 7]);
        uint8_t hour = bcd_to_dec(buf[i + 8]);
        uint8_t day  = bcd_to_dec(buf[i + 9]);
        uint8_t mon  = bcd_to_dec(buf[i + 10] & 0x1F);
        uint8_t year = bcd_to_dec(buf[i + 11]);
        if (sec < 60 && min < 60 && hour < 24 && day >= 1 && day <= 31 && mon >= 1 && mon <= 12) {
          char t_str[32];
          snprintf(t_str, sizeof(t_str), "%02u.%02u.20%02u %02u:%02u:%02u", day, mon, year, hour, min, sec);
          mirtek_state.meter_time = t_str;
        }
      }

      if ((cmd == 0x0A || cmd == 0x10) && (i + 9) <= len) {
        uint32_t p_raw = (uint32_t)buf[i + 6] | ((uint32_t)buf[i + 7] << 8) | ((uint32_t)buf[i + 8] << 16);
        if (p_raw > 0 && p_raw < 50000) {
          mirtek_state.p_sum = p_raw / 1000.0f;
        }
      }
    }
  }

  // Подтверждение серийного номера по последним 5 цифрам (замените 'X' на ваши цифры)
  for (size_t i = 0; i + 5 <= len; i++) {
    if (buf[i] == 'X' && buf[i + 1] == 'X' && buf[i + 2] == 'X' && buf[i + 3] == 'X' && buf[i + 4] == 'X') {
      mirtek_state.meter_serial = std::string(METER_SERIAL_FULL) + " (Подтверждён)";
    }
  }
}

void mirtek_poll() {
  mirtek_init();
  handle_opto_sequence();

  uint8_t rx_status = ELECHOUSE_cc1101.SpiReadStatus(0x3B);
  uint8_t rx_bytes = rx_status & 0x7F;

  if (rx_status & 0x80) {
    set_rx_mirtek();
    return;
  }

  if (rx_bytes >= 48) {
    int rssi = ELECHOUSE_cc1101.getRssi();
    uint8_t rx_buf[52];

    ELECHOUSE_cc1101.SpiReadBurstReg(0x3F, rx_buf, 48);
    ELECHOUSE_cc1101.SpiStrobe(0x3A); // SFRX
    ELECHOUSE_cc1101.SetRx();

    pn9_dewhiten(rx_buf, 48);

    // Фильтруем запросы самого пульта (18 14 09 FF)
    if (rx_buf[6] == 0x18 && rx_buf[7] == 0x14 && rx_buf[8] == 0x09 && rx_buf[9] == 0xFF) {
      return;
    }

    std::string s_dew = "";
    char tmp[8];
    for (int i = 0; i < 48; i++) {
      snprintf(tmp, sizeof(tmp), "%02X ", rx_buf[i]);
      s_dew += tmp;
    }
    ESP_LOGW("meter_rx", "METER REPLY (RSSI=%d): %s", rssi, s_dew.c_str());

    parse_mirtek_frame(rx_buf, 48, rssi);
  }
}
