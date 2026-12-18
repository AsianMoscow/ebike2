// Протокол радиообмена задний блок (Nano) <-> передний блок (Wemos)
// Единый общий заголовок для обоих модулей (shared/proto.h).
//
// Кадр: AA 55 | type | len | payload[len] | crc16_hi | crc16_lo
// CRC16-XMODEM считается по type, len и payload.
#pragma once
#include <stdint.h>

#define PROTO_SYNC1        0xAA
#define PROTO_SYNC2        0x55
#define PROTO_VERSION      5   // 5: время поездки (tripSec); 4: запас хода и обороты колеса
#define PROTO_MAX_PAYLOAD  48

enum : uint8_t {
  MSG_TELEMETRY = 0x01,   // зад -> перёд, 5 раз в секунду
  MSG_COMMAND   = 0x10,   // перёд -> зад
};

enum : uint8_t {
  CMD_RESET_TRIP = 1,     // обнулить поездку
};

// Биты Telemetry::flags
enum : uint8_t {
  TF_VESC_OK = 1 << 0,    // связь с контроллером есть
  TF_BRAKE   = 1 << 1,    // нажат тормоз
  TF_DHT_OK  = 1 << 2,    // данные DHT действительны
  TF_AH_FULL = 1 << 3,    // ahUsed100 считается от полной зарядки (иначе — с включения)
  TF_LIMIT   = 1 << 4,    // упёрлись в лимит тока VESC (мощность максимальная, больше не даст)
  TF_CUTOFF  = 1 << 5,    // VESC режет мощность: низкое напряжение или перегрев контроллера
  TF_LOW_RANGE = 1 << 6,  // запас хода меньше LOW_RANGE_KM — «лампочка резерва»
};

struct __attribute__((packed)) Telemetry {
  uint8_t  version;       // PROTO_VERSION
  uint8_t  flags;         // TF_*
  uint8_t  seq;           // счётчик пакетов
  uint8_t  fault;         // код ошибки VESC (0 — нет)
  int16_t  speed10;       // км/ч ×10
  int16_t  vbat10;        // В ×10
  uint8_t  battPct;       // % заряда
  int16_t  iBat10;        // ток АКБ, А ×10 (минус — рекуперация)
  int16_t  iMot10;        // ток мотора, А ×10
  int16_t  powerW;        // мощность из АКБ, Вт
  int16_t  duty10;        // заполнение, % ×10
  int16_t  tFet10;        // температура контроллера, °C ×10
  int16_t  tAir10;        // температура воздуха (DHT), °C ×10
  uint8_t  humidity;      // влажность (DHT), %
  uint16_t whUsed10;      // израсходовано с включения, Вт·ч ×10
  uint16_t whRegen10;     // возвращено рекуперацией, Вт·ч ×10
  uint32_t tripM;         // поездка, м
  uint32_t odoM;          // общий пробег, м
  uint16_t ahUsed100;     // израсходовано А·ч ×100 (с полной зарядки, см. TF_AH_FULL)
  uint16_t range10;       // запас хода, км ×10 (0xFFFF — ещё не посчитан)
  int16_t  wheelRpm;      // обороты колеса, об/мин
  uint32_t tripSec;       // время поездки с включения/сброса, с
};

struct __attribute__((packed)) Command {
  uint8_t cmd;            // CMD_*
  uint8_t seq;            // повторы с тем же seq выполняются один раз
};

static_assert(sizeof(Telemetry) <= PROTO_MAX_PAYLOAD, "Telemetry too big");

static inline uint16_t proto_crc16(uint16_t crc, const uint8_t *d, uint16_t n) {
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Побайтовый разбор кадров. feed() возвращает true, когда в buf лежит целый проверенный кадр.
struct FrameParser {
  uint8_t  st = 0, type = 0, len = 0, idx = 0;
  uint16_t crc = 0;
  uint8_t  buf[PROTO_MAX_PAYLOAD];

  bool feed(uint8_t b) {
    switch (st) {
      case 0: if (b == PROTO_SYNC1) st = 1; break;
      case 1: st = (b == PROTO_SYNC2) ? 2 : (b == PROTO_SYNC1 ? 1 : 0); break;
      case 2: type = b; st = 3; break;
      case 3:
        len = b; idx = 0;
        st = (len > PROTO_MAX_PAYLOAD) ? 0 : (len ? 4 : 5);
        break;
      case 4: buf[idx++] = b; if (idx == len) st = 5; break;
      case 5: crc = (uint16_t)b << 8; st = 6; break;
      case 6: {
        crc |= b; st = 0;
        uint16_t c = proto_crc16(0, &type, 1);
        c = proto_crc16(c, &len, 1);
        c = proto_crc16(c, buf, len);
        return c == crc;
      }
    }
    return false;
  }
};
