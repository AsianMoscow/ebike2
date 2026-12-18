// =====================================================================
//  Задний блок электробайка (Arduino Nano)
//
//  - опрашивает VESC по UART (COMM_GET_VALUES) 10 раз в секунду
//  - считает скорость, % заряда, поездку и общий пробег (пробег в EEPROM)
//  - читает тормоз (A0) и управляет стоп-лентой: габарит + стоп-сигнал
//  - читает DHT22
//  - 5 раз в секунду шлёт телеметрию на передний блок через HC-12
//  - принимает команды с переднего блока (обнуление поездки)
//
//  Всё, что отключает прерывания (лента, DHT22, EEPROM), выполняется только
//  в «тихом окне», когда Nano не ждёт ответа от VESC, — так байты UART не теряются.
//  Настройки и пины — в platformio.ini.
// =====================================================================

#include <Arduino.h>
#include <EEPROM.h>
#include <AltSoftSerial.h>
#include <FastLED.h>
#include <DHT.h>
#include "proto.h"

// ---------------- Значения по умолчанию (переопределяются в platformio.ini) ----------------
#ifndef PIN_BRAKE
#define PIN_BRAKE A0
#endif
#ifndef PIN_STRIP
#define PIN_STRIP 6
#endif
#ifndef PIN_DHT
#define PIN_DHT 4
#endif
#ifndef STRIP_LEDS
#define STRIP_LEDS 10
#endif
#ifndef STRIP_ORDER
#define STRIP_ORDER RGB
#endif
#ifndef BRAKE_WAVE_WIDTH
#define BRAKE_WAVE_WIDTH 20     // ширина волны стопа, десятые доли точки (20 = 2 точки)
#endif
#ifndef BRAKE_WAVE_MS
#define BRAKE_WAVE_MS 400       // за сколько волна пробегает от центра до края, мс
#endif
#ifndef BRAKE_MIN
#define BRAKE_MIN 0             // яркость точек вне волны при торможении, 0..255 (0 — не горят)
#endif
#ifndef TAIL_IDLE
#define TAIL_IDLE 51
#endif
#ifndef TAIL_BRAKE
#define TAIL_BRAKE 255
#endif
#ifndef BRAKE_THRESHOLD
#define BRAKE_THRESHOLD 300
#endif
#ifndef BRAKE_DEBOUNCE_MS
#define BRAKE_DEBOUNCE_MS 15
#endif
#ifndef WHEEL_DIAMETER_MM
#define WHEEL_DIAMETER_MM 510
#endif
#ifndef MOTOR_POLES
#define MOTOR_POLES 52
#endif
#ifndef BATT_CELLS
#define BATT_CELLS 16
#endif
#ifndef BATT_R_MOHM
#define BATT_R_MOHM 150
#endif
#ifndef BATT_CAPACITY_MAH
#define BATT_CAPACITY_MAH 16000
#endif
#ifndef AH_PER_KM_X1000
#define AH_PER_KM_X1000 350     // расход по умолчанию, мА·ч на км (пока своя статистика не набрана)
#endif
#ifndef LOW_RANGE_KM
#define LOW_RANGE_KM 10         // запас хода меньше — горит «лампочка резерва» на экране
#endif
#ifndef BATT_EMPTY_MV
#define BATT_EMPTY_MV 51200
#endif
#ifndef VBAT_REAL_MV
#define VBAT_REAL_MV 1000
#endif
#ifndef VBAT_VESC_MV
#define VBAT_VESC_MV 1000
#endif
#ifndef VESC_I_BAT_MAX
#define VESC_I_BAT_MAX 25
#endif
#ifndef VESC_I_MOT_MAX
#define VESC_I_MOT_MAX 55
#endif
#ifndef VESC_TEMP_START
#define VESC_TEMP_START 85
#endif
#ifndef BATT_FULL_CELL_MV
#define BATT_FULL_CELL_MV 4150
#endif
// множитель калибровки напряжения: реальное = VESC × VBAT_SCALE
static const float VBAT_SCALE = (float)VBAT_REAL_MV / (float)VBAT_VESC_MV;
#ifndef VESC_BAUD
#define VESC_BAUD 115200
#endif
#ifndef HC12_BAUD
#define HC12_BAUD 9600
#endif
#ifndef VESC_POLL_MS
#define VESC_POLL_MS 100
#endif
#ifndef TX_PERIOD_MS
#define TX_PERIOD_MS 200
#endif
#ifndef DHT_MODEL
#define DHT_MODEL DHT22
#endif
#ifndef DHT_PERIOD_MS
#define DHT_PERIOD_MS 2500
#endif
#ifndef ODO_SAVE_STEP_M
#define ODO_SAVE_STEP_M 100
#endif

// Пины, занятые UART и AltSoftSerial, нельзя назначать ленте, DHT и тормозу
static_assert(PIN_STRIP != 0 && PIN_STRIP != 1 && PIN_STRIP != 8 && PIN_STRIP != 9 && PIN_STRIP != 10,
              "PIN_STRIP: D0, D1, D8, D9, D10 заняты");
static_assert(PIN_DHT != 0 && PIN_DHT != 1 && PIN_DHT != 8 && PIN_DHT != 9 && PIN_DHT != 10,
              "PIN_DHT: D0, D1, D8, D9, D10 заняты");
static_assert(PIN_DHT != PIN_STRIP, "PIN_DHT и PIN_STRIP совпадают");

// ---------------- Константы ----------------
static const uint16_t VESC_TIMEOUT_MS = 50;    // ожидание ответа VESC
static const uint16_t LINK_LOST_MS    = 600;   // нет ответов дольше — связь потеряна
static const uint16_t STRIP_REFRESH_MS = 1000; // периодическое обновление ленты от помех
static const uint8_t  COMM_GET_VALUES = 4;

// метров на один шаг тахометра VESC (6 шагов на электрический оборот)
static const float M_PER_TACHO = (PI * WHEEL_DIAMETER_MM / 1000.0f) / (MOTOR_POLES * 3.0f);
// км/ч на 1 ERPM
static const float KMH_PER_ERPM = (PI * WHEEL_DIAMETER_MM / 1000.0f) * 60.0f / 1000.0f / (MOTOR_POLES / 2.0f);

// ---------------- Периферия ----------------
AltSoftSerial hc12;                 // RX = D8, TX = D9
CRGB leds[STRIP_LEDS];
DHT dht(PIN_DHT, DHT_MODEL);
FrameParser radioParser;

// ---------------- Данные VESC ----------------
struct VescData {
  float   tFet, iMotor, iIn, duty, vin, wh, whCh, ah, ahCh;
  int32_t erpm, tachoAbs;
  uint8_t fault;
} vd;

bool     vescOk = false;
uint32_t lastVescOkMs = 0;

enum VescState : uint8_t { V_IDLE, V_WAIT };
VescState vState = V_IDLE;
uint32_t  vReqMs = 0, lastPollMs = 0;
uint8_t   vBuf[100];
uint8_t   vN = 0, vNeed = 0;

// ---------------- Состояние ----------------
bool     brake = false, brakeRaw = false;
uint32_t brakeChangeMs = 0;
bool     stripDirty = true;
uint32_t lastStripMs = 0;
uint32_t brakeStartMs = 0;      // когда нажали тормоз — отсчёт анимации
static const uint16_t STRIP_FRAME_MS = 25;     // кадр анимации стопа: 40 кадров/с

bool     dhtOk = false;
uint8_t  dhtFails = 0;
int16_t  tAir10 = 0;     // температура воздуха, °C ×10
uint8_t  humidity = 0;
uint32_t lastDhtMs = 0;

float    battFilt = -1;     // итоговый % заряда, уходит на экран

// ---------------- Заряд «как в телефоне» ----------------
//  * % считается по израсходованным ампер-часам (не скачет от просадок на газу)
//  * 100 % — батарея в покое и ≥ BATT_FULL_CELL_MV на ячейку (после зарядки)
//  * 0 %   — напряжение дошло до отсечки VESC (BATT_EMPTY_MV): дальше контроллер режет мощность
//  * пока до отсечки не дошли, ниже 1 % не опускается — на 1 % велосипед честно едет
//  * дошли до отсечки раньше времени — % плавно (1 %/с) уходит в 0, а ёмкость
//    пересчитывается по факту: сколько А·ч реально отдала батарея от 100 % до 0 %
//  * % и выученная ёмкость хранятся в EEPROM и переживают выключение
struct SocStore {
  uint16_t magic;
  float    pct;           // последний %
  float    ahSinceFull;   // А·ч с последней полной зарядки (−1 — неизвестно)
  uint16_t capMah;        // выученная ёмкость, мА·ч
};
static const int      SOC_EE_ADDR = 64;        // сразу после ячеек одометра (16 × 4 байта)
static const uint16_t SOC_MAGIC   = 0x50C3;   // сменить — и сохранённые %/ёмкость сбросятся
SocStore socSaved;

float    capAh = BATT_CAPACITY_MAH / 1000.0f;  // текущая ёмкость, А·ч
float    socPct = 0;          // текущий %, дробный
float    ahSinceFull = -1;    // −1 — с момента полной зарядки не было (ёмкость не учим)
bool     emptyReached = false;
bool     socInit = false;
uint8_t  socSamples = 0;
float    socAcc = 0, socCellAcc = 0;
float    lastAhNet = 0, lastAhUsed = 0;
uint32_t restSinceMs = 0;     // с какого момента батарея в покое (0 — под нагрузкой)
uint32_t emptySinceMs = 0;    // с какого момента напряжение на отсечке (0 — выше)
int      socSavedInt = -1;    // какой целый % записан в EEPROM
bool     socDirty = false;    // надо записать в EEPROM (делается в тихом окне)

// Пробег
static const uint8_t ODO_SLOTS = 16;           // ротация ячеек EEPROM против износа
static const int     ODO_EE_ADDR = 0;
uint32_t odoBaseM = 0;     // пробег на момент включения
uint8_t  odoSlot = 0;
uint32_t odoSavedM = 0;
uint32_t sessCounts = 0;   // шагов тахометра с включения
uint32_t tripStartCounts = 0;
uint32_t tripStartMs = 0;  // момент старта отсчёта времени поездки
int32_t  lastTacho = 0;
bool     tachoInit = false;

uint8_t  txSeq = 0;
uint32_t lastTxMs = 0;
uint8_t  lastCmdSeq = 0;
bool     cmdSeen = false;

// =====================================================================
//  Вспомогательные
// =====================================================================
static int16_t rd16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }
static int32_t rd32(const uint8_t *p) {
  return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]);
}
static int16_t clamp16(float v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t)lround(v);
}

uint32_t odoMeters()  { return odoBaseM + (uint32_t)(sessCounts * M_PER_TACHO); }
uint32_t tripMeters() { return (uint32_t)((sessCounts - tripStartCounts) * M_PER_TACHO); }
uint32_t tripSeconds() { return (uint32_t)((millis() - tripStartMs) / 1000UL); }

// =====================================================================
//  EEPROM: пробег
// =====================================================================
void odoLoad() {
  uint32_t best = 0;
  odoSlot = 0;
  for (uint8_t i = 0; i < ODO_SLOTS; i++) {
    uint32_t v;
    EEPROM.get(ODO_EE_ADDR + i * 4, v);
    if (v == 0xFFFFFFFFUL) continue;           // чистая ячейка
    if (v >= best) { best = v; odoSlot = i; }
  }
  odoBaseM = best;
  odoSavedM = best;
}

void odoSave() {
  uint32_t m = odoMeters();
  odoSlot = (odoSlot + 1) % ODO_SLOTS;
  EEPROM.put(ODO_EE_ADDR + odoSlot * 4, m);
  odoSavedM = m;
}

// =====================================================================
//  Батарея
// =====================================================================
// Заряд Li-ion (NMC) по напряжению ячейки в покое — стандартная кривая для 4,20 В.
static float liionCurve(float v) {
  static const float   V[] = {3.30, 3.40, 3.50, 3.60, 3.65, 3.70, 3.75, 3.80, 3.90, 4.00, 4.10, 4.20};
  static const uint8_t P[] = {0,    4,    10,   20,   28,   38,   47,   55,   68,   80,   90,   100};
  const uint8_t N = sizeof(V) / sizeof(V[0]);
  if (v <= V[0]) return 0;
  if (v >= V[N - 1]) return 100;
  for (uint8_t i = 1; i < N; i++)
    if (v < V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]);
  return 100;
}

// % по напряжению с учётом своего зарядного: 100 % = BATT_FULL_CELL_MV.
// Зарядное, которое останавливается на 4,1 В, даёт ~90 % «полной» ёмкости,
// поэтому кривая растягивается: всё, что умеет отдать батарея после такой зарядки, = 100 %.
uint8_t battPercentRaw(float vPack, float iBat) {
  float v = (vPack + iBat * (BATT_R_MOHM / 1000.0f)) / BATT_CELLS;   // поправка на просадку под нагрузкой
  float full = liionCurve(BATT_FULL_CELL_MV / 1000.0f);
  if (full < 1) full = 100;
  float pct = liionCurve(v) * 100.0f / full;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

// =====================================================================
//  VESC
// =====================================================================
void vescRequest() {
  while (Serial.available()) Serial.read();
  uint8_t cmd = COMM_GET_VALUES;
  uint16_t c = proto_crc16(0, &cmd, 1);
  uint8_t req[] = {2, 1, cmd, (uint8_t)(c >> 8), (uint8_t)c, 3};
  Serial.write(req, sizeof(req));
  vState = V_WAIT;
  vReqMs = millis();
  vN = 0; vNeed = 0;
}

bool vescDecode() {
  if (vBuf[vNeed - 1] != 3) return false;
  uint8_t len = vBuf[1];
  const uint8_t *p = vBuf + 2;
  uint16_t got = ((uint16_t)p[len] << 8) | p[len + 1];
  if (proto_crc16(0, p, len) != got) return false;
  if (p[0] != COMM_GET_VALUES || len < 54) return false;

  vd.tFet     = rd16(p + 1)  / 10.0f;
  vd.iMotor   = rd32(p + 5)  / 100.0f;
  vd.iIn      = rd32(p + 9)  / 100.0f;
  vd.duty     = rd16(p + 21) / 1000.0f;
  vd.erpm     = rd32(p + 23);
  vd.vin      = rd16(p + 27) / 10.0f * VBAT_SCALE;   // откалибровано по мультиметру
  vd.ah       = rd32(p + 29) / 10000.0f;   // израсходовано А·ч с включения VESC
  vd.ahCh     = rd32(p + 33) / 10000.0f;   // возвращено рекуперацией А·ч
  vd.wh       = rd32(p + 37) / 10000.0f;
  vd.whCh     = rd32(p + 41) / 10000.0f;
  vd.tachoAbs = rd32(p + 49);
  vd.fault    = p[53];
  return true;
}

// Разбор входящих байтов; true — получен корректный ответ
bool vescPoll() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (vN == 0 && b != 2) continue;           // ждём начала короткого пакета
    vBuf[vN++] = b;
    if (vN == 2) {
      vNeed = vBuf[1] + 5;
      if (vNeed > sizeof(vBuf)) { vN = 0; vNeed = 0; continue; }
    }
    if (vNeed && vN == vNeed) {
      bool ok = vescDecode();
      vN = 0; vNeed = 0;
      if (ok) return true;
    }
    if (vN >= sizeof(vBuf)) { vN = 0; vNeed = 0; }
  }
  return false;
}

// ---- EEPROM: заряд ----
void socLoad() {
  EEPROM.get(SOC_EE_ADDR, socSaved);
  bool ok = socSaved.magic == SOC_MAGIC && socSaved.pct >= 0 && socSaved.pct <= 100;
  if (!ok) {
    socSaved.magic = SOC_MAGIC;
    socSaved.pct = -1;                          // «не знаем»
    socSaved.ahSinceFull = -1;
    socSaved.capMah = BATT_CAPACITY_MAH;
  }
  // выученная ёмкость принимается, только если она правдоподобна (50..130 % паспортной)
  if (socSaved.capMah >= BATT_CAPACITY_MAH / 2 && socSaved.capMah <= BATT_CAPACITY_MAH * 13UL / 10)
    capAh = socSaved.capMah / 1000.0f;
}

void socSave() {
  socSaved.magic = SOC_MAGIC;
  socSaved.pct = socPct;
  socSaved.ahSinceFull = ahSinceFull;
  socSaved.capMah = (uint16_t)lround(capAh * 1000);
  EEPROM.put(SOC_EE_ADDR, socSaved);           // put пишет только изменившиеся байты
  socSavedInt = (int)socPct;
  socDirty = false;
}

// ---- Расчёт заряда. Вызывается при каждом ответе VESC (10 раз в секунду) ----
void socUpdate(uint32_t now) {
  float iBat     = vd.iIn;
  float vRaw     = vd.vin / VBAT_SCALE;                                 // как видит сам VESC (для отсечки)
  float cellRest = (vd.vin + iBat * (BATT_R_MOHM / 1000.0f)) / BATT_CELLS;
  float vPct     = battPercentRaw(vd.vin, iBat);                        // оценка по напряжению
  float ahNet    = vd.ah - vd.ahCh;                                     // нетто с включения VESC

  // ---------- 1) старт: 10 замеров (~1 с), потом выбираем, откуда взять % ----------
  if (!socInit) {
    socAcc += vPct;
    socCellAcc += cellRest;
    socSamples++;
    socPct = socAcc / socSamples;
    if (socSamples < 10) return;

    float vEst = socAcc / socSamples;
    float cell = socCellAcc / socSamples;
    if (cell >= BATT_FULL_CELL_MV / 1000.0f) {                        // только что с зарядки
      socPct = 100;
      ahSinceFull = 0;
    } else if (socSaved.pct >= 0 && fabs(socSaved.pct - vEst) <= 15) {
      socPct = socSaved.pct;                    // сохранённый % согласуется с напряжением
      ahSinceFull = socSaved.ahSinceFull;
    } else {
      socPct = vEst;                            // сохранённому не верим (подзаряжали и т.п.)
      ahSinceFull = -1;
    }
    emptyReached = false;
    lastAhNet = ahNet;
    lastAhUsed = vd.ah;
    socInit = true;
    socDirty = true;
    return;
  }

  // ---------- 2) счёт ампер-часов ----------
  if (vd.ah < lastAhUsed) lastAhNet = ahNet;    // VESC перезагрузился — счётчики с нуля
  lastAhUsed = vd.ah;
  float dAh = ahNet - lastAhNet;
  lastAhNet = ahNet;

  socPct -= dAh / capAh * 100.0f;
  if (ahSinceFull >= 0) ahSinceFull += dAh;

  // ---------- 3) покой: полный заряд и сверка с напряжением ----------
  if (fabs(iBat) < 0.5f) {
    if (!restSinceMs) restSinceMs = now ? now : 1;
    uint32_t rested = now - restSinceMs;
    if (rested >= 10000UL && cellRest >= BATT_FULL_CELL_MV / 1000.0f) {           // полная батарея
      socPct = 100;
      ahSinceFull = 0;
      emptyReached = false;
    } else if (rested >= 120000UL) {
      // 2 минуты покоя — напряжение уже честное, сверяемся с ним.
      // Без скачков: если разошлись больше чем на 5 %, подтягиваем на 0,5 % в секунду.
      float diff = vPct - socPct;
      if (fabs(diff) > 5.0f) socPct += (diff > 0 ? 0.05f : -0.05f);
      if (vPct > 10.0f) emptyReached = false;               // батарею подзарядили
    }
  } else {
    restSinceMs = 0;
  }

  // ---------- 4) отсечка: это и есть 0 % ----------
  // Напряжение берём С ПОПРАВКОЙ на просадку под током: на газу батарея проседает
  // на несколько вольт, и это не значит, что она пустая.
  float vRawComp = vRaw + iBat * (BATT_R_MOHM / 1000.0f) / VBAT_SCALE;
  if (vRawComp <= BATT_EMPTY_MV / 1000.0f) {
    if (!emptySinceMs) emptySinceMs = now ? now : 1;
    if (!emptyReached && now - emptySinceMs >= 5000UL) {    // держится 5 с — не случайный провал
      emptyReached = true;
      // учим реальную ёмкость: сколько отдала батарея от 100 % до отсечки
      if (ahSinceFull > capAh * 0.5f && ahSinceFull < capAh * 1.3f) {
        capAh = ahSinceFull;
        socDirty = true;
      }
    }
  } else {
    emptySinceMs = 0;
  }

  if (emptyReached) {
    if (socPct > 0) socPct -= 0.1f;             // к нулю плавно: 1 % в секунду
  } else if (socPct < 1.0f) {
    socPct = 1.0f;                              // до отсечки не показываем 0 — велосипед ещё едет
  }

  socPct = constrain(socPct, 0.0f, 100.0f);
  battFilt = socPct;
  if ((int)socPct != socSavedInt) socDirty = true;
}

// ---- Запас хода ----
//  остаток А·ч = % заряда × ёмкость; расход А·ч/км — по этой поездке (с включения),
//  когда проехали больше 1 км, иначе — AH_PER_KM_X1000 из настроек.
float    rangeKm = -1;            // −1 — ещё не посчитан
bool     rangeBaseSet = false;
float    rangeAh0 = 0;            // А·ч (нетто) в начале отсчёта
uint32_t rangeCnt0 = 0;           // шаги тахометра в начале отсчёта

void rangeUpdate() {
  if (!socInit) return;
  float ahNet = vd.ah - vd.ahCh;
  if (!rangeBaseSet || ahNet < rangeAh0 - 0.01f) {   // старт или VESC перезагрузился
    rangeAh0 = ahNet;
    rangeCnt0 = sessCounts;
    rangeBaseSet = true;
  }
  float km = (sessCounts - rangeCnt0) * M_PER_TACHO / 1000.0f;
  float ah = ahNet - rangeAh0;
  float ahPerKm = (km >= 1.0f && ah > 0.05f) ? ah / km : AH_PER_KM_X1000 / 1000.0f;
  float remAh = battFilt / 100.0f * capAh;
  rangeKm = remAh / ahPerKm;
  if (rangeKm < 0) rangeKm = 0;
  if (rangeKm > 999) rangeKm = 999;
}

void onVescData(uint32_t now) {
  vescOk = true;
  lastVescOkMs = now;

  // Пробег по тахометру. Отрицательный скачок — VESC перезагрузился, просто пересинхронизируемся.
  if (!tachoInit) {
    lastTacho = vd.tachoAbs;
    tachoInit = true;
  } else {
    int32_t d = vd.tachoAbs - lastTacho;
    lastTacho = vd.tachoAbs;
    if (d > 0 && d < 200000L) sessCounts += (uint32_t)d;
  }

  socUpdate(now);
  rangeUpdate();
}

// =====================================================================
//  Лента, тормоз, DHT
// =====================================================================
// Картинка ленты в момент now.
//  Габарит: вся лента ровно TAIL_IDLE (по умолчанию 20 %).
//  Тормоз: из центра к краям бежит световая волна, остальные точки погашены
//  (яркость фона — BRAKE_MIN, по умолчанию 0). Волна шириной BRAKE_WAVE_WIDTH точек
//  с мягкими краями проходит от центра до края за BRAKE_WAVE_MS и сразу начинается снова.
//  Первая волна стартует в момент нажатия — центр загорается сразу.
//
//   точки:   0 1 2 3 4 | 5 6 7 8 9        (центр ленты между 4 и 5)
//   волна:   ←←←←←←←← центр →→→→→→→→
void stripRender(uint32_t now) {
  if (!brake) {
    fill_solid(leds, STRIP_LEDS, CRGB(TAIL_IDLE, 0, 0));
    return;
  }
  const float W = BRAKE_WAVE_WIDTH / 10.0f;        // ширина волны, точек
  float c = (STRIP_LEDS - 1) / 2.0f;               // центр ленты, в точках
  float travel = c + W;                            // путь гребня: от центра до полного ухода за край
  float frac = (float)((now - brakeStartMs) % BRAKE_WAVE_MS) / BRAKE_WAVE_MS;
  float pos = frac * travel;                       // где сейчас гребень (расстояние от центра)

  for (uint8_t i = 0; i < STRIP_LEDS; i++) {
    float d = fabs(i - c);                         // расстояние точки от центра
    float k = 1.0f - fabs(d - pos) / W;            // 1 — гребень над точкой, 0 — волна далеко
    if (k < 0) k = 0;
    k = k * k * (3 - 2 * k);                       // мягкие края волны
    float lvl = BRAKE_MIN + (TAIL_BRAKE - BRAKE_MIN) * k;
    leds[i] = CRGB((uint8_t)lvl, 0, 0);
  }
}

// waitRadio — дождаться конца передачи по радио: show() на ~0,3 мс отключает прерывания
// и может испортить байт, уходящий на HC-12. Для редких обновлений ждём; для кадров
// анимации стопа (40 в секунду) не ждём, иначе анимация дёргается: редкий испорченный
// пакет телеметрии отбросится по CRC, экран этого не заметит.
void stripShow(bool waitRadio = true) {
  stripRender(millis());
  if (waitRadio) hc12.flush();
  FastLED.show();
  stripDirty = false;
  lastStripMs = millis();
}

void brakeUpdate(uint32_t now) {
  bool raw = analogRead(PIN_BRAKE) < BRAKE_THRESHOLD;
  if (raw != brakeRaw) { brakeRaw = raw; brakeChangeMs = now; }
  if (brakeRaw != brake && now - brakeChangeMs >= BRAKE_DEBOUNCE_MS) {
    brake = brakeRaw;
    if (brake) brakeStartMs = now;                // анимация стопа — с начала
    stripDirty = true;
  }
}

void dhtRead() {
  hc12.flush();
  float t = dht.readTemperature(false, true);   // принудительное чтение
  float h = dht.readHumidity();                  // берёт данные того же чтения
  if (isnan(t) || isnan(h)) {
    if (dhtFails < 255) dhtFails++;
    if (dhtFails >= 3) dhtOk = false;
  } else {
    dhtFails = 0;
    dhtOk = true;
    tAir10 = (int16_t)constrain(lround(t * 10), -400, 800);
    humidity = (uint8_t)constrain(lround(h), 0, 100);
  }
  lastDhtMs = millis();
}

// =====================================================================
//  Радио
// =====================================================================
void sendFrame(uint8_t type, const void *data, uint8_t len) {
  uint8_t hdr[4] = {PROTO_SYNC1, PROTO_SYNC2, type, len};
  uint16_t crc = proto_crc16(0, hdr + 2, 2);
  crc = proto_crc16(crc, (const uint8_t *)data, len);
  hc12.write(hdr, 4);
  hc12.write((const uint8_t *)data, len);
  hc12.write((uint8_t)(crc >> 8));
  hc12.write((uint8_t)crc);
}

void sendTelemetry() {
  Telemetry t;
  t.version  = PROTO_VERSION;
  t.flags    = (vescOk ? TF_VESC_OK : 0) | (brake ? TF_BRAKE : 0) | (dhtOk ? TF_DHT_OK : 0)
             | (ahSinceFull >= 0 ? TF_AH_FULL : 0);

  // Режет ли VESC мощность. Сравниваем так же, как сам контроллер:
  //  * отсечка по напряжению — по напряжению ПОД НАГРУЗКОЙ, как его видит VESC (без калибровки);
  //  * перегрев — температура транзисторов дошла до начала ограничения;
  //  * лимит — ток батареи или мотора у потолка настроек (95 %).
  if (vescOk) {
    float vVesc = vd.vin / VBAT_SCALE;
    if (vVesc <= BATT_EMPTY_MV / 1000.0f || vd.tFet >= VESC_TEMP_START) t.flags |= TF_CUTOFF;
    if (vd.iIn >= VESC_I_BAT_MAX * 0.95f || fabs(vd.iMotor) >= VESC_I_MOT_MAX * 0.95f) t.flags |= TF_LIMIT;
  }
  t.seq      = txSeq++;
  t.fault    = vescOk ? vd.fault : 0;

  if (vescOk) {
    float speed = fabsf((float)vd.erpm) * KMH_PER_ERPM;
    t.speed10   = clamp16(speed * 10);
    t.vbat10    = clamp16(vd.vin * 10);
    t.battPct   = battFilt < 0 ? 0 : (uint8_t)ceilf(battFilt - 0.05f);
    t.iBat10    = clamp16(vd.iIn * 10);
    t.iMot10    = clamp16(vd.iMotor * 10);
    t.powerW    = clamp16(vd.vin * vd.iIn);
    t.duty10    = clamp16(fabsf(vd.duty) * 1000);
    t.tFet10    = clamp16(vd.tFet * 10);
    t.whUsed10  = (uint16_t)constrain(lround(vd.wh * 10), 0, 65535);
    t.whRegen10 = (uint16_t)constrain(lround(vd.whCh * 10), 0, 65535);
  } else {
    t.speed10 = t.vbat10 = t.iBat10 = t.iMot10 = t.powerW = t.duty10 = t.tFet10 = 0;
    t.battPct = 0;
    t.whUsed10 = t.whRegen10 = 0;
  }

  t.tAir10   = tAir10;
  t.humidity = humidity;
  t.tripM    = tripMeters();
  t.odoM     = odoMeters();
  t.tripSec  = tripSeconds();

  // Израсходованные А·ч: с полной зарядки, если она была замечена, иначе — с включения VESC.
  // Рекуперация вычитается.
  float ahUsed = (ahSinceFull >= 0) ? ahSinceFull : (vescOk ? vd.ah - vd.ahCh : 0);
  t.ahUsed100 = (uint16_t)constrain(lround(ahUsed * 100), 0, 65535);

  // Запас хода и «лампочка резерва»
  t.range10 = (rangeKm < 0) ? 0xFFFF : (uint16_t)lround(rangeKm * 10);
  if (rangeKm >= 0 && rangeKm < LOW_RANGE_KM) t.flags |= TF_LOW_RANGE;

  // Обороты колеса: ERPM / число пар полюсов
  t.wheelRpm = vescOk ? (int16_t)constrain(lround(fabs((float)vd.erpm) / (MOTOR_POLES / 2)), 0, 32767) : 0;

  sendFrame(MSG_TELEMETRY, &t, sizeof(t));
}

void radioPoll() {
  while (hc12.available()) {
    if (!radioParser.feed((uint8_t)hc12.read())) continue;
    if (radioParser.type != MSG_COMMAND || radioParser.len != sizeof(Command)) continue;

    Command c;
    memcpy(&c, radioParser.buf, sizeof(c));
    if (cmdSeen && c.seq == lastCmdSeq) continue;   // повтор той же команды
    cmdSeen = true;
    lastCmdSeq = c.seq;

    switch (c.cmd) {
      case CMD_RESET_TRIP:
        tripStartCounts = sessCounts;
        tripStartMs = millis();
        break;
      default: break;
    }
  }
}

// =====================================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_BRAKE, INPUT);

  odoLoad();
  socLoad();
  tripStartMs = millis();

  FastLED.addLeds<WS2811, PIN_STRIP, STRIP_ORDER>(leds, STRIP_LEDS);
  FastLED.setBrightness(255);

  // приветствие: 2 вспышки стоп-сигнала
  for (uint8_t i = 0; i < 2; i++) {
    fill_solid(leds, STRIP_LEDS, CRGB(TAIL_BRAKE, 0, 0)); FastLED.show(); delay(150);
    fill_solid(leds, STRIP_LEDS, CRGB::Black);            FastLED.show(); delay(150);
  }

  dht.begin();
  hc12.begin(HC12_BAUD);
  Serial.begin(VESC_BAUD);

  brakeRaw = brake = analogRead(PIN_BRAKE) < BRAKE_THRESHOLD;
  stripDirty = true;
}

void loop() {
  uint32_t now = millis();

  // ---- VESC ----
  if (vState == V_WAIT) {
    if (vescPoll()) {
      vState = V_IDLE;
      onVescData(now);
    } else if (now - vReqMs > VESC_TIMEOUT_MS) {
      vState = V_IDLE;
    }
  }
  if (vescOk && now - lastVescOkMs > LINK_LOST_MS) vescOk = false;

  // ---- Тормоз и радио ----
  brakeUpdate(now);
  radioPoll();

  // ---- Тихое окно: VESC молчит, можно делать то, что блокирует прерывания ----
  if (vState == V_IDLE) {
    // лента: при изменении, раз в секунду от помех, и 40 кадров/с, пока горит анимированный стоп
    if (stripDirty || now - lastStripMs >= STRIP_REFRESH_MS) stripShow(true);
    else if (brake && now - lastStripMs >= STRIP_FRAME_MS) stripShow(false);

    if (now - lastDhtMs >= DHT_PERIOD_MS) dhtRead();

    if (odoMeters() - odoSavedM >= ODO_SAVE_STEP_M) odoSave();

    if (socDirty) socSave();

    now = millis();
    if (now - lastPollMs >= VESC_POLL_MS) {
      lastPollMs = now;
      vescRequest();
    }
  }

  // ---- Телеметрия вперёд ----
  if (now - lastTxMs >= TX_PERIOD_MS) {
    lastTxMs = now;
    sendTelemetry();
    if (vescOk) digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    else        digitalWrite(LED_BUILTIN, LOW);
  }
}
