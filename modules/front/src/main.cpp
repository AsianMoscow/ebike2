// =====================================================================================
//  ПЕРЕДНИЙ БЛОК ЭЛЕКТРОБАЙКА — Wemos D1 (ESP-12F)
// =====================================================================================
//
//  Принимает по HC-12 пакеты телеметрии от заднего блока (Nano) и показывает их
//  на дисплее ST7789 320x240 (горизонтально).
//
//  Подключение (подробно — в platformio.ini):
//    Дисплей:  SCK→D5  MOSI→D7  CS→D8  DC→D2  RST→RST Wemos  VCC,BL→3V3  GND→GND
//    HC-12:    TXD→D1  RXD→D4  VCC→3V3  GND→GND
//    Кнопка:   D6 ↔ GND
//    Светодиод: D0 → 220 Ом → анод, катод → GND
//
//  Экраны (переключаются коротким нажатием кнопки):
//    1. ГЛАВНЫЙ — скорость крупно, заряд, мощность, поездка, пробег, Вт·ч/км, температуры
//    2. ПОДРОБНО — все цифры телеметрии и качество радиосвязи
//
//  Кнопка:
//    короткое нажатие      — следующий экран
//    удержание 2 секунды   — обнулить поездку (TRIP)
//
//  Светодиод:
//    горит постоянно       — связь с задним блоком и с контроллером есть
//    мигает медленно (1 Гц) — контроллер VESC сообщает об ошибке
//    мигает быстро (4 Гц)   — нет связи с задним блоком
//
//  Подписи на экране латиницей: встроенные шрифты библиотеки не содержат кириллицы.
// =====================================================================================

#include <Arduino.h>
#include <ESP8266WiFi.h>      // только чтобы выключить Wi-Fi: меньше помех и нагрева
#include <SoftwareSerial.h>
#include <TFT_eSPI.h>
#include "proto.h"            // формат радиопакетов — тот же файл, что и у заднего блока
#include "build_info.h"       // FW_VERSION, FW_BUILD — создаётся при сборке (tools/version.py)

// ------------------------- Значения по умолчанию (переопределяются в platformio.ini)
#ifndef HC12_RX_PIN
#define HC12_RX_PIN 5         // D1 — сюда TXD модуля HC-12
#endif
#ifndef HC12_TX_PIN
#define HC12_TX_PIN 2         // D4 — сюда RXD модуля HC-12
#endif
#ifndef HC12_BAUD
#define HC12_BAUD 9600
#endif
#ifndef BUTTON_PIN
#define BUTTON_PIN 12         // D6 — кнопка на GND
#endif
#ifndef LED_PIN
#define LED_PIN 16            // D0 — светодиод через 220 Ом
#endif
#ifndef LONG_PRESS_MS
#define LONG_PRESS_MS 2000
#endif
#ifndef LINK_TIMEOUT_MS
#define LINK_TIMEOUT_MS 3000
#endif
#ifndef POWER_SCALE_W
#define POWER_SCALE_W 2000
#endif
#ifndef SCREEN_ROTATION
#define SCREEN_ROTATION 1
#endif

// ------------------------- Цвета (RGB565)
#define C_BG       TFT_BLACK
#define C_TEXT     TFT_WHITE
#define C_LABEL    0x8410      // серый для подписей
#define C_FRAME    0x31A6      // тёмно-серый для рамок
#define C_ACCENT   0x07FF      // бирюзовый
#define C_GOOD     0x07E0      // зелёный
#define C_WARN     0xFE60      // жёлто-оранжевый
#define C_BAD      0xF800      // красный
#define C_DIM      0x4208      // «погасшие» значения, когда нет связи

// ------------------------- Периферия
SoftwareSerial hc12(HC12_RX_PIN, HC12_TX_PIN);   // программный UART для радио
TFT_eSPI tft;                                    // пины дисплея заданы в platformio.ini
FrameParser parser;                              // разбор радиокадров (proto.h)

// ------------------------- Последние принятые данные
Telemetry tel;                 // последний корректный пакет
bool      haveTel = false;     // был ли хоть один пакет
uint32_t  lastPacketMs = 0;    // когда пришёл последний пакет
bool      linkOk = false;      // связь с задним блоком

// Когда последний раз VESC резал мощность / упирался в лимит (для цвета плитки BAT A)
uint32_t  lastCutoffMs = 0, lastLimitMs = 0;

// Последнее нарисованное состояние значка батареи и полосы мощности
int       lastBattFillW = -1;
uint16_t  lastBattFillCol = 0;
int       lastPbarW = 0;
uint16_t  lastPbarCol = 0xFFFF;

// Качество радиосвязи
uint8_t   lastSeq = 0;
uint32_t  pktTotal = 0, pktLost = 0;
uint16_t  pktPerSec = 0, pktCounter = 0;
uint32_t  rateWindowMs = 0;

// Расход Вт·ч/км: считаем от момента включения переднего блока
bool      whBaseSet = false;
float     whBase = 0;
uint32_t  odoBase = 0;

// ------------------------- Экраны
enum Screen : uint8_t { SCR_MAIN = 0, SCR_DETAIL = 1, SCR_COUNT = 2 };
Screen   screen = SCR_MAIN;
bool     needFullRedraw = true;
bool     needValues = true;

// ------------------------- Кнопка
bool     btnDown = false;
bool     btnLongDone = false;
uint32_t btnChangeMs = 0;
bool     btnRaw = false;

// ------------------------- Отправка команд
uint8_t  cmdSeq = 0;
uint8_t  cmdRepeatLeft = 0;    // команду шлём несколько раз: радио может потерять пакет
uint8_t  cmdPending = 0;
uint32_t cmdLastMs = 0;

// ------------------------- Всплывающее сообщение
char     toastText[24] = "";
uint32_t toastUntil = 0;

// =====================================================================================
//  Вспомогательное
// =====================================================================================

// Короткие названия ошибок VESC (коды из прошивки VESC)
const char *faultName(uint8_t f) {
  switch (f) {
    case 0:  return "OK";
    case 1:  return "OVER VOLTAGE";
    case 2:  return "UNDER VOLTAGE";
    case 3:  return "DRV FAULT";
    case 4:  return "OVER CURRENT";
    case 5:  return "CTRL OVERHEAT";
    case 6:  return "MOTOR OVERHEAT";
    case 7:  return "GATE OVERVOLT";
    case 8:  return "GATE UNDERVOLT";
    case 9:  return "MCU UNDERVOLT";
    case 10: return "WATCHDOG RESET";
    case 18: return "UNBALANCED I";
    default: return "VESC FAULT";
  }
}

uint16_t battColor(uint8_t pct) {
  if (pct > 50) return C_GOOD;
  if (pct > 20) return C_WARN;
  return C_BAD;
}

// Данные VESC в последнем принятом пакете действительны.
// Связь с задним блоком здесь НЕ проверяется: при NO LINK на экране остаются
// последние значения, меняется только строка состояния.
bool vescOk() { return haveTel && (tel.flags & TF_VESC_OK); }

// Вт·ч/км с момента включения; < 0 — пока мало данных
float whPerKm() {
  if (!whBaseSet || !vescOk()) return -1;
  float net = (tel.whUsed10 - tel.whRegen10) / 10.0f - whBase;
  float km = (tel.odoM - odoBase) / 1000.0f;
  if (km < 0.1f) return -1;
  return net / km;
}

void showToast(const char *s, uint16_t ms) {
  strncpy(toastText, s, sizeof(toastText) - 1);
  toastText[sizeof(toastText) - 1] = 0;
  toastUntil = millis() + ms;
  needValues = true;
}

// Вывод строки с заливкой фона: старое значение затирается без мерцания.
// padW — ширина области, которую надо затереть.
//
// Чтобы экран не мигал, поле перерисовывается, только если изменился текст или цвет.
// Кэш хранит последнее нарисованное значение каждого поля (поле = его координаты x,y).
struct FieldCache { int16_t x, y; uint16_t col; char txt[16]; };
const uint8_t FIELD_CACHE_SIZE = 32;
FieldCache fieldCache[FIELD_CACHE_SIZE];
uint8_t fieldCacheUsed = 0;

void fieldCacheClear() { fieldCacheUsed = 0; }

// true — значение не изменилось, рисовать не нужно
bool fieldUnchanged(const char *s, int x, int y, uint16_t fg) {
  for (uint8_t i = 0; i < fieldCacheUsed; i++) {
    FieldCache &c = fieldCache[i];
    if (c.x != x || c.y != y) continue;
    if (c.col == fg && strncmp(c.txt, s, sizeof(c.txt)) == 0) return true;
    c.col = fg;
    strncpy(c.txt, s, sizeof(c.txt) - 1);
    c.txt[sizeof(c.txt) - 1] = 0;
    return false;
  }
  if (fieldCacheUsed < FIELD_CACHE_SIZE) {
    FieldCache &c = fieldCache[fieldCacheUsed++];
    c.x = x; c.y = y; c.col = fg;
    strncpy(c.txt, s, sizeof(c.txt) - 1);
    c.txt[sizeof(c.txt) - 1] = 0;
  }
  return false;
}

void drawField(const char *s, int x, int y, uint8_t font, uint8_t datum, uint16_t fg, int padW) {
  if (fieldUnchanged(s, x, y, fg)) return;
  tft.setTextDatum(datum);
  tft.setTextColor(fg, C_BG);
  tft.setTextPadding(padW);
  tft.drawString(s, x, y, font);
  tft.setTextPadding(0);
}

// =====================================================================================
//  ГЛАВНЫЙ ЭКРАН — 320x240, горизонтально, в стиле приборки VESC Tool
//
//   слева  — стрелочный спидометр 0..SPEED_SCALE_MAX км/ч, в центре скорость цифрами
//   справа вверху — батарейка как в телефоне (% внутри), левее — «лампочка резерва»
//                   (мигает красным, когда запас хода < LOW_RANGE_KM — считает задний блок)
//   справа — тахометр: на одном круге обороты колеса (риски + клин-стрелка)
//            и мощность (цветная дуга внутри: оранжевая — тяга, зелёная — рекуперация);
//            обороты цифрами в центре, мощность цифрами под кругом
//   внизу спидометра, в разрыве шкалы — строка состояния (READY / BRAKE / NO LINK ...)
//   нижняя полоса (y 202..239), 4 колонки:
//     x 0..75 ODO km | 76..151 TRIP km | 152..243 TIME (время поездки) | 244..319 AIR °C (DHT22)
//
//  Шкалы рисуются один раз. Меняются только: стрелка (короткий клин у края шкалы,
//  стирается и рисуется заново только при сдвиге), цифры, дуга мощности, батарейка, лампа.
//  Кольца по радиусу не пересекаются, поэтому ничего ничего не затирает:
//
//   спидометр, радиусы от центра (SG_R = 96, центр 115,97):
//      94..96   тонкий внешний обод
//      86..94   риски шкалы (через 5 км/ч, длинные через 10)
//      66..84   клин-стрелка
//      46..62   подписи шкалы 0, 10, 20 ...
//       0..42   скорость цифрами, «km/h»
//   угол шкалы: 0 км/ч — внизу слева (45°), максимум — внизу справа (315°),
//   внизу разрыв 90°, в нём строка состояния
//
//   тахометр, радиусы от центра (TG_R = 50, центр 267,94):
//      43..50   риски оборотов (через 50 об/мин, длинные через 100)
//      33..42   клин-стрелка оборотов
//      24..31   дуга мощности
//       0..20   обороты цифрами и «rpm»
//   под кругом (y 136..162) — мощность цифрами, «1234W»
//
//   верхний правый угол: лампа — круг r=9 с центром (237,16);
//                        батарейка — корпус x 258..311, y 5..26, «плюсик» справа
// =====================================================================================

#ifndef SPEED_SCALE_MAX
#define SPEED_SCALE_MAX 60          // максимум шкалы спидометра, км/ч (кратно 10)
#endif

const int SG_CX = 115, SG_CY = 97, SG_R = 96;               // спидометр
#ifndef RPM_SCALE_MAX
#define RPM_SCALE_MAX 600           // максимум шкалы тахометра, об/мин (кратно 100)
#endif
const int TG_CX = 267, TG_CY = 94, TG_R = 50;               // тахометр
const int BAT_X = 258, BAT_Y = 5, BAT_W = 54, BAT_H = 22;   // батарейка
const int LAMP_X = 237, LAMP_Y = 16, LAMP_R = 9;            // лампочка резерва
const int STRIP_Y = 202;                                    // нижняя полоса ODO | TRIP | TIME
const int ARC_START = 45, ARC_END = 315;                    // углы шкал (0° — низ, по часовой)

float    lastNeedleA = -1;          // угол нарисованной стрелки (-1 — не нарисована)
int      needleX[3], needleY[3];    // её вершины — чтобы стереть ровно её
float    lastTachoA = -1;           // угол нарисованной стрелки тахометра
int      tachoX[3], tachoY[3];
int      lastBattPct = -2;          // нарисованная батарейка (−2 — не нарисована)
uint16_t lastBattCol = 0;
int      lastPowerEnd = -1;         // нарисованная дуга мощности: конец (угол) и цвет
uint16_t lastPowerCol = 0;
int      lampState = -1;            // лампа: −1 — не нарисована, 0 — погашена, 1 — горит

// Точка на окружности. Угол как в TFT_eSPI::drawArc: 0° — низ, растёт по часовой.
static void polar(int cx, int cy, float r, float aDeg, int &x, int &y) {
  float a = aDeg * DEG_TO_RAD;
  x = cx - (int)lroundf(r * sinf(a));
  y = cy + (int)lroundf(r * cosf(a));
}

static float rpmAngle(float rpm) {
  if (rpm < 0) rpm = 0;
  if (rpm > RPM_SCALE_MAX) rpm = RPM_SCALE_MAX;
  return ARC_START + (ARC_END - ARC_START) * rpm / RPM_SCALE_MAX;
}

static float speedAngle(float kmh) {
  if (kmh < 0) kmh = 0;
  if (kmh > SPEED_SCALE_MAX) kmh = SPEED_SCALE_MAX;
  return ARC_START + (ARC_END - ARC_START) * kmh / SPEED_SCALE_MAX;
}

void drawMainStatic() {
  tft.fillScreen(C_BG);

  // ---- спидометр: обод, риски, подписи ----
  tft.drawArc(SG_CX, SG_CY, SG_R, SG_R - 2, ARC_START, ARC_END, C_FRAME, C_BG, false);
  for (int v = 0; v <= SPEED_SCALE_MAX; v += 5) {
    float a = speedAngle(v);
    bool major = (v % 10 == 0);
    int x1, y1, x2, y2;
    polar(SG_CX, SG_CY, SG_R - 2, a, x1, y1);
    polar(SG_CX, SG_CY, major ? SG_R - 10 : SG_R - 6, a, x2, y2);   // риски r 86..94 / 90..94
    uint16_t c = major ? C_TEXT : C_LABEL;
    tft.drawLine(x1, y1, x2, y2, c);
    if (major) {                                   // риска потолще
      tft.drawLine(x1 + 1, y1, x2 + 1, y2, c);
      int lx, ly;
      polar(SG_CX, SG_CY, 54, a, lx, ly);                         // подписи r 46..62
      char lb[4];
      snprintf(lb, sizeof(lb), "%d", v);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(C_LABEL, C_BG);
      tft.drawString(lb, lx, ly, 2);
    }
  }
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("km/h", SG_CX, SG_CY + 22, 2);

  // ---- тахометр: риски оборотов ----
  for (int v = 0; v <= RPM_SCALE_MAX; v += 50) {
    float a = rpmAngle(v);
    bool major = (v % 100 == 0);
    int x1, y1, x2, y2;
    polar(TG_CX, TG_CY, TG_R, a, x1, y1);
    polar(TG_CX, TG_CY, major ? TG_R - 7 : TG_R - 4, a, x2, y2);    // r 43..50 / 46..50
    tft.drawLine(x1, y1, x2, y2, major ? C_TEXT : C_LABEL);
  }
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("rpm", TG_CX, TG_CY + 7, 1);                        // y +7..+15

  // ---- батарейка: корпус и «плюсик» ----
  tft.drawRoundRect(BAT_X, BAT_Y, BAT_W, BAT_H, 3, C_TEXT);
  tft.fillRect(BAT_X + BAT_W, BAT_Y + 7, 3, BAT_H - 14, C_TEXT);

  // ---- нижняя полоса: линия и подписи (шрифт 1, 8 px) ----
  tft.drawFastHLine(0, STRIP_Y - 2, 320, C_FRAME);
  tft.drawFastVLine(76,  STRIP_Y, 38, C_FRAME);
  tft.drawFastVLine(152, STRIP_Y, 38, C_FRAME);
  tft.drawFastVLine(244, STRIP_Y, 38, C_FRAME);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("ODO, km",  38,  STRIP_Y + 1, 1);
  tft.drawString("TRIP, km", 114, STRIP_Y + 1, 1);
  tft.drawString("TIME",     198, STRIP_Y + 1, 1);
  tft.drawString("AIR, C",   282, STRIP_Y + 1, 1);

  lastNeedleA = -1;
  lastTachoA = -1;
  lastBattPct = -2;
  lastPowerEnd = -1;
  lampState = -1;
}

// Клин-стрелка тахометра: остриё r=33, основание r=42 (±7°)
void drawTachoNeedle(float a) {
  if (lastTachoA >= 0 && fabsf(a - lastTachoA) < 0.7f) return;
  if (lastTachoA >= 0)
    tft.fillTriangle(tachoX[0], tachoY[0], tachoX[1], tachoY[1], tachoX[2], tachoY[2], C_BG);
  polar(TG_CX, TG_CY, 33, a,     tachoX[0], tachoY[0]);
  polar(TG_CX, TG_CY, 42, a - 7, tachoX[1], tachoY[1]);
  polar(TG_CX, TG_CY, 42, a + 7, tachoX[2], tachoY[2]);
  tft.fillTriangle(tachoX[0], tachoY[0], tachoX[1], tachoY[1], tachoX[2], tachoY[2], C_ACCENT);
  lastTachoA = a;
}

// Батарейка как в телефоне: заливка по уровню, цифры внутри.
// Перерисовывается целиком, только когда сменился % или цвет.
void drawBatteryIcon(bool ok, int pct) {
  uint16_t col = ok ? battColor(pct) : C_DIM;
  if (pct == lastBattPct && col == lastBattCol) return;
  const int ix = BAT_X + 2, iy = BAT_Y + 2, iw = BAT_W - 4, ih = BAT_H - 4;   // внутренность корпуса
  int fw = ok ? iw * pct / 100 : 0;
  tft.fillRect(ix, iy, iw, ih, C_BG);
  if (fw > 0) tft.fillRect(ix, iy, fw, ih, col);
  char buf[8];
  if (ok) snprintf(buf, sizeof(buf), "%d%%", pct); else strcpy(buf, "--%");
  // цифры поверх заливки без фона; если центр батарейки залит — тёмные цифры, иначе светлые
  bool centerFilled = fw > iw / 2;
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(centerFilled ? C_BG : C_TEXT);
  tft.drawString(buf, BAT_X + BAT_W / 2, BAT_Y + BAT_H / 2 + 1, 2);
  lastBattPct = pct;
  lastBattCol = col;
}

// «Лампочка резерва» как на приборке Жигулей: погашенная — тёмно-красная, горящая — красная с бликом.
void drawLamp(bool on) {
  if ((int)on == lampState) return;
  tft.fillCircle(LAMP_X, LAMP_Y, LAMP_R, on ? C_BAD : 0x3000);
  tft.drawCircle(LAMP_X, LAMP_Y, LAMP_R, on ? 0xFC10 : C_FRAME);
  if (on) tft.fillCircle(LAMP_X - 3, LAMP_Y - 3, 2, 0xFDF7);   // блик
  lampState = on;
}

// Мигание лампы — вызывается из loop() постоянно, независимо от пакетов: 1 Гц
void lampPoll(uint32_t now) {
  if (screen != SCR_MAIN || needFullRedraw) return;
  bool low = haveTel && (tel.flags & TF_LOW_RANGE);
  drawLamp(low && ((now / 500) % 2 == 0));
}

// Клин-стрелка у края шкалы: остриё на r=66, основание на r=84 (±5°)
void drawNeedle(float a) {
  if (lastNeedleA >= 0 && fabsf(a - lastNeedleA) < 0.5f) return;   // не сдвинулась
  if (lastNeedleA >= 0)
    tft.fillTriangle(needleX[0], needleY[0], needleX[1], needleY[1], needleX[2], needleY[2], C_BG);
  polar(SG_CX, SG_CY, 66, a,     needleX[0], needleY[0]);
  polar(SG_CX, SG_CY, 84, a - 5, needleX[1], needleY[1]);
  polar(SG_CX, SG_CY, 84, a + 5, needleX[2], needleY[2]);
  tft.fillTriangle(needleX[0], needleY[0], needleX[1], needleY[1], needleX[2], needleY[2], C_ACCENT);
  lastNeedleA = a;
}

void drawMainValues() {
  char buf[16];
  bool ok = vescOk();

  // ---- скорость: стрелка и цифры ----
  float kmh = ok ? tel.speed10 / 10.0f : 0;
  drawNeedle(speedAngle(kmh));
  int speed = (int)lroundf(kmh);
  if (speed > 99) speed = 99;
  snprintf(buf, sizeof(buf), "%d", speed);
  drawField(buf, SG_CX, SG_CY - 30, 7, TC_DATUM, ok ? C_TEXT : C_DIM, 80);   // x ±40, y -30..+18

  // ---- батарейка ----
  drawBatteryIcon(ok, ok ? tel.battPct : 0);

  // ---- тахометр: стрелка оборотов и обороты цифрами в центре ----
  int rpm = ok ? tel.wheelRpm : 0;
  drawTachoNeedle(rpmAngle(rpm));
  snprintf(buf, sizeof(buf), "%d", rpm);
  drawField(buf, TG_CX, TG_CY - 12, 2, TC_DATUM, ok ? C_TEXT : C_DIM, 36);   // y -12..+4

  // ---- тахометр: дуга мощности (r 24..31), перерисовка только при изменении ----
  int p = ok ? tel.powerW : 0;
  long ap = labs(p);
  if (ap > POWER_SCALE_W) ap = POWER_SCALE_W;
  int pend = ARC_START + (int)((ARC_END - ARC_START) * ap / POWER_SCALE_W);
  uint16_t pcol = p >= 0 ? C_WARN : C_GOOD;            // оранжевая — тяга, зелёная — рекуперация
  if (abs(pend - lastPowerEnd) >= 2 || pcol != lastPowerCol) {
    if (pend > ARC_START)
      tft.drawArc(TG_CX, TG_CY, 31, 24, ARC_START, pend, pcol, C_BG, false);
    if (pend < ARC_END)
      tft.drawArc(TG_CX, TG_CY, 31, 24, pend, ARC_END, C_FRAME, C_BG, false);
    lastPowerEnd = pend;
    lastPowerCol = pcol;
  }

  // ---- мощность цифрами под кругом ----
  if (ok) snprintf(buf, sizeof(buf), "%dW", p); else strcpy(buf, "-W");
  drawField(buf, TG_CX, TG_CY + 42, 4, TC_DATUM, ok ? (p < 0 ? C_GOOD : C_TEXT) : C_DIM, 88);   // y 136..162

  // ---- нижняя полоса: значения шрифтом 4 (y 212..238), ячейка каждого — внутри своей колонки.
  //      Точность подобрана так, чтобы число влезало: цифра шрифта 4 = 14 px.
  uint16_t sc = haveTel ? C_TEXT : C_DIM;
  float odo = tel.odoM / 1000.0f, trip = tel.tripM / 1000.0f;
  if (!haveTel)          strcpy(buf, "-");
  else if (odo < 1000)   snprintf(buf, sizeof(buf), "%.1f", odo);        // 999.9  (63 px)
  else                   snprintf(buf, sizeof(buf), "%.0f", odo);        // 12345  (70 px)
  drawField(buf, 38, STRIP_Y + 10, 4, TC_DATUM, sc, 72);
  if (!haveTel)          strcpy(buf, "-");
  else if (trip < 100)   snprintf(buf, sizeof(buf), "%.2f", trip);       // 99.99  (63 px)
  else                   snprintf(buf, sizeof(buf), "%.1f", trip);       // 123.4
  drawField(buf, 114, STRIP_Y + 10, 4, TC_DATUM, sc, 72);
  if (!haveTel)          strcpy(buf, "-");
  else {
    uint32_t tripSec = tel.tripSec;                    // время поездки считает задний блок
    snprintf(buf, sizeof(buf), "%u:%02u:%02u", (unsigned)(tripSec / 3600), (unsigned)(tripSec / 60 % 60), (unsigned)(tripSec % 60));
  }
  drawField(buf, 198, STRIP_Y + 10, 4, TC_DATUM, sc, 88);             // 1:23:45 (84 px)
  bool dhtOk = haveTel && (tel.flags & TF_DHT_OK);
  if (dhtOk) snprintf(buf, sizeof(buf), "%.1f", tel.tAir10 / 10.0f); else strcpy(buf, "-");
  drawField(buf, 282, STRIP_Y + 10, 4, TC_DATUM, dhtOk ? C_TEXT : C_DIM, 72);   // -12.3 (58 px)
}

// Строка состояния. На главном экране — в разрыве шкалы спидометра (ячейка x 60..170, y 171..187),
// на экране «Подробно» — справа от заголовка (ячейка x 134..314).
void drawStatusLine() {
  const char *msg;
  uint16_t col;
  uint32_t now = millis();

  if (now < toastUntil)                        { msg = toastText;              col = C_ACCENT; }
  else if (!linkOk)                            { msg = "NO LINK";              col = C_BAD; }
  else if (!(tel.flags & TF_VESC_OK))          { msg = "NO VESC";              col = C_BAD; }
  else if (tel.fault)                          { msg = faultName(tel.fault);   col = C_BAD; }
  else if (tel.flags & TF_BRAKE)               { msg = "BRAKE";                col = C_BAD; }
  else                                         { msg = "READY";                col = C_GOOD; }

  if (screen == SCR_MAIN) drawField(msg, SG_CX, SG_CY + 74, 2, TC_DATUM, col, 110);
  else                    drawField(msg, 314, 6, 2, TR_DATUM, col, 180);
}

// =====================================================================================
//  ЭКРАН «ПОДРОБНО» — 320x240, две колонки по 160 px, 7 строк по 29 px
//
//   строка i:  подпись (шрифт 2) x+6 .. ~x+76, y+4 .. y+20
//              значение (шрифт 4) ячейка x+84 .. x+154, y-4 .. y+22
//              разделитель y+24
// =====================================================================================
const char *DETAIL_LABELS[] = {
  "Speed km/h", "Batt V",  "Batt %",   "Batt A",   "Motor A",  "Power W", "Duty %",
  "Ctrl C",     "Air C",   "Humid %",  "Used Wh",  "Regen Wh", "Used Ah",  "Radio p/s",
};
const uint8_t DETAIL_ROWS = sizeof(DETAIL_LABELS) / sizeof(DETAIL_LABELS[0]);
const uint8_t DETAIL_PER_COL = 7;
const int DETAIL_Y0 = 34, DETAIL_STEP = 29;

int detailX(uint8_t i) { return (i / DETAIL_PER_COL) * 160; }
int detailY(uint8_t i) { return DETAIL_Y0 + (i % DETAIL_PER_COL) * DETAIL_STEP; }

void drawDetailStatic() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("DETAILS", 6, 6, 2);
  tft.drawFastHLine(0, 26, 320, C_FRAME);
  tft.drawFastVLine(159, 30, 204, C_FRAME);   // разделитель колонок
  for (uint8_t i = 0; i < DETAIL_ROWS; i++) {
    int x = detailX(i), y = detailY(i);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(DETAIL_LABELS[i], x + 6, y + 4, 2);
    tft.drawFastHLine(x + 6, y + 24, 148, C_FRAME);
  }
}

void drawDetailValues() {
  char buf[16];
  bool ok = vescOk();
  bool dht = haveTel && (tel.flags & TF_DHT_OK);

  for (uint8_t i = 0; i < DETAIL_ROWS; i++) {
    bool valid = ok;
    switch (i) {
      case 0:  snprintf(buf, sizeof(buf), "%.1f", tel.speed10 / 10.0f); break;
      case 1:  snprintf(buf, sizeof(buf), "%.1f", tel.vbat10 / 10.0f); break;
      case 2:  snprintf(buf, sizeof(buf), "%u", tel.battPct); break;
      case 3:  snprintf(buf, sizeof(buf), "%.1f", tel.iBat10 / 10.0f); break;
      case 4:  snprintf(buf, sizeof(buf), "%.1f", tel.iMot10 / 10.0f); break;
      case 5:  snprintf(buf, sizeof(buf), "%d", tel.powerW); break;
      case 6:  snprintf(buf, sizeof(buf), "%.0f", tel.duty10 / 10.0f); break;
      case 7:  snprintf(buf, sizeof(buf), "%.0f", tel.tFet10 / 10.0f); break;
      case 8:  snprintf(buf, sizeof(buf), "%.1f", tel.tAir10 / 10.0f); valid = dht; break;
      case 9:  snprintf(buf, sizeof(buf), "%u", tel.humidity); valid = dht; break;
      case 10: snprintf(buf, sizeof(buf), "%.0f", tel.whUsed10 / 10.0f); break;
      case 11: snprintf(buf, sizeof(buf), "%.0f", tel.whRegen10 / 10.0f); break;
      case 12: snprintf(buf, sizeof(buf), "%.2f", tel.ahUsed100 / 100.0f); valid = haveTel; break;
      case 13: snprintf(buf, sizeof(buf), "%u", pktPerSec); valid = true; break;
    }
    if (!valid) strcpy(buf, "-");
    drawField(buf, detailX(i) + 154, detailY(i) - 4, 4, TR_DATUM, valid ? C_TEXT : C_DIM, 70);
  }
}

// =====================================================================================
//  Перерисовка
// =====================================================================================
void redraw() {
  if (needFullRedraw) {
    if (screen == SCR_MAIN) drawMainStatic(); else drawDetailStatic();
    needFullRedraw = false;
    fieldCacheClear();          // экран очищен — все поля рисуем заново
    lastBattFillW = -1;
    lastPbarW = 0;
    lastPbarCol = 0xFFFF;
    needValues = true;
  }
  if (!needValues) return;
  needValues = false;

  if (screen == SCR_MAIN) {
    drawMainValues();
  } else {
    drawDetailValues();
  }
  drawStatusLine();
}

// =====================================================================================
//  Радио: приём телеметрии и отправка команд
// =====================================================================================
void onTelemetry(const Telemetry &t) {
  // учёт потерянных пакетов по счётчику seq
  if (haveTel) {
    uint8_t gap = (uint8_t)(t.seq - lastSeq);
    if (gap > 1 && gap < 50) pktLost += gap - 1;
  }
  lastSeq = t.seq;
  pktTotal++;
  pktCounter++;

  tel = t;
  haveTel = true;
  lastPacketMs = millis();
  linkOk = true;

  // база для Вт·ч/км; если VESC перезагрузился (Вт·ч упали) — берём базу заново
  if (t.flags & TF_VESC_OK) {
    float net = (t.whUsed10 - t.whRegen10) / 10.0f;
    if (!whBaseSet || net < whBase || t.odoM < odoBase) {
      whBase = net;
      odoBase = t.odoM;
      whBaseSet = true;
    }
  }
  needValues = true;
}

void radioPoll() {
  while (hc12.available()) {
    if (!parser.feed((uint8_t)hc12.read())) continue;
    if (parser.type == MSG_TELEMETRY && parser.len == sizeof(Telemetry)) {
      Telemetry t;
      memcpy(&t, parser.buf, sizeof(t));
      if (t.version == PROTO_VERSION) onTelemetry(t);
    }
  }
}

void sendFrame(uint8_t type, const void *data, uint8_t len) {
  uint8_t hdr[4] = {PROTO_SYNC1, PROTO_SYNC2, type, len};
  uint16_t crc = proto_crc16(0, hdr + 2, 2);
  crc = proto_crc16(crc, (const uint8_t *)data, len);
  hc12.write(hdr, 4);
  hc12.write((const uint8_t *)data, len);
  hc12.write((uint8_t)(crc >> 8));
  hc12.write((uint8_t)crc);
}

// Поставить команду в очередь: уйдёт 3 раза с интервалом 150 мс, задний блок выполнит один раз
void queueCommand(uint8_t cmd) {
  cmdPending = cmd;
  cmdSeq++;
  cmdRepeatLeft = 3;
  cmdLastMs = 0;
}

void commandPoll(uint32_t now) {
  if (!cmdRepeatLeft || now - cmdLastMs < 150) return;
  Command c = {cmdPending, cmdSeq};
  sendFrame(MSG_COMMAND, &c, sizeof(c));
  cmdLastMs = now;
  cmdRepeatLeft--;
}

// =====================================================================================
//  Кнопка (антидребезг 30 мс)
// =====================================================================================
void buttonPoll(uint32_t now) {
  bool raw = digitalRead(BUTTON_PIN) == LOW;     // нажата = замкнута на GND
  if (raw != btnRaw) { btnRaw = raw; btnChangeMs = now; }
  if (now - btnChangeMs < 30) return;

  if (btnRaw && !btnDown) {                      // нажали
    btnDown = true;
    btnLongDone = false;
  } else if (btnRaw && btnDown && !btnLongDone && now - btnChangeMs >= LONG_PRESS_MS) {
    btnLongDone = true;                          // удерживают 2 с: обнулить поездку
    queueCommand(CMD_RESET_TRIP);
    whBaseSet = false;
    showToast("TRIP RESET", 2000);
  } else if (!btnRaw && btnDown) {               // отпустили
    btnDown = false;
    if (!btnLongDone) {                          // короткое нажатие: следующий экран
      screen = (Screen)((screen + 1) % SCR_COUNT);
      needFullRedraw = true;
    }
  }
}

// =====================================================================================
//  Светодиод
// =====================================================================================
void ledPoll(uint32_t now) {
  bool on;
  if (!linkOk)                         on = (now / 125) % 2;   // 4 Гц — нет связи
  else if (vescOk() && tel.fault)      on = (now / 500) % 2;   // 1 Гц — ошибка VESC
  else                                 on = true;               // всё хорошо
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// =====================================================================================
void setup() {
  // Wi-Fi не нужен — выключаем
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();

  Serial.begin(115200);          // отладка через USB
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  tft.init();
  tft.setRotation(SCREEN_ROTATION);

  // TFT_eSPI при старте отдаёт GPIO12 (D6) под MISO аппаратного SPI.
  // Дисплей ничего не передаёт обратно, поэтому забираем пин под кнопку.
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  hc12.begin(HC12_BAUD);

  // заставка
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("CAMRY 3.5", 160, 100, 4);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("waiting for rear unit...", 160, 135, 2);
  char ver[32];
  snprintf(ver, sizeof(ver), "v%s  build %d", FW_VERSION, FW_BUILD);
  tft.drawString(ver, 160, 215, 2);
  delay(800);

  rateWindowMs = millis();
  needFullRedraw = true;
}

void loop() {
  uint32_t now = millis();

  radioPoll();
  buttonPoll(now);
  commandPoll(now);
  ledPoll(now);
  lampPoll(now);

  // потеря связи
  if (linkOk && now - lastPacketMs > LINK_TIMEOUT_MS) {
    linkOk = false;
    needValues = true;
  }

  // пакетов в секунду
  if (now - rateWindowMs >= 1000) {
    pktPerSec = pktCounter;
    pktCounter = 0;
    rateWindowMs = now;
    needValues = true;          // раз в секунду: часы на главном, радио на «Подробно»
  }

  // погасить всплывающее сообщение
  if (toastUntil && now >= toastUntil) {
    toastUntil = 0;
    needValues = true;
  }

  redraw();
}
