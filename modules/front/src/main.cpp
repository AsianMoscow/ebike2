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
#ifndef LINK_WARN_MS
#define LINK_WARN_MS 30000    // 30 с без пакетов — жёлтый статус LINK?
#endif
#ifndef LINK_TIMEOUT_MS
#define LINK_TIMEOUT_MS 60000 // больше минуты без пакетов — красный NO LINK
#endif
#ifndef POWER_SCALE_W
#define POWER_SCALE_W 2000
#endif
#ifndef SCREEN_ROTATION
#define SCREEN_ROTATION 1
#endif

// ------------------------- Цвета (RGB565): неоновая тёмная тема
#define C_BG       0x0842      // почти чёрный с синим отливом
#define C_PANEL    0x10A4      // подложка карточек
#define C_PANEL_HI 0x18E7      // чуть более светлая подложка (бейджи, полосы)
#define C_TEXT     0xFFFF      // основной текст
#define C_LABEL    0x9D3A      // светлый лавандовый для подписей
#define C_FRAME    0x2968      // приглушённая рамка карточек
#define C_ACCENT   0x07FF      // неоновый cyan
#define C_CYAN_DIM 0x0453      // тёмный cyan для внешнего «свечения»
#define C_MAGENTA  0xF81F      // неоновая magenta
#define C_MAG_DIM  0x8010      // тёмная magenta для «свечения»
#define C_VIOLET   0xA81F      // фиолетовый акцент
#define C_GOOD     0x2FEA      // неоновый зелёный
#define C_WARN     0xFE60      // жёлто-оранжевый
#define C_ORANGE   0xFD20      // оранжевый (тяга)
#define C_BAD      0xF810      // красный
#define C_DIM      0x528A      // «погасшие» значения, когда нет связи

// ------------------------- Периферия
SoftwareSerial hc12(HC12_RX_PIN, HC12_TX_PIN);   // программный UART для радио
TFT_eSPI tft;                                    // пины дисплея заданы в platformio.ini
FrameParser parser;                              // разбор радиокадров (proto.h)

// ------------------------- Последние принятые данные
Telemetry tel;                 // последний корректный пакет
bool      haveTel = false;     // был ли хоть один пакет
uint32_t  lastPacketMs = 0;    // когда пришёл последний пакет
bool      linkOk = false;      // связь с задним блоком (есть пакеты не дольше LINK_TIMEOUT_MS)
bool      linkWarn = false;    // предупреждение: пакетов нет дольше LINK_WARN_MS

// Когда последний раз VESC резал мощность / упирался в лимит (для цвета плитки BAT A)
uint32_t  lastCutoffMs = 0, lastLimitMs = 0;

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
struct FieldCache { int16_t x, y; uint16_t fg, bg; char txt[16]; };
const uint8_t FIELD_CACHE_SIZE = 32;
FieldCache fieldCache[FIELD_CACHE_SIZE];
uint8_t fieldCacheUsed = 0;

void fieldCacheClear() { fieldCacheUsed = 0; }

// true — значение, цвет и фон не изменились, рисовать не нужно
bool fieldUnchanged(const char *s, int x, int y, uint16_t fg, uint16_t bg) {
  for (uint8_t i = 0; i < fieldCacheUsed; i++) {
    FieldCache &c = fieldCache[i];
    if (c.x != x || c.y != y) continue;
    if (c.fg == fg && c.bg == bg && strncmp(c.txt, s, sizeof(c.txt)) == 0) return true;
    c.fg = fg;
    c.bg = bg;
    strncpy(c.txt, s, sizeof(c.txt) - 1);
    c.txt[sizeof(c.txt) - 1] = 0;
    return false;
  }
  if (fieldCacheUsed < FIELD_CACHE_SIZE) {
    FieldCache &c = fieldCache[fieldCacheUsed++];
    c.x = x; c.y = y; c.fg = fg; c.bg = bg;
    strncpy(c.txt, s, sizeof(c.txt) - 1);
    c.txt[sizeof(c.txt) - 1] = 0;
  }
  return false;
}

// bg — фон карточки, он же затирает старое значение при перерисовке поля
void drawField(const char *s, int x, int y, uint8_t font, uint8_t datum, uint16_t fg, int padW, uint16_t bg = C_BG) {
  if (fieldUnchanged(s, x, y, fg, bg)) return;
  tft.setTextDatum(datum);
  tft.setTextColor(fg, bg);
  tft.setTextPadding(padW);
  tft.drawString(s, x, y, font);
  tft.setTextPadding(0);
}

// =====================================================================================
//  ГЛАВНЫЙ ЭКРАН — 320x240, неоновая тёмная тема
//
//  верхняя строка: бейдж статуса (READY / BRAKE / NO LINK / ошибка VESC)
//                  и название EBIKE//OS
//  слева  — карточка SPEED: неоновая дуга-прогресс 0..SPEED_SCALE_MAX, крупные цифры
//  справа — две карточки: BATTERY (% + полоса заряда + лампа резерва)
//                        и MOTOR (обороты, мощность, полоса тяги/рекуперации)
//  снизу  — 4 карточки: ODO km | TRIP km | TIME | AIR C
//
//  Статика рисуется один раз (drawMainStatic), значения — только при изменении
//  (drawField + кэш полей). Дуга скорости, полоса батареи и полоса мощности
//  перерисовываются отдельно и только при изменении.
// =====================================================================================

#ifndef SPEED_SCALE_MAX
#define SPEED_SCALE_MAX 60          // максимум шкалы спидометра, км/ч (кратно 10)
#endif
#ifndef RPM_SCALE_MAX
#define RPM_SCALE_MAX 600           // максимум шкалы тахометра, об/мин (кратно 100)
#endif

const int HERO_X = 4, HERO_Y = 28, HERO_W = 188, HERO_H = 146;
const int SG_CX = HERO_X + HERO_W / 2;       // центр дуги скорости
const int SG_CY = 102, SG_R = 64;            // центр и радиус дуги скорости
const int RIGHT_X = 196, RIGHT_W = 120;
const int BATT_Y = 28, BATT_H = 68;
const int MOTOR_Y = 102, MOTOR_H = 72;
const int LAMP_X = RIGHT_X + RIGHT_W - 10, LAMP_Y = BATT_Y + 8, LAMP_R = 4;
const int STRIP_Y = 180, STRIP_H = 56;
const int CARD_X[4] = {3, 80, 155, 250};
const int CARD_W[4] = {74, 72, 92, 66};
const uint16_t CARD_COL[4] = {C_ACCENT, C_MAGENTA, C_VIOLET, C_ORANGE};
const char *CARD_LABEL[4] = {"ODO km", "TRIP km", "TIME", "AIR C"};
const int ARC_START = 45, ARC_END = 315;     // углы шкалы (0° — низ, по часовой)
const int STATUS_Y = 4, STATUS_H = 21;
const int STATUS_X_MAIN = 4, STATUS_W_MAIN = 176;
const int STATUS_X_DETAIL = 150, STATUS_W_DETAIL = 166;   // справа оставлено место под версию FW

// Кэши динамических элементов
int      lastSpeedEnd = -1;
uint16_t lastSpeedCol = 0;
int      lastBattPct = -2;
uint16_t lastBattCol = 0;
int      lastMotorVal = -99999;
uint16_t lastMotorCol = 0;
int      lampState = -1;
char     lastStatusMsg[24] = "";
uint16_t lastStatusCol = 0;
int      lastStatusScreen = -1;

// Точка на окружности. Угол как в TFT_eSPI::drawArc: 0° — низ, растёт по часовой.
static void polar(int cx, int cy, float r, float aDeg, int &x, int &y) {
  float a = aDeg * DEG_TO_RAD;
  x = cx - (int)lroundf(r * sinf(a));
  y = cy + (int)lroundf(r * cosf(a));
}

static float speedAngle(float kmh) {
  if (kmh < 0) kmh = 0;
  if (kmh > SPEED_SCALE_MAX) kmh = SPEED_SCALE_MAX;
  return ARC_START + (ARC_END - ARC_START) * kmh / SPEED_SCALE_MAX;
}

// Карточка: скруглённая подложка и рамка
void drawPanel(int x, int y, int w, int h, uint16_t fill, uint16_t border) {
  tft.fillRoundRect(x, y, w, h, 6, fill);
  tft.drawRoundRect(x, y, w, h, 6, border);
}

void resetMainCaches() {
  lastSpeedEnd = -1;
  lastSpeedCol = 0;
  lastBattPct = -2;
  lastBattCol = 0;
  lastMotorVal = -99999;
  lastMotorCol = 0;
  lampState = -1;
}

void resetStatusCache() {
  lastStatusMsg[0] = 0;
  lastStatusCol = 0;
  lastStatusScreen = -1;
}

void drawMainStatic() {
  tft.fillScreen(C_BG);

  // ---- верхняя строка: бейдж статуса и название ----
  drawPanel(STATUS_X_MAIN, STATUS_Y, STATUS_W_MAIN, STATUS_H, C_PANEL, C_FRAME);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_MAGENTA, C_BG);
  tft.drawString("EBIKE//OS", 316, 6, 2);

  // ---- карточка скорости ----
  drawPanel(HERO_X, HERO_Y, HERO_W, HERO_H, C_PANEL, C_FRAME);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_PANEL);
  tft.drawString("SPEED", HERO_X + 10, HERO_Y + 7, 1);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_PANEL);
  char maxbuf[12];
  snprintf(maxbuf, sizeof(maxbuf), "MAX %d", SPEED_SCALE_MAX);
  tft.drawString(maxbuf, HERO_X + HERO_W - 8, HERO_Y + 7, 1);

  // трек дуги и риски шкалы
  tft.drawArc(SG_CX, SG_CY, SG_R, SG_R - 6, ARC_START, ARC_END, C_FRAME, C_PANEL, false);
  for (int v = 0; v <= SPEED_SCALE_MAX; v += 5) {
    float a = speedAngle(v);
    bool major = (v % 10 == 0);
    int x1, y1, x2, y2;
    polar(SG_CX, SG_CY, SG_R - 9, a, x1, y1);
    polar(SG_CX, SG_CY, major ? SG_R - 19 : SG_R - 15, a, x2, y2);
    tft.drawLine(x1, y1, x2, y2, major ? C_LABEL : C_FRAME);
  }
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_LABEL, C_PANEL);
  tft.drawString("km/h", SG_CX, SG_CY + 22, 2);

  // ---- карточка батареи ----
  drawPanel(RIGHT_X, BATT_Y, RIGHT_W, BATT_H, C_PANEL, C_FRAME);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_PANEL);
  tft.drawString("BATTERY", RIGHT_X + 8, BATT_Y + 5, 1);

  // ---- карточка мотора ----
  drawPanel(RIGHT_X, MOTOR_Y, RIGHT_W, MOTOR_H, C_PANEL, C_FRAME);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_MAGENTA, C_PANEL);
  tft.drawString("MOTOR", RIGHT_X + 8, MOTOR_Y + 5, 1);
  tft.setTextColor(C_LABEL, C_PANEL);
  tft.drawString("rpm", RIGHT_X + 8, MOTOR_Y + 43, 1);

  // ---- нижние карточки ODO | TRIP | TIME | AIR ----
  for (uint8_t i = 0; i < 4; i++) {
    drawPanel(CARD_X[i], STRIP_Y, CARD_W[i], STRIP_H, C_PANEL, C_FRAME);
    tft.fillRect(CARD_X[i] + 8, STRIP_Y + 2, 18, 2, CARD_COL[i]);
    tft.setTextDatum(TC_DATUM);
    tft.setTextColor(CARD_COL[i], C_PANEL);
    tft.drawString(CARD_LABEL[i], CARD_X[i] + CARD_W[i] / 2, STRIP_Y + 8, 1);
  }

  resetMainCaches();
  resetStatusCache();
}

// Неоновая дуга прогресса скорости: тёмный трек + свечение + яркая активная часть
void drawSpeedArc(bool ok, float kmh) {
  int end = ok ? (int)lroundf(speedAngle(kmh)) : ARC_START;
  uint16_t col = C_ACCENT;
  if (!ok) col = C_DIM;
  else if (kmh >= SPEED_SCALE_MAX * 0.8f) col = C_MAGENTA;
  if (end == lastSpeedEnd && col == lastSpeedCol) return;

  tft.drawArc(SG_CX, SG_CY, SG_R, SG_R - 6, ARC_START, ARC_END, C_FRAME, C_PANEL, false);
  if (end > ARC_START) {
    tft.drawArc(SG_CX, SG_CY, SG_R + 3, SG_R + 1, ARC_START, end,
                col == C_MAGENTA ? C_MAG_DIM : C_CYAN_DIM, C_PANEL, false);
    tft.drawArc(SG_CX, SG_CY, SG_R, SG_R - 6, ARC_START, end, col, C_PANEL, false);
  }
  lastSpeedEnd = end;
  lastSpeedCol = col;
}

// Батарея: процент крупно, неоновая полоса заряда, лампа резерва
void drawBatteryCard(bool ok, int pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  uint16_t col = ok ? battColor(pct) : C_DIM;
  char buf[8];
  if (ok) snprintf(buf, sizeof(buf), "%d%%", pct); else strcpy(buf, "--%");
  drawField(buf, RIGHT_X + RIGHT_W - 8, BATT_Y + 15, 4, TR_DATUM,
            ok ? C_TEXT : C_DIM, 58, C_PANEL);
  if (pct == lastBattPct && col == lastBattCol) return;

  const int bx = RIGHT_X + 8, by = BATT_Y + 51, bw = RIGHT_W - 16, bh = 8;
  const int bw2 = bw - 4, bh2 = bh - 4;
  int fw = ok ? bw2 * pct / 100 : 0;
  tft.fillRoundRect(bx, by, bw, bh, 4, C_PANEL_HI);
  if (fw > 0) {
    if (fw < 3) fw = 3;
    tft.fillRoundRect(bx + 2, by + 2, fw, bh2, 2, col);
  }
  tft.drawRoundRect(bx, by, bw, bh, 4, C_FRAME);
  lastBattPct = pct;
  lastBattCol = col;
}

// «Лампочка резерва»: погашенная — тёмно-красная, горящая — красная с бликом
void drawLamp(bool on) {
  if ((int)on == lampState) return;
  tft.fillCircle(LAMP_X, LAMP_Y, LAMP_R + 2, on ? 0x6000 : C_PANEL);
  tft.fillCircle(LAMP_X, LAMP_Y, LAMP_R, on ? C_BAD : 0x3000);
  tft.drawCircle(LAMP_X, LAMP_Y, LAMP_R, on ? C_ORANGE : C_FRAME);
  if (on) tft.fillCircle(LAMP_X - 1, LAMP_Y - 1, 1, 0xFDF7);
  lampState = on;
}

// Мигание лампы — вызывается из loop() постоянно, независимо от пакетов: 1 Гц
void lampPoll(uint32_t now) {
  if (screen != SCR_MAIN || needFullRedraw) return;
  bool low = haveTel && (tel.flags & TF_LOW_RANGE);
  drawLamp(low && ((now / 500) % 2 == 0));
}

// Мотор: обороты, мощность и двунаправленная полоса (оранжевая — тяга, зелёная — рекуперация)
void drawMotorCard(bool ok, int rpm, int p) {
  char buf[16];
  if (ok) snprintf(buf, sizeof(buf), "%d", rpm); else strcpy(buf, "-");
  drawField(buf, RIGHT_X + 8, MOTOR_Y + 14, 4, TL_DATUM,
            ok ? C_TEXT : C_DIM, 52, C_PANEL);

  if (ok) snprintf(buf, sizeof(buf), "%dW", p); else strcpy(buf, "-W");
  uint16_t pcol = p < 0 ? C_GOOD : (p > 0 ? C_ORANGE : C_LABEL);
  drawField(buf, RIGHT_X + RIGHT_W - 8, MOTOR_Y + 19, 2, TR_DATUM,
            ok ? (p < 0 ? C_GOOD : C_TEXT) : C_DIM, 52, C_PANEL);

  long ap = labs((long)p);
  if (ap > POWER_SCALE_W) ap = POWER_SCALE_W;
  int seg = ok ? (int)((long)((RIGHT_W - 16) / 2) * ap / POWER_SCALE_W) : 0;
  int key = ok ? (p < 0 ? -seg - 1 : seg) : -1000;
  uint16_t bcol = ok ? pcol : C_DIM;
  if (key == lastMotorVal && bcol == lastMotorCol) return;

  const int bx = RIGHT_X + 8, by = MOTOR_Y + 54, bw = RIGHT_W - 16, bh = 8;
  const int cx = bx + bw / 2;
  tft.fillRoundRect(bx, by, bw, bh, 4, C_PANEL_HI);
  tft.fillRect(cx, by - 1, 1, bh + 2, C_FRAME);
  if (seg > 0) {
    if (p < 0) tft.fillRect(cx - seg, by + 2, seg, bh - 4, bcol);
    else       tft.fillRect(cx + 1, by + 2, seg, bh - 4, bcol);
  }
  lastMotorVal = key;
  lastMotorCol = bcol;
}

void drawMainValues() {
  char buf[16];
  bool ok = vescOk();
  float kmh = ok ? tel.speed10 / 10.0f : 0;

  // ---- скорость: неоновая дуга и цифры ----
  drawSpeedArc(ok, kmh);
  int speed = (int)lroundf(kmh);
  if (speed > 99) speed = 99;
  snprintf(buf, sizeof(buf), "%d", speed);
  drawField(buf, SG_CX, SG_CY - 32, 7, TC_DATUM, ok ? C_TEXT : C_DIM, 84, C_PANEL);

  // ---- батарея и мотор ----
  drawBatteryCard(ok, ok ? tel.battPct : 0);
  drawMotorCard(ok, ok ? tel.wheelRpm : 0, ok ? tel.powerW : 0);

  // ---- нижние карточки ----
  uint16_t sc = haveTel ? C_TEXT : C_DIM;
  float odo = tel.odoM / 1000.0f, trip = tel.tripM / 1000.0f;

  if (!haveTel)          strcpy(buf, "-");
  else if (odo < 1000)   snprintf(buf, sizeof(buf), "%.1f", odo);
  else                   snprintf(buf, sizeof(buf), "%.0f", odo);
  drawField(buf, CARD_X[0] + CARD_W[0] / 2, STRIP_Y + 27, 4, TC_DATUM,
            sc, CARD_W[0] - 4, C_PANEL);

  if (!haveTel)          strcpy(buf, "-");
  else if (trip < 100)   snprintf(buf, sizeof(buf), "%.2f", trip);
  else                   snprintf(buf, sizeof(buf), "%.1f", trip);
  drawField(buf, CARD_X[1] + CARD_W[1] / 2, STRIP_Y + 27, 4, TC_DATUM,
            sc, CARD_W[1] - 4, C_PANEL);

  if (!haveTel)          strcpy(buf, "-");
  else {
    uint32_t tripSec = tel.tripSec;                    // время поездки считает задний блок
    snprintf(buf, sizeof(buf), "%u:%02u:%02u", (unsigned)(tripSec / 3600),
             (unsigned)(tripSec / 60 % 60), (unsigned)(tripSec % 60));
  }
  drawField(buf, CARD_X[2] + CARD_W[2] / 2, STRIP_Y + 27, 4, TC_DATUM,
            sc, CARD_W[2] - 4, C_PANEL);

  bool dhtOk = haveTel && (tel.flags & TF_DHT_OK);
  if (dhtOk) snprintf(buf, sizeof(buf), "%.1f", tel.tAir10 / 10.0f); else strcpy(buf, "-");
  drawField(buf, CARD_X[3] + CARD_W[3] / 2, STRIP_Y + 27, 4, TC_DATUM,
            dhtOk ? C_TEXT : C_DIM, CARD_W[3] - 4, C_PANEL);
}

// Бейдж статуса: на главном экране слева вверху, на «Подробно» — справа вверху
void drawStatusLine() {
  const char *msg;
  uint16_t col;
  uint32_t now = millis();

  if (now < toastUntil)                        { msg = toastText;              col = C_ACCENT; }
  else if (!linkOk)                            { msg = "NO LINK";              col = C_BAD; }
  else if (linkWarn)                           { msg = "LINK?";                col = C_WARN; }
  else if (!(tel.flags & TF_VESC_OK))          { msg = "NO VESC";              col = C_BAD; }
  else if (tel.fault)                          { msg = faultName(tel.fault);   col = C_BAD; }
  else if (tel.flags & TF_BRAKE)               { msg = "BRAKE";                col = C_BAD; }
  else                                         { msg = "READY";                col = C_GOOD; }

  int sx = (screen == SCR_MAIN) ? STATUS_X_MAIN : STATUS_X_DETAIL;
  int sw = (screen == SCR_MAIN) ? STATUS_W_MAIN : STATUS_W_DETAIL;
  if ((int)screen == lastStatusScreen && col == lastStatusCol &&
      strncmp(msg, lastStatusMsg, sizeof(lastStatusMsg)) == 0) return;

  strncpy(lastStatusMsg, msg, sizeof(lastStatusMsg) - 1);
  lastStatusMsg[sizeof(lastStatusMsg) - 1] = 0;
  lastStatusCol = col;
  lastStatusScreen = screen;

  tft.drawRoundRect(sx, STATUS_Y, sw, STATUS_H, 6, col);
  tft.fillCircle(sx + 12, STATUS_Y + STATUS_H / 2, 4, col);
  drawField(msg, sx + 22, STATUS_Y + STATUS_H / 2, 2, ML_DATUM,
            col, sw - 30, C_PANEL);
}

// Всплывающая неоновая плашка поверх экрана (например, TRIP RESET)
void drawToastOverlay() {
  if (!toastUntil || millis() >= toastUntil) return;
  const int tw = 196, th = 38;
  const int tx = (320 - tw) / 2, ty = 100;
  tft.fillRoundRect(tx, ty, tw, th, 10, C_PANEL_HI);
  tft.drawRoundRect(tx - 1, ty - 1, tw + 2, th + 2, 11, C_MAG_DIM);
  tft.drawRoundRect(tx, ty, tw, th, 10, C_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_TEXT, C_PANEL_HI);
  tft.drawString(toastText, 160, ty + th / 2, 4);
}

// =====================================================================================
//  ЭКРАН «ПОДРОБНО» — 320x240, сетка 2x7 карточек в неоновом стиле
//
//  карточка: подложка с рамкой, цветная полоса категории слева,
//            подпись мелким шрифтом слева, значение крупным шрифтом справа
// =====================================================================================
const char *DETAIL_LABELS[] = {
  "Speed km/h", "Batt V",  "Batt %",   "Batt A",   "Motor A",  "Power W", "Duty %",
  "Ctrl C",     "Air C",   "Humid %",  "Used Wh",  "Regen Wh", "Used Ah",  "Radio p/s",
};
const uint16_t DETAIL_COLORS[] = {
  C_ACCENT,  C_MAGENTA, C_MAGENTA, C_ORANGE,  C_VIOLET, C_ORANGE,  C_ACCENT,
  C_GOOD,    C_GOOD,    C_ACCENT,  C_VIOLET,  C_GOOD,   C_MAGENTA, C_ACCENT,
};
const uint8_t DETAIL_ROWS = sizeof(DETAIL_LABELS) / sizeof(DETAIL_LABELS[0]);
const uint8_t DETAIL_PER_COL = 7;
const int DETAIL_Y0 = 32, DETAIL_STEP = 29;
const int DETAIL_CARD_W = 154, DETAIL_CARD_H = 28;

int detailX(uint8_t i) { return 4 + (i / DETAIL_PER_COL) * 158; }
int detailY(uint8_t i) { return DETAIL_Y0 + (i % DETAIL_PER_COL) * DETAIL_STEP; }

void drawDetailStatic() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("TELEMETRY", 8, 6, 2);
  // версия прошивки и номер сборки (из include/build_info.h)
  char ver[24];
  snprintf(ver, sizeof(ver), "v%s b%d", FW_VERSION, FW_BUILD);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString(ver, 144, 11, 1);
  tft.fillRect(8, 26, 48, 2, C_ACCENT);
  tft.fillRect(56, 26, 48, 2, C_VIOLET);
  tft.fillRect(104, 26, 48, 2, C_MAGENTA);
  drawPanel(STATUS_X_DETAIL, STATUS_Y, STATUS_W_DETAIL, STATUS_H, C_PANEL, C_FRAME);

  for (uint8_t i = 0; i < DETAIL_ROWS; i++) {
    int x = detailX(i), y = detailY(i);
    drawPanel(x, y, DETAIL_CARD_W, DETAIL_CARD_H, C_PANEL, C_FRAME);
    tft.fillRect(x + 1, y + 5, 3, DETAIL_CARD_H - 10, DETAIL_COLORS[i]);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_LABEL, C_PANEL);
    tft.drawString(DETAIL_LABELS[i], x + 10, y + 8, 1);
  }
  resetStatusCache();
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
    uint16_t vc = valid ? C_TEXT : C_DIM;
    if (valid && i == 2) vc = battColor(tel.battPct);
    if (valid && i == 5 && tel.powerW < 0) vc = C_GOOD;
    drawField(buf, detailX(i) + DETAIL_CARD_W - 6, detailY(i), 4, TR_DATUM,
              vc, 76, C_PANEL);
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
  drawToastOverlay();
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
  linkWarn = false;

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

  // заставка в неоновом стиле
  tft.fillScreen(C_BG);
  tft.drawRoundRect(18, 28, 284, 184, 12, C_MAG_DIM);
  tft.drawRoundRect(21, 31, 278, 178, 10, C_CYAN_DIM);
  tft.fillRect(40, 52, 36, 2, C_ACCENT);
  tft.fillRect(80, 52, 36, 2, C_VIOLET);
  tft.fillRect(120, 52, 36, 2, C_MAGENTA);
  tft.fillRect(244, 52, 36, 2, C_MAGENTA);
  tft.fillCircle(160, 52, 3, C_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("EBIKE//OS", 160, 94, 4);
  tft.setTextColor(C_MAGENTA, C_BG);
  tft.drawString("NEON DASHBOARD", 160, 126, 2);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("waiting for rear unit...", 160, 158, 2);
  char ver[32];
  snprintf(ver, sizeof(ver), "v%s  build %d", FW_VERSION, FW_BUILD);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(ver, 160, 214, 2);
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

  // потеря связи: сначала предупреждение LINK?, затем NO LINK
  if (linkOk) {
    uint32_t silence = now - lastPacketMs;
    bool warn = silence > LINK_WARN_MS;
    if (warn != linkWarn) {
      linkWarn = warn;
      needValues = true;
    }
    if (silence > LINK_TIMEOUT_MS) {
      linkOk = false;
      linkWarn = false;
      needValues = true;
    }
  }

  // пакетов в секунду
  if (now - rateWindowMs >= 1000) {
    pktPerSec = pktCounter;
    pktCounter = 0;
    rateWindowMs = now;
    needValues = true;          // раз в секунду: часы на главном, радио на «Подробно»
  }

  // погасить всплывающее сообщение и перерисовать экран под ним
  if (toastUntil && now >= toastUntil) {
    toastUntil = 0;
    needFullRedraw = true;
  }

  redraw();
}
