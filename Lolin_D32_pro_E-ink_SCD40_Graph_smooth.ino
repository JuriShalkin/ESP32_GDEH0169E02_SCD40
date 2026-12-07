#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_GFX.h>
#include <U8g2_for_Adafruit_GFX.h>

// ====================== ПОЛЬЗОВАТЕЛЬСКИЕ НАСТРОЙКИ ======================
// 1. Поворот экрана: 0 = 0°, 1 = 90° по часовой, 2 = 180°, 3 = 270°
const uint8_t SCREEN_ROTATION = 3;

// 2. Интервал обновления экрана в секундах (не рекомендуется меньше 30 сек)
const uint32_t UPDATE_INTERVAL_SEC = 60;

// 3. Пороги срабатывания цветов для CO2 (в ppm)
const uint16_t CO2_THRESHOLD_YELLOW = 800;  // Выше этого — желтый (СРЕДНЕ)
const uint16_t CO2_THRESHOLD_RED    = 1200; // Выше этого — красный (ПЛОХО)

// 4. Диапазон шкалы спидометра и графика (в ppm)
const uint16_t CO2_SCALE_MIN = 400;
const uint16_t CO2_SCALE_MAX = 2000;

// 5. Настройки графика истории: 48 точек по 5 минут = 4 часа истории
const uint8_t  HISTORY_SIZE = 48;
const uint32_t HISTORY_STEP_SEC = 300;
// ========================================================================

static const uint16_t EPD_WIDTH = 400;
static const uint16_t EPD_HEIGHT = 400;
static const uint32_t EPD_FRAME_BYTES = (EPD_WIDTH * EPD_HEIGHT) / 2;

// Пины дисплея (LOLIN D32 PRO)
static const int PIN_EPD_BUSY = 10;
static const int PIN_EPD_RST  = 33;
static const int PIN_EPD_DC   = 27;
static const int PIN_EPD_CS   = 14;
static const int PIN_EPD_CLK  = 18;
static const int PIN_EPD_MOSI = 23;

// Пины I2C для SCD40
static const int PIN_SCD_SDA = 21;
static const int PIN_SCD_SCL = 22;

// Коды цветов Spectra 6
#define EPD_BLACK   0x0
#define EPD_WHITE   0x1
#define EPD_YELLOW  0x2
#define EPD_RED     0x3
#define EPD_BLUE    0x5
#define EPD_GREEN   0x6

static bool gBusyActiveLevelLow = true;
static const uint32_t BUSY_TIMEOUT_INIT_MS = 15000;
static const uint32_t BUSY_TIMEOUT_POWER_MS = 60000;
static const uint32_t BUSY_TIMEOUT_REFRESH_MS = 120000;
static SPISettings epdSpiSettings(2000000, MSBFIRST, SPI_MODE0);

// Виртуальный графический холст в RAM с поддержкой поворота координат
class Spectra6Canvas : public Adafruit_GFX {
public:
  uint8_t *buffer;
  Spectra6Canvas() : Adafruit_GFX(EPD_WIDTH, EPD_HEIGHT) {
    buffer = (uint8_t *)malloc(EPD_FRAME_BYTES);
  }
  void fillScreen(uint16_t color) override {
    if (!buffer) return;
    uint8_t packed = ((color & 0x0F) << 4) | (color & 0x0F);
    memset(buffer, packed, EPD_FRAME_BYTES);
  }
  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (!buffer || x < 0 || x >= width() || y < 0 || y >= height()) return;

    int16_t tx = x, ty = y;
    switch (getRotation()) {
      case 1: // 90° по часовой
        tx = EPD_WIDTH - 1 - y;
        ty = x;
        break;
      case 2: // 180°
        tx = EPD_WIDTH - 1 - x;
        ty = EPD_HEIGHT - 1 - y;
        break;
      case 3: // 270° по часовой (90° против часовой)
        tx = y;
        ty = EPD_HEIGHT - 1 - x;
        break;
    }

    uint32_t idx = (ty * EPD_WIDTH + tx) / 2;
    if (tx % 2 == 0) {
      buffer[idx] = (buffer[idx] & 0x0F) | ((color & 0x0F) << 4);
    } else {
      buffer[idx] = (buffer[idx] & 0xF0) | (color & 0x0F);
    }
  }
};

Spectra6Canvas canvas;
U8G2_FOR_ADAFRUIT_GFX u8g2;
SensirionI2cScd4x scd4x;

unsigned long lastDisplayUpdate = 0;
unsigned long lastHistorySave = 0;
uint16_t co2History[HISTORY_SIZE];
uint8_t historyCount = 0;

// ====================== ДРАЙВЕР IST7601 ======================
static inline void epdSelect()   { digitalWrite(PIN_EPD_CS, LOW); }
static inline void epdDeselect() { digitalWrite(PIN_EPD_CS, HIGH); }

void epdWriteCommand(uint8_t cmd) {
    SPI.beginTransaction(epdSpiSettings);
    epdSelect();
    digitalWrite(PIN_EPD_DC, LOW);
    SPI.transfer(cmd);
    epdDeselect();
    SPI.endTransaction();
}

void epdWriteData(uint8_t data) {
    SPI.beginTransaction(epdSpiSettings);
    epdSelect();
    digitalWrite(PIN_EPD_DC, HIGH);
    SPI.transfer(data);
    epdDeselect();
    SPI.endTransaction();
}

bool epdWaitBusy(uint32_t timeoutMs = 15000) {
    uint32_t start = millis();
    const int busyLevel = gBusyActiveLevelLow ? LOW : HIGH;
    while (digitalRead(PIN_EPD_BUSY) == busyLevel) {
        delay(1);
        if (millis() - start > timeoutMs) {
            Serial.println("[EPD] Таймаут ожидания BUSY!");
            return false;
        }
    }
    return true;
}

void epdReset() {
    digitalWrite(PIN_EPD_RST, LOW);
    delay(20);
    digitalWrite(PIN_EPD_RST, HIGH);
    delay(10);
    digitalWrite(PIN_EPD_RST, LOW);
    delay(20);
    digitalWrite(PIN_EPD_RST, HIGH);
    delay(10);
    epdWaitBusy(BUSY_TIMEOUT_INIT_MS);
    delay(10);
}

void epdInitIST7601() {
    epdWriteCommand(0xFF); epdWriteData(0xA5);
    epdWriteCommand(0xD6); epdWriteData(0x00);
    epdWriteCommand(0xFF); epdWriteData(0xE3);
    epdWriteCommand(0xE9); epdWriteData(0x01);
}

void epdEnterDeepSleep() {
    epdWriteCommand(0x07); epdWriteData(0xA5);
}

void epdDisplayBuffer(const uint8_t* frameBuffer) {
    epdReset();
    epdInitIST7601();

    epdWriteCommand(0x10);
    epdWaitBusy(BUSY_TIMEOUT_INIT_MS);
    for (uint32_t i = 0; i < EPD_FRAME_BYTES; ++i) {
        epdWriteData(frameBuffer[i]);
    }

    epdWriteCommand(0x04);
    epdWaitBusy(BUSY_TIMEOUT_POWER_MS);
    delay(10);

    epdWriteCommand(0x12);
    epdWriteData(0x00);
    delay(10);
    epdWaitBusy(BUSY_TIMEOUT_REFRESH_MS);

    epdWriteCommand(0x02);
    epdWriteData(0x00);
    epdWaitBusy(BUSY_TIMEOUT_POWER_MS);
    delay(20);

    epdEnterDeepSleep();
}

// ====================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ======================
uint16_t getCo2Color(uint16_t co2) {
  if (co2 >= CO2_THRESHOLD_RED) return EPD_RED;
  if (co2 >= CO2_THRESHOLD_YELLOW) return EPD_YELLOW;
  return EPD_GREEN;
}

void addHistoryPoint(uint16_t co2) {
  if (historyCount < HISTORY_SIZE) {
    co2History[historyCount++] = co2;
  } else {
    for (uint8_t i = 1; i < HISTORY_SIZE; i++) {
      co2History[i - 1] = co2History[i];
    }
    co2History[HISTORY_SIZE - 1] = co2;
  }
}

void drawCenteredText(const char* text, int y, uint16_t fgColor, uint16_t bgColor) {
  int16_t width = u8g2.getUTF8Width(text);
  int16_t x = (400 - width) / 2;
  u8g2.setForegroundColor(fgColor);
  u8g2.setBackgroundColor(bgColor);
  u8g2.setCursor(x, y);
  u8g2.print(text);
}

// Попиксельная заливка кольца без пропусков и муара
void drawSmoothArc(int cx, int cy, int rInner, int rOuter, float startDeg, float endDeg, uint16_t color, bool dashed = false) {
  int32_t rInSq  = (int32_t)rInner * rInner;
  int32_t rOutSq = (int32_t)rOuter * rOuter;

  for (int dy = -rOuter; dy <= rOuter; dy++) {
    for (int dx = -rOuter; dx <= rOuter; dx++) {
      int32_t distSq = (int32_t)dx * dx + (int32_t)dy * dy;
      if (distSq < rInSq || distSq > rOutSq) continue;

      float deg = atan2((float)dy, (float)dx) * 180.0f / PI;
      if (deg < 0.0f) deg += 360.0f;

      float relDeg = deg - startDeg;
      if (relDeg < 0.0f) relDeg += 360.0f;
      float span = endDeg - startDeg;

      if (relDeg <= span) {
        if (dashed) {
          if (((int)(relDeg / 4.0f)) % 2 != 0) continue;
        }
        canvas.drawPixel(cx + dx, cy + dy, color);
      }
    }
  }
}

// ====================== ОТРИСОВКА ИНТЕРФЕЙСА ======================
void drawDashboard(uint16_t co2, float temp, float hum) {
  canvas.setRotation(SCREEN_ROTATION);
  canvas.fillScreen(EPD_WHITE);

  uint16_t statusColor = getCo2Color(co2);
  const char* statusText = "НОРМА";
  if (co2 >= CO2_THRESHOLD_RED) {
    statusText = "ПЛОХО";
  } else if (co2 >= CO2_THRESHOLD_YELLOW) {
    statusText = "СРЕДНЕ";
  }

  // 1. ОДНОРОДНАЯ ДУГОВАЯ ШКАЛА (СПИДОМЕТР)
  const float arcStart = 135.0f;
  const float arcSpan  = 270.0f;
  drawSmoothArc(200, 200, 181, 193, arcStart, arcStart + arcSpan, EPD_BLACK, true);

  uint16_t clampedCo2 = constrain(co2, CO2_SCALE_MIN, CO2_SCALE_MAX);
  float ratio = (float)(clampedCo2 - CO2_SCALE_MIN) / (float)(CO2_SCALE_MAX - CO2_SCALE_MIN);
  float activeEnd = arcStart + ratio * arcSpan;
  drawSmoothArc(200, 200, 180, 194, arcStart, activeEnd, statusColor, false);

  float tipRad = activeEnd * PI / 180.0f;
  int tipX = 200 + round(187 * cos(tipRad));
  int tipY = 200 + round(187 * sin(tipRad));
  canvas.fillCircle(tipX, tipY, 9, EPD_BLACK);
  canvas.fillCircle(tipX, tipY, 5, statusColor);

  // 2. ЗАГОЛОВОК И КРУПНОЕ ЗНАЧЕНИЕ CO2
  u8g2.setFont(u8g2_font_helvB14_tr);
  drawCenteredText("CO2 ppm", 68, EPD_BLACK, EPD_WHITE);

  char co2Str[16];
  snprintf(co2Str, sizeof(co2Str), "%d", co2);
  u8g2.setFont(u8g2_font_logisoso54_tn);
  uint16_t numColor = (statusColor == EPD_YELLOW) ? EPD_BLACK : statusColor;
  drawCenteredText(co2Str, 142, numColor, EPD_WHITE);

  // 3. РУССКОЯЗЫЧНАЯ ПЛАШКА СТАТУСА
  canvas.fillRoundRect(125, 158, 150, 34, 10, statusColor);
  u8g2.setFont(u8g2_font_10x20_t_cyrillic);
  uint16_t badgeTextColor = (statusColor == EPD_YELLOW) ? EPD_BLACK : EPD_WHITE;
  drawCenteredText(statusText, 182, badgeTextColor, statusColor);

  // 4. ГРАФИК ИСТОРИИ CO2 В НИЖНЕЙ ЧАСТИ ЭКРАНА
  const int gLeft   = 82;
  const int gBottom = 278;
  const int gWidth  = 236;
  const int gHeight = 68;
  const int gTop    = gBottom - gHeight;

  canvas.drawFastHLine(gLeft, gBottom, gWidth, EPD_BLACK);
  canvas.drawFastVLine(gLeft, gTop, gHeight, EPD_BLACK);
  int warnY = gBottom - map(constrain(CO2_THRESHOLD_YELLOW, CO2_SCALE_MIN, CO2_SCALE_MAX), CO2_SCALE_MIN, CO2_SCALE_MAX, 0, gHeight);
  for (int x = gLeft + 2; x < gLeft + gWidth; x += 6) {
    canvas.drawPixel(x, warnY, EPD_RED);
  }

  if (historyCount > 0) {
    float stepX = (float)(gWidth - 6) / (float)(HISTORY_SIZE - 1);
    int prevX = -1, prevY = -1;
    for (uint8_t i = 0; i < historyCount; i++) {
      uint16_t val = constrain(co2History[i], CO2_SCALE_MIN, CO2_SCALE_MAX);
      int px = gLeft + 4 + round(i * stepX);
      int py = gBottom - 2 - map(val, CO2_SCALE_MIN, CO2_SCALE_MAX, 0, gHeight - 4);
      uint16_t ptColor = getCo2Color(co2History[i]);

      if (prevX >= 0) {
      canvas.drawLine(prevX, prevY, px, py, EPD_BLACK);
      canvas.drawLine(prevX, prevY + 1, px, py + 1, EPD_BLACK);
      }
      canvas.fillCircle(px, py, 2, ptColor);
      prevX = px;
      prevY = py;
      }
  }
  // 5. ТЕМПЕРАТУРА И ВЛАЖНОСТЬ В САМОМ НИЗУ
  char envStr[32];
  snprintf(envStr, sizeof(envStr), "%.1f°C   %.0f%%", temp, hum);
  u8g2.setFont(u8g2_font_helvB18_tf);
  drawCenteredText(envStr, 318, EPD_BLACK, EPD_WHITE);
  epdDisplayBuffer(canvas.buffer);
  }
  // ====================== SETUP & LOOP ======================
  void setup() {
  Serial.begin(115200);
  delay(300);
  if (!canvas.buffer) {
  Serial.println("[ERR] Не хватило RAM для буфера экрана!");
  while (1) delay(1000);
  }
  u8g2.begin(canvas);
  u8g2.setFontMode(1);
  pinMode(PIN_EPD_BUSY, INPUT);
  pinMode(PIN_EPD_DC, OUTPUT);
  pinMode(PIN_EPD_CS, OUTPUT);
  pinMode(PIN_EPD_RST, OUTPUT);
  digitalWrite(PIN_EPD_CS, HIGH);
  digitalWrite(PIN_EPD_DC, HIGH);
  digitalWrite(PIN_EPD_RST, HIGH);
  SPI.begin(PIN_EPD_CLK, -1, PIN_EPD_MOSI, PIN_EPD_CS);
  Wire.begin(PIN_SCD_SDA, PIN_SCD_SCL);
  scd4x.begin(Wire, SCD40_I2C_ADDR_62);
  scd4x.stopPeriodicMeasurement();
  scd4x.startPeriodicMeasurement();
  Serial.println("Ожидание первого замера с SCD40 (5 секунд)...");
}
  void loop() {
  bool isDataReady = false;
  if (scd4x.getDataReadyStatus(isDataReady) == 0 && isDataReady) {
  uint16_t co2 = 0;
  float temperature = 0.0f, humidity = 0.0f;
  if (scd4x.readMeasurement(co2, temperature, humidity) == 0 && co2 > 0) {
  Serial.printf("CO2: %d ppm | T: %.1f C | H: %.1f %%\n", co2, temperature, humidity);
  if (historyCount == 0 || millis() - lastHistorySave >= (HISTORY_STEP_SEC * 1000UL)) {
  addHistoryPoint(co2);
  lastHistorySave = millis();
  }
  if (lastDisplayUpdate == 0 || millis() - lastDisplayUpdate >= (UPDATE_INTERVAL_SEC * 1000UL)) {
  drawDashboard(co2, temperature, humidity);
  lastDisplayUpdate = millis();
  }
  }
  }
  delay(500);
}
