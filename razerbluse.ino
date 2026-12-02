#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>

// --- 1. ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ---
bool isConnected = false;
bool isBleInitialized = false;
int batteryPercent = 0;
int lastBatteryPercent = -1;
float batteryVoltage = 0.0; // расчётное напряжение АКБ (для диагностики на экране)

// --- 2. КОЛЛБЭК ---
// Сигнатуры NimBLE-Arduino 2.x (в 1.4.x они другие: onConnect(NimBLEServer*) и т.п.)
class ServerCallbacks: public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        isConnected = true;
        // 7.5-15мс интервал + supervision timeout 400мс:
        // разрыв связи ловим за ~0.5с вместо ~10с, кнопки шустрее
        pServer->updateConnParams(connInfo.getConnHandle(), 6, 12, 0, 40);
        Serial.println("Client connected.");
    }
    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
        isConnected = false;
        Serial.printf("Client disconnected, reason: 0x%02x\n", reason);
        NimBLEDevice::getAdvertising()->start();
    }
};

// --- 3. ОБЪЕКТЫ ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Делитель АКБ: 250 Ом (АКБ -> GPIO4) + 250 Ом (GPIO4 -> GND), Vout = Vbat/2.
// ВНИМАНИЕ: ток через делитель ~7-9 мА (3.7-4.2В / 500 Ом) - только для проверки,
// в постоянку такой делитель высадит АКБ за ~10 дней даже в простое.
// Читаем через analogReadMilliVolts: сырой analogRead ADC2 на классическом ESP32
// может зашкаливать на 4095, калиброванный путь выдаёт милливольты напрямую.
#define BATTERY_PIN 4 // ADC2, конфликт только с Wi-Fi, у нас BLE-only
#define ANALOG_RESOLUTION 12
#define DIVIDER_FACTOR 2.0 // (250 + 250) / 250 = 2

#define BTN_A_PIN 18
#define BTN_B_PIN 19
#define BTN_X_PIN 23
#define BTN_Y_PIN 26
// Остальные органы управления - пины можно менять под свою плату
// ВНИМАНИЕ: 16/17 на модулях WROVER заняты PSRAM - туда кнопки не вешать!
#define BTN_LB_PIN 25
#define BTN_RB_PIN 27
#define BTN_L3_PIN 16
#define BTN_R3_PIN 17
#define BTN_SELECT_PIN 13
#define BTN_START_PIN 15
#define BTN_GUIDE_PIN 14
#define DPAD_UP_PIN -1       // -1 = входа нет, всегда "отпущено"
#define DPAD_DOWN_PIN -1
#define DPAD_LEFT_PIN -1
#define DPAD_RIGHT_PIN -1
// Аналоговые оси - только ADC1 (32..39), ADC2 занят батареей на GPIO4
#define LSTICK_X_PIN 36
#define LSTICK_Y_PIN 39
#define RSTICK_X_PIN 34
#define RSTICK_Y_PIN 35
#define TRIG_L_PIN 32
#define TRIG_R_PIN 33

// Биты кнопок в отчёте (LSB first, биты 0-15 = HID Button 1-16)
#define BTN_A      0x0001
#define BTN_B      0x0002
#define BTN_X      0x0004
#define BTN_Y      0x0008
#define BTN_LB     0x0010
#define BTN_RB     0x0020
#define BTN_L3     0x0040
#define BTN_R3     0x0080
#define BTN_SELECT 0x0100
#define BTN_START  0x0200
#define BTN_GUIDE  0x0400

#define AXIS_DEADZONE 40   // мёртвая зона стика в единицах АЦП (0..4095)
#define INVERT_Y true      // инверсия оси Y, если стик вверх даёт положительное значение

unsigned long lastBatteryRead = 0;
unsigned long lastButtonRead = 0;
uint8_t animationFrame = 0;
// INPUT_PULLUP: в покое на пинах HIGH
int stickCenter[4] = {2048, 2048, 2048, 2048}; // центры LX, LY, RX, RY - калибруются в setup()
uint8_t lastReport[9] = {0xFF}; // отличается от нейтрального отчёта -> первый отчёт уйдёт сразу

NimBLEServer *pServer;
NimBLEHIDDevice *pHid;
NimBLECharacteristic *pInput;

// --- 4. SETUP ---
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Booting...");

  // Инициализация экрана (без зависаний)
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println("SSD1306 Allocation Failed");
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Init...");
  display.display();

  // Настройка GPIO: все кнопки, активный LOW
  const int btnPins[] = { BTN_A_PIN, BTN_B_PIN, BTN_X_PIN, BTN_Y_PIN,
                          BTN_LB_PIN, BTN_RB_PIN, BTN_L3_PIN, BTN_R3_PIN,
                          BTN_SELECT_PIN, BTN_START_PIN, BTN_GUIDE_PIN,
                          DPAD_UP_PIN, DPAD_DOWN_PIN, DPAD_LEFT_PIN, DPAD_RIGHT_PIN };
  for (uint8_t i = 0; i < sizeof(btnPins) / sizeof(btnPins[0]); i++) {
    if (btnPins[i] >= 0) pinMode(btnPins[i], INPUT_PULLUP);
  }

  // Калибровка центров стиков: НЕ трогать стики во время загрузки
  stickCenter[0] = calibrateStick(LSTICK_X_PIN);
  stickCenter[1] = calibrateStick(LSTICK_Y_PIN);
  stickCenter[2] = calibrateStick(RSTICK_X_PIN);
  stickCenter[3] = calibrateStick(RSTICK_Y_PIN);

  // Настройка АЦП
  gpio_pullup_dis(GPIO_NUM_4);
  gpio_pulldown_en(GPIO_NUM_4);
  analogSetAttenuation(ADC_11db); // полный диапазон 0..3.3В
  analogReadResolution(ANALOG_RESOLUTION);
  analogSetWidth(ANALOG_RESOLUTION);

  // Запуск BLE
  initBleGamepad();
}

// --- 5. INIT BLE (БЕЗ for(;;)) ---
void initBleGamepad() {
  Serial.println("Starting BLE HID...");
  delay(500);
  NimBLEDevice::init("Razer Blaze\u2122");
  
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks()); 
  
  pHid = new NimBLEHIDDevice(pServer);
  pHid->setManufacturer("Stanislav");
  pHid->setPnp(0x02, 0xe502, 0xa111, 0x0210);
  pHid->setHidInfo(0x00, 0x01);

  // Report ID в Report Reference Descriptor должен совпадать с report map (0x01)
  pInput = pHid->getInputReport(1);
  if (pInput == nullptr) {
    Serial.println("FATAL: Input Report is NULL!");
    // ВМЕСТО ЗАВИСАНИЯ - просто пишем на экран и идем дальше
    display.clearDisplay();
    display.println("BLE Error");
    display.display();
    // Мы не зависаем, loop() продолжит работать
  }

  const uint8_t reportMap[] = {
      0x05, 0x01,       // Usage Page (Generic Desktop)
      0x09, 0x05,       // Usage (Gamepad)
      0xA1, 0x01,       // Collection (Application)
      0x85, 0x01,       //   Report ID (1)
      0x05, 0x09,       //   Usage Page (Button)
      0x19, 0x01,       //   Usage Minimum (Button 1)
      0x29, 0x10,       //   Usage Maximum (Button 16)
      0x15, 0x00,       //   Logical Minimum (0)
      0x25, 0x01,       //   Logical Maximum (1)
      0x95, 0x10,       //   Report Count (16)
      0x75, 0x01,       //   Report Size (1)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0x05, 0x01,       //   Usage Page (Generic Desktop)
      0x09, 0x39,       //   Usage (Hat switch) - крестовина
      0x15, 0x00,       //   Logical Minimum (0)
      0x25, 0x07,       //   Logical Maximum (7)
      0x35, 0x00,       //   Physical Minimum (0)
      0x46, 0x3B, 0x01, //   Physical Maximum (315)
      0x65, 0x14,       //   Unit (degrees)
      0x95, 0x01,       //   Report Count (1)
      0x75, 0x04,       //   Report Size (4)
      0x81, 0x42,       //   Input (Data, Var, Abs, Null State)
      0x95, 0x01,       //   Report Count (1)
      0x75, 0x04,       //   Report Size (4)
      0x81, 0x01,       //   Input (Const) - паддинг
      0x05, 0x01,       //   Usage Page (Generic Desktop)
      0x09, 0x30,       //   Usage (X)  - левый стик X
      0x09, 0x31,       //   Usage (Y)  - левый стик Y
      0x09, 0x32,       //   Usage (Z)  - правый стик X
      0x09, 0x35,       //   Usage (Rz) - правый стик Y
      0x09, 0x33,       //   Usage (Rx) - левый триггер
      0x09, 0x34,       //   Usage (Ry) - правый триггер
      0x15, 0x81,       //   Logical Minimum (-127)
      0x25, 0x7F,       //   Logical Maximum (127)
      0x75, 0x08,       //   Report Size (8)
      0x95, 0x06,       //   Report Count (6)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0xC0              // End Collection
  };
  pHid->setReportMap((uint8_t*)reportMap, sizeof(reportMap));
  pHid->startServices();
  
  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->setName("Razer Blaze\u2122");
  pAdvertising->addServiceUUID(pHid->getHidService()->getUUID());
  pAdvertising->setAppearance(HID_GAMEPAD);
  pAdvertising->start();
  
  isBleInitialized = true;
  Serial.println("BLE Ready.");
  display.clearDisplay();
  display.display();
}

// --- 6. LOOP ---
void loop() {
  if (!isBleInitialized) return; // Если BLE не поднялся, ничего не делаем

  if (millis() - lastButtonRead > 10) {
    readAndSendGamepad();
    lastButtonRead = millis();
  }

  if (millis() - lastBatteryRead > 100) {
    drawScreen();
    readBatteryAndAnimate();
    lastBatteryRead = millis();
  }
}

// --- 7. ФУНКЦИИ ---
void readBatteryAndAnimate() {
  // Усреднение 8 замеров - отсекаем шум плавающего входа
  // Калиброванное чтение сразу в милливольтах (для ADC2 сырой analogRead ненадёжен)
  uint32_t mvSum = 0;
  for (int i = 0; i < 32; i++) mvSum += analogReadMilliVolts(BATTERY_PIN);
  int mvAvg = mvSum / 32;
  batteryVoltage = (mvAvg / 1000.0f) * DIVIDER_FACTOR;
  // Сглаживание EMA, чтобы проценты не дёргались от шума
  static float smoothedVoltage = -1.0;
  smoothedVoltage = (smoothedVoltage < 0.0) ? batteryVoltage
                                            : smoothedVoltage + 0.2f * (batteryVoltage - smoothedVoltage);
  batteryVoltage = smoothedVoltage;
  // Вне диапазона реальной Li-ion (2.5..4.5В) считаем АКБ не подключённой -> 0%
  if (batteryVoltage < 2.5 || batteryVoltage > 4.5) {
    batteryPercent = 0;
  } else {
    batteryPercent = map(constrain(batteryVoltage * 10, 30, 42), 30, 42, 0, 100);
  }
  // Диагностика раз в секунду: min/max мВ на пине за секунду, сглаженный Vbat, проценты
  static int mvMin = 3300, mvMax = 0;
  if (mvAvg < mvMin) mvMin = mvAvg;
  if (mvAvg > mvMax) mvMax = mvAvg;
  static uint8_t dbgCount = 0;
  if (++dbgCount >= 10) {
    dbgCount = 0;
    Serial.printf("mV %d..%d  Vbat=%.2f  %d%%\n", mvMin, mvMax, batteryVoltage, batteryPercent);
    mvMin = 3300;
    mvMax = 0;
  }
  // Обновляем Battery Service только при изменении (без спама нотификаций)
  if (batteryPercent != lastBatteryPercent && pHid != nullptr) {
    lastBatteryPercent = batteryPercent;
    pHid->setBatteryLevel(batteryPercent, true);
  }
}

void drawScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  if (isConnected) {
    display.setCursor(37, 12); // центрируем "Connected" (9*6=54px)
    display.print("Connected");
  } else {
    // Одна строка "Connect to Razer Blaze" шире экрана (132px), поэтому в две строки
    display.setCursor(34, 7);
    display.print("Connect to");
    display.setCursor(31, 17);
    display.print("Razer Blaze");
  }

  // Батарея
  int batHeight = 8, batWidth = 14, noseWidth = 2;
  int batX = SCREEN_WIDTH - batWidth - noseWidth - 1, batY = 1;
  display.drawRect(batX, batY, batWidth, batHeight, SSD1306_WHITE);
  display.fillRect(batX + batWidth, batY + 2, noseWidth, batHeight - 4, SSD1306_WHITE);
  int sectionWidth = 3, innerStartX = batX + 1, innerY = batY + 1, innerHeight = batHeight - 2;
  int filledSections = (batteryPercent >= 75) ? 4 : (batteryPercent >= 50) ? 3 : (batteryPercent >= 25) ? 2 : (batteryPercent > 0) ? 1 : 0;
  for (int i = 0; i < filledSections; i++) {
    display.fillRect(innerStartX + (i * sectionWidth), innerY, sectionWidth, innerHeight, SSD1306_WHITE);
  }
  int textBoxWidth = 24, textX = batX - textBoxWidth, textY = batY;
  int cursorOffset = textBoxWidth - (String(batteryPercent).length() + 1) * 6;
  if (batteryPercent > 50) display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  else display.setTextColor(SSD1306_WHITE);
  display.setCursor(textX + cursorOffset, textY);
  display.print(String(batteryPercent) + "%");

  // Анимация
  if (isConnected) {
    // Нормальная галочка вместо двух прямоугольников
    display.drawLine(115, 26, 119, 30, SSD1306_WHITE);
    display.drawLine(119, 30, 125, 21, SSD1306_WHITE);
    display.drawLine(116, 25, 120, 29, SSD1306_WHITE);
    display.drawLine(120, 29, 126, 20, SSD1306_WHITE);
  } else {
    int animX = SCREEN_WIDTH - 10, animY = SCREEN_HEIGHT - 10, animSize = 8;
    drawSmoothLoadingAnimation(animX, animY, animSize, animationFrame);
    animationFrame = (animationFrame + 1) % 8;
  }
  display.display();
}

bool readBtn(int pin) {
  return pin >= 0 && digitalRead(pin) == LOW;
}

uint8_t readHat() {
  bool up = readBtn(DPAD_UP_PIN), down = readBtn(DPAD_DOWN_PIN);
  bool left = readBtn(DPAD_LEFT_PIN), right = readBtn(DPAD_RIGHT_PIN);
  if (!up && !down && !left && !right) return 15; // нейтраль (null state)
  if (up)   return right ? 1 : (left ? 7 : 0);    // N, NE, NW
  if (down) return right ? 3 : (left ? 5 : 4);    // SE, SW, S
  return right ? 2 : 6;                           // E, W
}

int calibrateStick(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(pin);
  return sum / 16;
}

int8_t readStickAxis(int pin, int center, bool invert) {
  int raw = analogRead(pin);
  int value = 0;
  if (abs(raw - center) >= AXIS_DEADZONE) {
    value = constrain((raw - center) / 16, -127, 127);
  }
  if (invert) value = -value;
  return (int8_t)value;
}

int8_t readTrigger(int pin) {
  int raw = analogRead(pin);
  // 0 (отпущен) -> -127, 4095 (нажат до конца) -> +127
  return (int8_t)constrain(raw / 32 - 127, -127, 127);
}

void readAndSendGamepad() {
  if (!isConnected || pInput == nullptr) return;

  uint16_t buttons = 0;
  if (readBtn(BTN_A_PIN))      buttons |= BTN_A;
  if (readBtn(BTN_B_PIN))      buttons |= BTN_B;
  if (readBtn(BTN_X_PIN))      buttons |= BTN_X;
  if (readBtn(BTN_Y_PIN))      buttons |= BTN_Y;
  if (readBtn(BTN_LB_PIN))     buttons |= BTN_LB;
  if (readBtn(BTN_RB_PIN))     buttons |= BTN_RB;
  if (readBtn(BTN_L3_PIN))     buttons |= BTN_L3;
  if (readBtn(BTN_R3_PIN))     buttons |= BTN_R3;
  if (readBtn(BTN_SELECT_PIN)) buttons |= BTN_SELECT;
  if (readBtn(BTN_START_PIN))  buttons |= BTN_START;
  if (readBtn(BTN_GUIDE_PIN))  buttons |= BTN_GUIDE;

  // Отчёт (9 байт, без Report ID - хост берёт его из дескриптора):
  // [0..1] 16 кнопок, [2] крестовина+паддинг, [3..6] LX LY RX RY, [7..8] L- и R-триггеры
  uint8_t report[9] = {0};
  report[0] = buttons & 0xFF;
  report[1] = (buttons >> 8) & 0xFF;
  report[2] = readHat() & 0x0F;
  report[3] = (uint8_t)readStickAxis(LSTICK_X_PIN, stickCenter[0], false);
  report[4] = (uint8_t)readStickAxis(LSTICK_Y_PIN, stickCenter[1], INVERT_Y);
  report[5] = (uint8_t)readStickAxis(RSTICK_X_PIN, stickCenter[2], false);
  report[6] = (uint8_t)readStickAxis(RSTICK_Y_PIN, stickCenter[3], INVERT_Y);
  report[7] = (uint8_t)readTrigger(TRIG_L_PIN);
  report[8] = (uint8_t)readTrigger(TRIG_R_PIN);

  if (memcmp(report, lastReport, sizeof(report)) != 0) {
    pInput->setValue(report, sizeof(report));
    pInput->notify();
    memcpy(lastReport, report, sizeof(report));
  }
}

void drawSmoothLoadingAnimation(int x, int y, int size, uint8_t frame) {
  display.drawCircle(x, y, size, SSD1306_WHITE);
  float angle = frame * (2 * 3.14159 / 8.0);
  float tipX = x + (size - 1) * cos(angle);
  float tipY = y + (size - 1) * sin(angle);
  float baseX = x + (size / 3) * cos(angle);
  float baseY = y + (size / 3) * sin(angle);
  display.drawLine(baseX, baseY, tipX, tipY, SSD1306_WHITE);
  float dx = tipX - baseX;
  float dy = tipY - baseY;
  float len = sqrt(dx*dx + dy*dy);
  if (len > 0) { dx /= len; dy /= len; }
  int16_t p1x = (int16_t)tipX; int16_t p1y = (int16_t)tipY;
  int16_t p2x = (int16_t)(tipX - dx*2 + dy*1.5); int16_t p2y = (int16_t)(tipY - dy*2 - dx*1.5);
  int16_t p3x = (int16_t)(tipX - dx*2 - dy*1.5); int16_t p3y = (int16_t)(tipY - dy*2 + dx*1.5);
  display.fillTriangle(p1x, p1y, p2x, p2y, p3x, p3y, SSD1306_WHITE);
}
