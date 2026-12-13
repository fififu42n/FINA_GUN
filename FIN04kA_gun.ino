/*
  IMU-пистолет — Bluetooth-мышь
  Плата:    ESP32-C3 SuperMini
  Гироскопчик:   MPU-6050 (модуль GY-521)
  Ядро:     "esp32 by Espressif Systems" версии 2.0.17
  Библиотека: ESP32-BLE-Mouse (T-vK)

  Управление:
    белая 1  (GPIO0)  — ЛКМ
    белая 2  (GPIO1)  — ПКМ
    красная  (GPIO3)  — вкл/выкл
    синяя    (GPIO4)  — короткое нажатие: показать статус; удержание 2 с: режим сопряжения с новым ПК
    чёрная   (GPIO5)  — центровка курсора
    светодиод (GPIO10) через резистор 220-330 Ом на GND
*/

#include <Wire.h>
#include <BleMouse.h>
#include <esp_sleep.h>
#include <esp_gap_ble_api.h>
#include <driver/gpio.h>

// ===================== ПИНЫ =====================
const int PIN_SDA    = 6;
const int PIN_SCL    = 7;
const int PIN_FIRE   = 0;   // белая 1: ЛКМ
const int PIN_RMB    = 1;   // белая 2: ПКМ
const int PIN_POWER  = 3;   // красная: вкл/вфкл
const int PIN_BT     = 4;   // синяя: Bluetooth
const int PIN_CENTER = 5;   // чёрная: центровка
const int PIN_LED    = 10;  // светодиод

// ===================== НАСТРОЙКИ =====================
// Чувствительность: сколько пикселей проходит курсор на 1 градус поворота пистолета
float SENS_X = 25.0f;
float SENS_Y = 25.0f;

// Направлениее
float DIR_X = -1.0f;
float DIR_Y = 1.0f;

// Влево-вправо (yaw), Вверх-вниз (pitch).
// 0 = X, 1 = Y, 2 = Z.
const int YAW_AXIS   = 2;
const int PITCH_AXIS = 1;

const float DEADZONE_DPS = 0.5f;  // мелкие повороты (°/с) игнорируются, чтобы курсор не дрожал
const float SMOOTH       = 0.4f;  // сглаживание: 1.0 = без сглаживания, меньше = плавнее, но с задержкой
const float STILL_DPS    = 0.6f;  // ниже этого порога считаем, что пистолет неподвижен (подстройка нуля)

// Разрешение экрана (для центровки)
const int SCREEN_W = 1920;
const int SCREEN_H = 1080;
// Поправочные коэффициенты центровки (если курсор останавливается не точно по центру)
float CENTER_SCALE_X = 1.0f;
float CENTER_SCALE_Y = 1.0f;
const int CENTER_STEP  = 20;  // шаг движения к центру (пикселей за отправку)
const int CENTER_DELAY = 8;   // пауза между отправками, мс

const unsigned long POWER_HOLD_MS = 1500;           // удержание красной для выключения
const unsigned long PAIR_HOLD_MS  = 2000;           // удержание синей для сопряжения
const unsigned long IDLE_SLEEP_MS = 10UL * 60000UL; // автоотключение при бездействии (0 = выключено)

const bool DEBUG_SERIAL = false;  // true — выводить скорости в Serial Monitor

// ===================== ОСТАЛЬНОЕ =====================
const uint8_t MPU_ADDR = 0x68;
const float GYRO_LSB = 32.8f;     // для диапазона ±1000 °/с

BleMouse bleMouse("FINA_GUN", "DIY", 100);

struct Button {
  uint8_t pin;
  bool state;            // true = нажата (после защиты от дребезга)
  bool lastRaw;
  unsigned long changedAt;
  unsigned long pressedAt;
  Button(uint8_t p) : pin(p), state(false), lastRaw(false), changedAt(0), pressedAt(0) {}
  void begin() { pinMode(pin, INPUT_PULLUP); }
  // true, если состояние изменилось
  bool update() {
    bool raw = (digitalRead(pin) == LOW);
    if (raw != lastRaw) { lastRaw = raw; changedAt = millis(); }
    if ((millis() - changedAt >= 15) && raw != state) {
      state = raw;
      if (state) pressedAt = millis();
      return true;
    }
    return false;
  }
};

Button bFire(PIN_FIRE), bRmb(PIN_RMB), bPower(PIN_POWER), bBt(PIN_BT), bCenter(PIN_CENTER);

float bias[3] = {0, 0, 0};
float filt[3] = {0, 0, 0};
float accX = 0, accY = 0;
unsigned long lastImuUs = 0;
unsigned long lastActivity = 0;
bool btLongHandled = false;

// ---------- светодиод ----------
void blinkLed(int n, int ms) {
  for (int i = 0; i < n; i++) {
    digitalWrite(PIN_LED, HIGH); delay(ms);
    digitalWrite(PIN_LED, LOW);  delay(ms);
  }
}

// ---------- MPU-6050 ----------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                                   // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
  uint8_t who = Wire.read();
  Serial.printf("MPU WHO_AM_I = 0x%02X\n", who);     // у настоящего MPU-6050 это 0x68
  mpuWrite(0x6B, 0x00);                               // выйти из сна
  delay(100);
  mpuWrite(0x1A, 0x03);                               // фильтр ~44 Гц
  mpuWrite(0x1B, 0x10);                               // гироскоп ±1000 °/с
  mpuWrite(0x19, 0x09);                               // 100 Гц
  return true;
}

bool readGyro(float g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);                                   // GYRO_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    int16_t raw = (int16_t)((hi << 8) | lo);
    g[i] = raw / GYRO_LSB;
  }
  return true;
}

void calibrateGyro() {
  float sum[3] = {0, 0, 0};
  int n = 0;
  for (int i = 0; i < 400; i++) {                     // ~2 секунды, пистолет должен лежать неподвижно
    float g[3];
    if (readGyro(g)) {
      for (int k = 0; k < 3; k++) sum[k] += g[k];
      n++;
    }
    digitalWrite(PIN_LED, (i / 10) % 2);
    delay(5);
  }
  digitalWrite(PIN_LED, LOW);
  if (n > 0) for (int k = 0; k < 3; k++) bias[k] = sum[k] / n;
  for (int k = 0; k < 3; k++) filt[k] = 0;
}

// ---------- мышь ----------
void sendMove(float dx, float dy) {
  accX += dx;
  accY += dy;
  int ix = (int)accX;       // целая часть (к нулю)
  int iy = (int)accY;
  accX -= ix;               // дробный остаток копим до следующего раза
  accY -= iy;
  while (ix != 0 || iy != 0) {
    int sx = constrain(ix, -127, 127);
    int sy = constrain(iy, -127, 127);
    bleMouse.move(sx, sy);
    ix -= sx;
    iy -= sy;
  }
}

// Центровка: прижимаем курсор к левому верхнему углу, затем двигаем на половину экрана.
// Для точности отключите "повышенную точность указателя" в настройках мыши Windows.
void centerCursor() {
  int slamCount = max(SCREEN_W, SCREEN_H) / 127 + 8;
  for (int i = 0; i < slamCount; i++) {
    bleMouse.move(-127, -127);
    delay(CENTER_DELAY);
  }
  int remX = (int)(SCREEN_W / 2 * CENTER_SCALE_X);
  int remY = (int)(SCREEN_H / 2 * CENTER_SCALE_Y);
  while (remX > 0 || remY > 0) {
    int sx = min(remX, CENTER_STEP);
    int sy = min(remY, CENTER_STEP);
    bleMouse.move(sx, sy);
    remX -= sx;
    remY -= sy;
    delay(CENTER_DELAY);
  }
  accX = accY = 0;
  lastImuUs = micros();
}

// ---------- Bluetooth ----------
void clearBonds() {
  int n = esp_ble_get_bond_device_num();
  if (n > 0) {
    esp_ble_bond_dev_t *list = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * n);
    if (list) {
      esp_ble_get_bond_device_list(&n, list);
      for (int i = 0; i < n; i++) esp_ble_remove_bond_device(list[i].bd_addr);
      free(list);
    }
  }
}

// ---------- сон ----------
void goToSleep() {
  bleMouse.release(MOUSE_LEFT);
  bleMouse.release(MOUSE_RIGHT);
  mpuWrite(0x6B, 0x40);                               // датчик в спящий режим
  digitalWrite(PIN_LED, LOW);
  while (digitalRead(PIN_POWER) == LOW) delay(10);    // ждём отпускания, иначе сразу проснёмся
  delay(100);
  gpio_pullup_en((gpio_num_t)PIN_POWER);
  gpio_hold_en((gpio_num_t)PIN_POWER);
  gpio_deep_sleep_hold_en();
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_POWER, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

void markActive() { lastActivity = millis(); }

// ===================== SETUP =====================
void setup() {
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_POWER);

  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  bFire.begin(); bRmb.begin(); bPower.begin(); bBt.begin(); bCenter.begin();

  // Если нас разбудили красной кнопкой — ждём, пока её отпустят
  while (digitalRead(PIN_POWER) == LOW) delay(10);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!mpuInit()) {
    // Датчик не найден: мигаем бесконечно, смотрите Serial Monitor и проверьте провода SDA/SCL/питание
    while (true) {
      Serial.println("MPU-6050 не найден! Проверьте подключение SDA/SCL/VCC/GND");
      blinkLed(10, 60);
      delay(1000);
    }
  }

  calibrateGyro();     // во время мигания светодиода держите пистолет неподвижно

  bleMouse.begin();
  lastImuUs = micros();
  markActive();
  blinkLed(2, 100);    // готово
}

// ===================== LOOP =====================
void loop() {
  bool connected = bleMouse.isConnected();

  // ---- кнопки ----
  if (bFire.update()) {
    markActive();
    if (connected) { if (bFire.state) bleMouse.press(MOUSE_LEFT); else bleMouse.release(MOUSE_LEFT); }
  }
  if (bRmb.update()) {
    markActive();
    if (connected) { if (bRmb.state) bleMouse.press(MOUSE_RIGHT); else bleMouse.release(MOUSE_RIGHT); }
  }
  if (bCenter.update() && bCenter.state) {
    markActive();
    if (connected) centerCursor();
  }

  // красная: удержание = выключение
  if (bPower.update() && bPower.state) markActive();
  if (bPower.state && (millis() - bPower.pressedAt >= POWER_HOLD_MS)) {
    blinkLed(3, 80);
    goToSleep();
  }

  // синяя: короткое нажатие = статус, удержание = сопряжение с новым компьютером
  if (bBt.update()) {
    markActive();
    if (bBt.state) {
      btLongHandled = false;
    } else if (!btLongHandled) {
      blinkLed(connected ? 2 : 1, 150);
    }
  }
  if (bBt.state && !btLongHandled && (millis() - bBt.pressedAt >= PAIR_HOLD_MS)) {
    btLongHandled = true;
    blinkLed(5, 60);
    clearBonds();
    delay(200);
    ESP.restart();                                    // после перезапуска плата видна всем для нового сопряжения
  }

  // ---- гироскоп -> курсор (100 раз в секунду) ----
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs >= 10000) {
    float dt = (nowUs - lastImuUs) / 1000000.0f;
    lastImuUs = nowUs;
    if (dt > 0.05f) dt = 0.05f;

    float g[3];
    if (readGyro(g)) {
      float r[3];
      for (int i = 0; i < 3; i++) r[i] = g[i] - bias[i];

      // медленная подстройка нуля, пока пистолет неподвижен (борьба с дрейфом)
      if (fabsf(r[0]) < STILL_DPS && fabsf(r[1]) < STILL_DPS && fabsf(r[2]) < STILL_DPS) {
        for (int i = 0; i < 3; i++) bias[i] += 0.002f * r[i];
      }

      for (int i = 0; i < 3; i++) filt[i] += SMOOTH * (r[i] - filt[i]);

      float yaw   = filt[YAW_AXIS];
      float pitch = filt[PITCH_AXIS];

      if (fabsf(yaw)   < DEADZONE_DPS) yaw = 0;
      if (fabsf(pitch) < DEADZONE_DPS) pitch = 0;

      if (fabsf(yaw) > 5 || fabsf(pitch) > 5) markActive();

      if (connected) {
        sendMove(DIR_X * yaw * SENS_X * dt, DIR_Y * pitch * SENS_Y * dt);
      }

      if (DEBUG_SERIAL) Serial.printf("yaw=%.2f pitch=%.2f\n", yaw, pitch);
    }
  }

  // ---- индикация ----
  unsigned long t = millis();
  if (connected) digitalWrite(PIN_LED, (t % 3000) < 40);   // редкая короткая вспышка
  else           digitalWrite(PIN_LED, (t % 600) < 300);   // быстро мигает: ждёт подключения

  // ---- автоотключение ----
  if (IDLE_SLEEP_MS > 0 && (millis() - lastActivity > IDLE_SLEEP_MS)) {
    blinkLed(3, 80);
    goToSleep();
  }

  delay(1);
}
