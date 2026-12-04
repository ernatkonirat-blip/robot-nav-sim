/*
  robot_ble_bridge.ino — ESP32 «көпірі»: роботтың миы сайтта (Python), бұл тек датчик пен мотор
  Нұсқа: 2 × 28BYJ-48 қадамдық мотор + 2 × ULN2003 драйвер
  СӨЖ №3, 1-нұсқа · Автор: Ернат Маратұлы

  Не істейді:
    - қадамдық моторларды жарты қадаммен айналдырады (2.5 кГц таймер, үдеу шектеулі);
      жасалған қадам саны = энкодер (бір дөңгелек айналымы = 4096 жарты қадам)
    - 200 Гц: MPU-9250 гироскоп/акселерометрін оқиды, гироскоп бұрышын интегралдайды
    - 20 Гц: Bluetooth (BLE) арқылы 20 байт телеметрия жібереді
    - сайттан келген команда: моторлар (−100..100 % = максимал жылдамдықтың үлесі), серво режимі
        0 = алға қара, 1 = ары-бері радар, 2 = бір рет толық скан (30°..150°)
    - қауіпсіздік: 0.4 с команда келмесе, моторлар тоқтайды

  Сайт: https://ernatkonirat-blip.github.io/robot-nav-sim/#real  (Chrome / Edge, Bluetooth қосулы)
  BLE атауы: NavRobot

  Кітапханалар (Library Manager): "ESP32Servo" (Kevin Harrington), "VL53L0X" (Pololu)
  Tools -> Partition Scheme: "Huge APP (3MB No OTA)"

  Жалғау:
    Сол ULN2003: IN1 25, IN2 26, IN3 27, IN4 14
    Оң  ULN2003: IN1 13, IN2 32, IN3 16, IN4 17
    ULN2003 "+ 5-12V" / "−": бөлек 5 В көзі (төмендеткіш модуль), GND ортақ
    I2C (SDA 21, SCL 22): MPU-9250 0x68, VL53L0X 0x29
    Серво SG90: сигнал 23, қуат 5V
*/
#include <Wire.h>
#include <ESP32Servo.h>
#include <VL53L0X.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include "esp_system.h"
#include "esp_timer.h"

// ---------- қадамдық моторлар ----------
const int PINS_L[4] = {25, 26, 27, 14};
const int PINS_R[4] = {13, 32, 16, 17};
const bool INVERT_L = false;          // моторлар айна-қарама орнатылған: біреуі кері айналуы керек
const bool INVERT_R = true;           // робот «алға» дегенде бір дөңгелек артқа айналса, осы екеуін ауыстыр
const float MAX_SPS = 900.0;          // максимал жылдамдық, жарты қадам/с (~13 айн/мин). Мотор «тырсылдап» тұрса азайт
const float ACCEL   = 2500.0;         // үдеу, жарты қадам/с²
const uint32_t TICK_US = 400;         // таймер кезеңі (2.5 кГц)
const uint8_t SEQ[8][4] = {{1,0,0,0},{1,1,0,0},{0,1,0,0},{0,1,1,0},{0,0,1,0},{0,0,1,1},{0,0,0,1},{1,0,0,1}};

struct Stepper {
  const int *pins; bool inv;
  volatile float target = 0;          // қажетті жылдамдық, жарты қадам/с (+ = робот алға)
  float rate = 0, acc = 0;
  int phase = 0;
  volatile long steps = 0;            // жасалған қадамдар (+ = робот алға) -> телеметрия
  uint32_t idle = 0; bool released = true;
};
Stepper mL{PINS_L, INVERT_L}, mR{PINS_R, INVERT_R};

void writeCoils(Stepper &m) {
  for (int i = 0; i < 4; i++) digitalWrite(m.pins[i], SEQ[m.phase][i]);
  m.released = false;
}
void releaseCoils(Stepper &m) {      // тоқтағанда катушкалардан токты алып, қызудан сақтау
  for (int i = 0; i < 4; i++) digitalWrite(m.pins[i], LOW);
  m.released = true;
}
void motorTick(Stepper &m) {
  const float dt = TICK_US / 1e6f, dv = ACCEL * dt;
  float t = m.target;
  if (m.rate < t) m.rate = min(m.rate + dv, t); else if (m.rate > t) m.rate = max(m.rate - dv, t);
  m.acc += m.rate * dt;
  int dir = 0;
  if (m.acc >= 1.0f) { m.acc -= 1.0f; dir = 1; } else if (m.acc <= -1.0f) { m.acc += 1.0f; dir = -1; }
  if (dir) {
    m.phase = (m.phase + (m.inv ? -dir : dir)) & 7;
    writeCoils(m);
    m.steps += dir;
    m.idle = 0;
  } else if (m.rate == 0 && t == 0 && !m.released && ++m.idle > 500) {   // 0.2 с тоқтап тұрса
    releaseCoils(m);
    m.acc = 0;
  }
}
void stepTimer(void *) { motorTick(mL); motorTick(mR); }

// ---------- басқалары ----------
const int SERVO_PIN = 23;
const int SERVO_SIGN = 1;             // радарда сол/оң ауысса -1
#define SVC_UUID "7a1e0001-5c3b-4d6e-9f10-6e6176726f62"
#define TEL_UUID "7a1e0002-5c3b-4d6e-9f10-6e6176726f62"
#define CMD_UUID "7a1e0003-5c3b-4d6e-9f10-6e6176726f62"

TwoWire &busL = Wire;
const uint8_t MPU = 0x68;
Servo servo;
VL53L0X tof;
BLECharacteristic *telChar = nullptr;
volatile bool bleConnected = false;

volatile int cmdL = 0, cmdR = 0, cmdMode = 0, cmdSeq = 0;
volatile unsigned long cmdT = 0;
bool mpuOk = false, tofOk = false;
float gzBias = 0, gyroAng = 0;
float axSum = 0; int axN = 0;

const int SCAN_MIN = 30, SCAN_MAX = 150, SCAN_STEP = 10;
int servoAngle = 90, scanMode = 0, scanDir = 1;
uint8_t startedSeq = 0, doneSeq = 0;
unsigned long settleUntil = 0;
uint16_t tofMM = 0; uint8_t tofAng = 90;
uint8_t telCount = 0;

// ================= I2C / MPU =================
bool wr(TwoWire &b, uint8_t addr, uint8_t reg, uint8_t val) {
  b.beginTransmission(addr); b.write(reg); b.write(val);
  return b.endTransmission() == 0;
}
bool rd(TwoWire &b, uint8_t addr, uint8_t reg, uint8_t *buf, int n) {
  b.beginTransmission(addr); b.write(reg);
  if (b.endTransmission(false) != 0) return false;
  if (b.requestFrom((int)addr, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = b.read();
  return true;
}
bool mpuRead(float &ax, float &gz) {
  uint8_t d[14];
  if (!rd(busL, MPU, 0x3B, d, 14)) return false;
  ax = (int16_t)(d[0] << 8 | d[1]) / 16384.0;
  gz = (int16_t)(d[12] << 8 | d[13]) / 65.5;
  return true;
}

// ================= серво + VL53L0X =================
void servoTo(int a, unsigned long extra = 0) {
  servoAngle = a;
  servo.write(90 + SERVO_SIGN * (a - 90));
  settleUntil = millis() + 100 + extra;
}
void scannerStep() {
  if (!tofOk) return;
  if (cmdMode == 2 && cmdSeq != 0 && cmdSeq != startedSeq) {
    startedSeq = cmdSeq; scanMode = 2; servoTo(SCAN_MIN, 250);
  } else if (scanMode != 2) {
    scanMode = cmdMode == 1 ? 1 : 0;
  }
  if (scanMode == 0 && servoAngle != 90) { servoTo(90, 80); return; }
  if ((long)(millis() - settleUntil) < 0) return;
  if ((tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;
  uint16_t mm = tof.readRangeContinuousMillimeters();
  tofMM = (tof.timeoutOccurred() || mm >= 2000) ? 65535 : max<uint16_t>(mm, 1);
  tofAng = servoAngle;
  if (scanMode == 2) {
    if (servoAngle >= SCAN_MAX) { doneSeq = startedSeq; scanMode = 0; servoTo(90, 100); }
    else servoTo(servoAngle + SCAN_STEP);
  } else if (scanMode == 1) {
    int n = servoAngle + scanDir * SCAN_STEP;
    if (n > SCAN_MAX || n < SCAN_MIN) { scanDir = -scanDir; n = servoAngle + scanDir * SCAN_STEP; }
    servoTo(n);
  }
}

// ================= BLE =================
const char* bleReason(int r) {
  switch (r) {
    case 0x08: return "байланыс уақыты бітті (сигнал әлсіз немесе ESP32 өшіп қалды)";
    case 0x13: return "сайт/компьютер өзі ажыратты";
    case 0x16: return "ESP32 өзі ажыратты";
    case 0x3E: return "байланыс орнамады";
    default:   return "басқа себеп";
  }
}
class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { bleConnected = true; Serial.println("[BLE] қосылды"); }
  void onDisconnect(BLEServer *s, esp_ble_gatts_cb_param_t *param) override {
    bleConnected = false;
    cmdL = cmdR = 0; cmdMode = 0;
    int r = param ? param->disconnect.reason : -1;
    Serial.printf("[BLE] ажырады, себебі 0x%02X: %s\n", r, bleReason(r));
    BLEDevice::startAdvertising();
  }
};
class CmdCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();                    // core 3.x: String, 2.x: std::string
    if (v.length() < 5 || (uint8_t)v[0] != 0xA5) return;
    cmdL = constrain((int8_t)v[1], -100, 100);
    cmdR = constrain((int8_t)v[2], -100, 100);
    cmdMode = (uint8_t)v[3];
    cmdSeq = (uint8_t)v[4];
    cmdT = millis();
    static int pl = 999, pr = 999, pm = -1;
    if (cmdL != pl || cmdR != pr || cmdMode != pm) {
      Serial.printf("[CMD] мотор %d %d, серво режимі %d\n", (int)cmdL, (int)cmdR, (int)cmdMode);
      pl = cmdL; pr = cmdR; pm = cmdMode;
    }
  }
};

void sendTelemetry() {
  uint8_t p[20];
  int32_t eL = mL.steps, eR = mR.steps, g = (int32_t)(gyroAng * 10000.0f);
  int16_t ax = axN ? (int16_t)(axSum / axN * 1000.0f) : 0;
  axSum = 0; axN = 0;
  uint8_t fl = (mpuOk ? 1 : 0) | (tofOk ? 2 : 0) | 4 | 8 | (scanMode == 2 ? 16 : 0) | (millis() < 15000 ? 32 : 0);
  memcpy(p + 0, &eL, 4); memcpy(p + 4, &eR, 4); memcpy(p + 8, &g, 4);
  memcpy(p + 12, &ax, 2); memcpy(p + 14, &tofMM, 2);
  p[16] = tofAng; p[17] = fl; p[18] = doneSeq; p[19] = telCount++;
  tofMM = 0;
  telChar->setValue(p, 20);
  telChar->notify();
}

// ================= setup / loop =================
const char* resetText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "қуат қосылды (қалыпты)";
    case ESP_RST_BROWNOUT: return "КЕРНЕУ ТҮСІП КЕТТІ (brownout) — қуат жетпеді";
    case ESP_RST_PANIC:    return "бағдарлама қатесі (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog: бағдарлама тұрып қалды";
    case ESP_RST_SW:       return "бағдарлама өзі қайта қосты";
    default:               return "басқа";
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("\n=== ESP32 қосылды. Қайта жүктелу себебі: %s ===\n", resetText(esp_reset_reason()));

  for (int i = 0; i < 4; i++) { pinMode(PINS_L[i], OUTPUT); pinMode(PINS_R[i], OUTPUT); }
  releaseCoils(mL); releaseCoils(mR);
  esp_timer_handle_t th;
  esp_timer_create_args_t ta = {};
  ta.callback = &stepTimer; ta.name = "steppers";
  esp_timer_create(&ta, &th);
  esp_timer_start_periodic(th, TICK_US);

  busL.begin(21, 22, 400000);
  delay(100);
  uint8_t who = 0;
  rd(busL, MPU, 0x75, &who, 1);
  mpuOk = (who == 0x71 || who == 0x73 || who == 0x70 || who == 0x68);
  if (mpuOk) {
    wr(busL, MPU, 0x6B, 0x00); delay(50);
    wr(busL, MPU, 0x1A, 0x03); wr(busL, MPU, 0x1B, 0x08); wr(busL, MPU, 0x1C, 0x00);
    Serial.println("IMU калибрленуде, робот қозғалмасын (2 с)...");
    float s = 0; int n = 0; float a, gz;
    for (int i = 0; i < 400; i++) { if (mpuRead(a, gz)) { s += gz; n++; } delay(5); }
    gzBias = n ? s / n : 0;
  }

  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  servoTo(90);
  tof.setTimeout(100);
  tofOk = tof.init();
  if (tofOk) { tof.setMeasurementTimingBudget(33000); tof.startContinuous(); }
  Serial.printf("MPU %s, VL53L0X %s\n", mpuOk ? "OK" : "ЖОҚ", tofOk ? "OK" : "ЖОҚ");

  BLEDevice::init("NavRobot");
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService *svc = srv->createService(SVC_UUID);
  telChar = svc->createCharacteristic(TEL_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  telChar->addDescriptor(new BLE2902());
  BLECharacteristic *cmd = svc->createCharacteristic(CMD_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmd->setCallbacks(new CmdCb());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE дайын: NavRobot. Serial-да 'f' жазсаң, екі мотор 2 с алға айналады (тексеру).");
}

void loop() {
  static unsigned long tS = micros(), tT = 0, testUntil = 0;
  if (micros() - tS >= 5000) {                         // 200 Гц IMU
    float dt = (micros() - tS) / 1e6; tS = micros();
    float a, gz;
    if (mpuOk && mpuRead(a, gz)) {
      gz -= gzBias;
      if (fabs(gz) < 0.3) gz = 0;
      gyroAng += gz * DEG_TO_RAD * dt;
      axSum += a; axN++;
    }
  }
  scannerStep();

  // Serial тест: 'f' -> 2 с алға (Bluetooth-сыз тексеру үшін)
  if (Serial.available() && Serial.read() == 'f') { testUntil = millis() + 2000; Serial.println("Тест: алға 2 с"); }

  bool fresh = bleConnected && (millis() - cmdT < 400);
  int l = fresh ? cmdL : 0, r = fresh ? cmdR : 0;
  if (millis() < testUntil) { l = 70; r = 70; }
  mL.target = l / 100.0f * MAX_SPS;
  mR.target = r / 100.0f * MAX_SPS;

  if (bleConnected && millis() - tT >= 50) { tT = millis(); sendTelemetry(); }
}
