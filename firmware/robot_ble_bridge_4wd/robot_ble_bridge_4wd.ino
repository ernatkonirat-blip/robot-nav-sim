/*
  robot_ble_bridge_4wd.ino — ESP32 «көпірі» (4WD нұсқасы): роботтың миы сайтта (Python), бұл тек датчик пен мотор
  СӨЖ №3, 1-нұсқа · Автор: Ернат Маратұлы

  Не істейді:
    - LM393 жылдамдық датчиктерін үзіліс (interrupt) арқылы санайды,
    - 200 Гц: MPU-9250 гироскоп/акселерометрін оқиды,
      гироскоп бұрышын интегралдайды (калибрлеуден кейін)
    - 20 Гц: Bluetooth (BLE) арқылы 20 байт телеметрия жібереді
    - сайттан келген команда: моторлар (−100..100 %), серво режимі
        0 = алға қара, 1 = ары-бері радар, 2 = бір рет толық скан (30°..150°)
    - қауіпсіздік: 0.4 с команда келмесе, моторлар тоқтайды

  Сайт: https://ernatkonirat-blip.github.io/robot-nav-sim/#real  (Chrome / Edge, Bluetooth қосулы)
  BLE атауы: NavRobot

  Кітапханалар (Library Manager): "ESP32Servo" (Kevin Harrington), "VL53L0X" (Pololu)
  BLE кітапханасы ESP32 платасының ішінде бар.
  Tools -> Partition Scheme: "Huge APP (3MB No OTA)" (BLE көп орын алады)

  4WD: төрт DC мотор, бір L298N. Әр жақтың екі моторы бір арнаға параллель:
    сол алдыңғы + сол артқы -> OUT1/OUT2, оң алдыңғы + оң артқы -> OUT3/OUT4.
  Сайттағы «Баптау -> Мотор түрі»: 4WD. ESP32-ні пауэрбанктен (USB) қоректендіріңіз.

  Жалғау:
    L298N: ENA 25, IN1 26, IN2 27 (сол) · ENB 33, IN3 14, IN4 13 (оң)
    I2C (SDA 21, SCL 22): MPU-9250 0x68, VL53L0X 0x29
    LM393 жылдамдық датчигі: сол D0 -> GPIO 34, оң D0 -> GPIO 35, VCC -> 3V3
    (дискіде 20 саңылау; бағытты датчик білмейді, сондықтан мотор командасының белгісінен алынады)
    Серво SG90: сигнал 23, қуат 5V
*/
#include <Wire.h>
#include <ESP32Servo.h>
#include <VL53L0X.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include "esp_system.h"

// ---------- пиндер ----------
const int ENA = 25, IN1 = 26, IN2 = 27;
const int ENB = 33, IN3 = 14, IN4 = 13;
const bool INVERT_L = false, INVERT_R = false;   // robot4wd_test-те табылған мән
const int PWM_MIN = 120;
const int SERVO_PIN = 23;
const int SERVO_SIGN = 1;                        // радарда сол/оң ауысса -1

// ---------- BLE UUID (сайттағымен бірдей) ----------
#define SVC_UUID "7a1e0001-5c3b-4d6e-9f10-6e6176726f62"
#define TEL_UUID "7a1e0002-5c3b-4d6e-9f10-6e6176726f62"
#define CMD_UUID "7a1e0003-5c3b-4d6e-9f10-6e6176726f62"

TwoWire &busL = Wire;
const uint8_t MPU = 0x68;
const int ENC_L = 34, ENC_R = 35;        // LM393 D0 (34/35 тек кіріс, тартқыш резистор модульдің өзінде)
const uint32_t ENC_DEBOUNCE_US = 1500;   // бір саңылаудан қос импульс санамау үшін
Servo servo;
VL53L0X tof;
BLECharacteristic *telChar = nullptr;
volatile bool bleConnected = false;

// ---------- күй ----------
volatile int cmdL = 0, cmdR = 0, cmdMode = 0, cmdSeq = 0;
volatile unsigned long cmdT = 0;
bool mpuOk = false, tofOk = false;
float gzBias = 0, gyroAng = 0;           // рад
float axSum = 0; int axN = 0;
long ticksL = 0, ticksR = 0;
volatile long ticksL_isr = 0, ticksR_isr = 0;
volatile int dirL = 1, dirR = 1;          // соңғы мотор бағыты (+1 алға, -1 артқа)
volatile uint32_t lastL_us = 0, lastR_us = 0;
void IRAM_ATTR isrL() { uint32_t t = micros(); if (t - lastL_us > ENC_DEBOUNCE_US) { lastL_us = t; ticksL_isr += dirL; } }
void IRAM_ATTR isrR() { uint32_t t = micros(); if (t - lastR_us > ENC_DEBOUNCE_US) { lastR_us = t; ticksR_isr += dirR; } }

// сканер
const int SCAN_MIN = 30, SCAN_MAX = 150, SCAN_STEP = 10;
int servoAngle = 90, scanMode = 0, scanIdx = 0, scanDir = 1;
uint8_t startedSeq = 0, doneSeq = 0;
unsigned long settleUntil = 0;
uint16_t tofMM = 0; uint8_t tofAng = 90;  // соңғы жаңа өлшем (0 = жоқ)
uint8_t telCount = 0;

// ================= моторлар =================
void setMotor(int en, int a, int b, int v, bool inv) {
  if (inv) v = -v;
  v = constrain(v, -255, 255);
  if (v == 0) { digitalWrite(a, LOW); digitalWrite(b, LOW); analogWrite(en, 0); return; }
  int p = map(abs(v), 1, 255, PWM_MIN, 255);
  digitalWrite(a, v > 0 ? HIGH : LOW);
  digitalWrite(b, v > 0 ? LOW : HIGH);
  analogWrite(en, p);
}
void drive(int l, int r) {
  setMotor(ENA, IN1, IN2, l * 255 / 100, INVERT_L);
  setMotor(ENB, IN3, IN4, r * 255 / 100, INVERT_R);
}

// ================= I2C =================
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
  ax = (int16_t)(d[0] << 8 | d[1]) / 16384.0;          // g
  gz = (int16_t)(d[12] << 8 | d[13]) / 65.5;            // °/с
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
  // жаңа команда
  if (cmdMode == 2 && cmdSeq != 0 && cmdSeq != startedSeq) {
    startedSeq = cmdSeq; scanMode = 2; scanIdx = 0; servoTo(SCAN_MIN, 250);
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
    case 0x08: return "байланыс уақыты бітті (сигнал әлсіз немесе компьютер жауап бермеді)";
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
    BLEDevice::startAdvertising();            // қайта қосылуға дайын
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
  noInterrupts(); ticksL = ticksL_isr; ticksR = ticksR_isr; interrupts();
  int32_t eL = ticksL, eR = ticksR, g = (int32_t)(gyroAng * 10000.0f);
  int16_t ax = axN ? (int16_t)(axSum / axN * 1000.0f) : 0;
  axSum = 0; axN = 0;
  uint8_t fl = (mpuOk ? 1 : 0) | (tofOk ? 2 : 0) | 4 | 8 | (scanMode == 2 ? 16 : 0) |
               (millis() < 15000 ? 32 : 0);   // жаңа ғана қосылды (қайта жүктелуді анықтау үшін)
  memcpy(p + 0, &eL, 4); memcpy(p + 4, &eR, 4); memcpy(p + 8, &g, 4);
  memcpy(p + 12, &ax, 2); memcpy(p + 14, &tofMM, 2);
  p[16] = tofAng; p[17] = fl; p[18] = doneSeq; p[19] = telCount++;
  tofMM = 0;                                   // өлшем бір рет қана жіберіледі
  telChar->setValue(p, 20);
  telChar->notify();
}

// ================= setup / loop =================
const char* resetText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "қуат қосылды (қалыпты)";
    case ESP_RST_BROWNOUT: return "КЕРНЕУ ТҮСІП КЕТТІ (brownout) — моторлар/серво қуатты тартып алды";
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
  int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  drive(0, 0);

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
  pinMode(ENC_L, INPUT); pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);

  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  servoTo(90);
  tof.setTimeout(100);
  tofOk = tof.init();
  if (tofOk) { tof.setMeasurementTimingBudget(33000); tof.startContinuous(); }

  Serial.printf("MPU %s, VL53L0X %s. LM393: дөңгелекті қолмен бұрап, Serial-дағы тик санын тексеріңіз\n",
                mpuOk ? "OK" : "ЖОҚ", tofOk ? "OK" : "ЖОҚ");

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
  Serial.println("BLE дайын: NavRobot. Сайтта «Bluetooth арқылы қосылу» бас.");
}

void loop() {
  static unsigned long tS = micros(), tT = 0, tM = 0;
  if (micros() - tS >= 5000) {                         // 200 Гц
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

  // моторлар: команда ескірсе (байланыс үзілді) -> тоқта
  static int lastL = 999, lastR = 999;
  bool fresh = bleConnected && (millis() - cmdT < 400);
  int l = fresh ? cmdL : 0, r = fresh ? cmdR : 0;
  if (l != lastL || r != lastR) {
    drive(l, r); lastL = l; lastR = r;
    if (l) dirL = l > 0 ? 1 : -1;            // тоқтағанда соңғы бағыт сақталады (инерциямен айналу)
    if (r) dirR = r > 0 ? 1 : -1;
  }

  if (millis() - tM > 1000) {                          // Serial-ға энкодер тигі (тексеруге)
    tM = millis();
    Serial.printf("[ENC] сол %ld, оң %ld\n", (long)ticksL_isr, (long)ticksR_isr);
  }
  if (bleConnected && millis() - tT >= 50) {           // 20 Гц телеметрия
    tT = millis();
    sendTelemetry();
  }
}
