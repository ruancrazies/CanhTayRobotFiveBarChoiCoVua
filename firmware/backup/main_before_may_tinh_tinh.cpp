/*
 * ESP32 Hardware Tester  -  2x Stepper (TB6600), SG90, DC (L298), 2 limit switch, 2x AS5600 (doc thang qua I2C)
 * AS5600 #1: bus Wire  (SDA = GPIO21, SCL = GPIO22) | AS5600 #2: bus Wire1 (SDA = GPIO16 = RX2, SCL = GPIO17 = TX2)
 * Hai AS5600 co cung dia chi 0x36 nen moi con phai o mot bus rieng. Khong dung Serial2 (trung chan RX2/TX2).
 * Board: ESP32 Dev Module | Arduino-ESP32 core 2.x hoac 3.x | Khong can thu vien ngoai
 * Giao thuc: Serial 115200, moi lenh 1 dong ASCII (xem handle()).
 */
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

// ===================== PIN (theo so do) =====================
#define PIN_DC_ENA 4
#define PIN_DC_IN1 18
#define PIN_DC_IN2 19
#define PIN_SERVO  32
const uint8_t ENC_SDA[2] = {21, 16};    // AS5600 #1: D21, AS5600 #2: RX2
const uint8_t ENC_SCL[2] = {22, 17};    // AS5600 #1: D22, AS5600 #2: TX2
const uint8_t PUL_PIN[2] = {27, 33};   // TB6600 #1, #2: PUL-
const uint8_t DIR_PIN[2] = {14, 25};   // DIR-
const uint8_t ENA_PIN[2] = {13, 26};   // ENA-
const uint8_t LIM_PIN[2] = {35, 34};   // cong tac hanh trinh (NC -> 3V3, pull-down 10k)

// ===================== MUC LOGIC (doi neu can) =====================
// TB6600 noi common-anode (ENA+/DIR+/PUL+ = 3V3) => tin hieu tich cuc o muc LOW
#define PUL_ACTIVE     LOW
#define DIR_FWD_LEVEL  LOW     // muc cua DIR- ung voi chieu "+"
#define ENA_ON_LEVEL   HIGH    // TB6600: opto TAT (HIGH) = driver duoc enable. Neu motor khong giu, doi thanh LOW
#define LIM_PRESSED    LOW     // NC + pull-down: nha = HIGH, nhan/dut day = LOW

#define TICK_HZ   20000        // ISR tao xung step
#define MAX_SPS   8000         // toc do toi da (steps/s)
#define VMIN_SPS  20.0f        // toc do luc bat dau / luc dung (steps/s). Cao qua = giat khi khoi dong (truoc day 150)
#define DIR_SETUP_US 50        // cho sau khi doi DIR, truoc xung dau tien (opto DIR cua TB6600 cham)

// ===================== BU GOC BANG ENCODER (chi lenh ST n MOVE) =====================
// MOVE xong: cho tay het rung, so goc encoder voi goc da lenh; thieu thi phat xung bu, roi do lai. Xung bu khong tinh vao pos
// (pos = goc mong muon). Bu khong duoc: dung, bao CL,n,fail va dat pos = goc that. Chi bu khi encoder da hieu chinh (lenh CAL).
#define STEPS_REV      3200    // 200 buoc x 16 vi buoc, truyen thang 1:1
#define CYCLE_STEPS    64      // motor truot thi luon truot nguyen lan 4 buoc day = 64 vi buoc = 7,2 do
#define CL_TOL_DEG     1.0f    // sai trong khoang nay = dung goc
#define CL_SLIP_DEG    5.0f    // sai tu muc nay = da truot: bu nguyen lan 64 xung
#define CL_SETTLE_MS   300
#define CL_MAX_TRIES   6
#define CL_MAX_MS      20000
#define CL_MAX_TRIM    40      // tong xung bu le toi da (4,5 do), de khong day motor qua diem giu
#define CL_SPS         100.0f  // bu cham: luc keo lon nhat
#define CL_ACC         300.0f
#define CL_HAND_DEG    3.6f    // luc dung yen lech qua muc nay = bi xoay tay: lay moc moi
#define CAL_N          64      // so diem cua bang hieu chinh encoder
#define DC_PWM_HZ 10000
#define SV_MIN_US 500          // SG90: goc 0
#define SV_MAX_US 2400         // SG90: goc 180 (neu servo ku o 2 dau, thu 600 / 2300)
#define SV_ABS_MIN 500         // gioi han cung cho lenh SV US
#define SV_ABS_MAX 2500
#define SV_HOLD_DEFAULT_MS 0   // 0 = giu mai; dat SV HOLD 3000 de tu tat xung sau 3s (chong nong)

// ===================== PWM compat core 2.x / 3.x =====================
// Kenh LEDC chon tuong minh: ESP32 gop kenh (0,1) vao chung 1 timer, (2,3) timer khac...
// DC (10kHz, 8bit) o kenh 0 va servo (50Hz, 14bit) o kenh 2 => 2 timer rieng, khong ghi de tan so cua nhau.
#define CH_DC    0
#define CH_SERVO 2
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(uint8_t pin, uint32_t f, uint8_t res, uint8_t ch) { ledcAttachChannel(pin, f, res, ch); }
void pwmWrite(uint8_t pin, uint32_t duty) { ledcWrite(pin, duty); }
void pwmDetach(uint8_t pin) { ledcDetach(pin); }
#else
static uint8_t chOf[40];
void pwmAttach(uint8_t pin, uint32_t f, uint8_t res, uint8_t ch) { chOf[pin] = ch; ledcSetup(ch, f, res); ledcAttachPin(pin, ch); }
void pwmWrite(uint8_t pin, uint32_t duty) { ledcWrite(chOf[pin], duty); }
void pwmDetach(uint8_t pin) { ledcDetachPin(pin); }
#endif

// ===================== STEPPER =====================
struct Stp {
  // dung trong ISR (chi so nguyen)
  volatile uint32_t rate = 0;       // steps/s
  volatile uint32_t acc = 0;
  volatile bool pulse = false;
  volatile bool moving = false;
  volatile int32_t remaining = 0;
  volatile int32_t pos = 0;
  volatile int8_t dir = 1;
  // dung trong task tang toc
  volatile bool running = false;
  volatile bool homing = false;
  float cur = 0, tgt = 0, accel = 3000, vmin = VMIN_SPS;
  int8_t hitDir = 0;
  // bu goc (chi doi khi giu khoa stpLock)
  volatile uint8_t cl = 0;          // CL_IDLE...
  volatile bool corr = false;       // dang phat xung bu: khong dem vao pos
  bool clHas = false;               // lenh MOVE nay co encoder de kiem tra
  bool refOk = false;               // moc: luc pos = refPos thi encoder = refTurn
  int32_t refPos = 0, clMove = 0;
  float refTurn = 0, clErr = 0;
  uint32_t refGen = 0, clT = 0, clStart = 0;
  int clTries = 0, clNoGain = 0, clTrim = 0, clSent = 0;
  volatile bool msgPend = false;    // loop() in msg roi xoa co
  char msg[64] = "";
} S[2];

enum { CL_IDLE, CL_MOVE, CL_SETTLE, CL_CORR };
bool clOn = true;                   // CL 0 / CL 1
SemaphoreHandle_t stpLock;          // motionTask (core 0) va lenh tu loop() (core 1) khong duoc dong vao motor cung luc
struct StpLock { StpLock() { xSemaphoreTake(stpLock, portMAX_DELAY); } ~StpLock() { xSemaphoreGive(stpLock); } };

// Bang hieu chinh encoder: goc that = goc doc + calTab (1/100 do), noi suy theo goc doc
Preferences prefs;
int16_t calTab[2][CAL_N], calBuf[2][CAL_N];
uint64_t calMask[2] = {0, 0};
volatile bool calOk[2] = {false, false};
volatile int8_t calSign[2] = {-1, -1};   // chieu encoder khi phat xung "+"
// Goc da hieu chinh, cong don qua nhieu vong (task encoder ghi); gen tang khi bi dut quang
volatile float encTurn[2] = {0, 0};
volatile uint32_t encTurnAt[2] = {0, 0}, encGen[2] = {1, 1};
volatile bool linReset[2] = {true, true};

inline float wrap180(float d) { return d - 360.0f * floorf((d + 180.0f) / 360.0f); }

bool statOn = true;   // STAT 0 / STAT 1: tat/bat in STAT
bool limSafety = true;
int dcVal = 0;
uint32_t svUs = 0;

hw_timer_t* tmr = nullptr;

void IRAM_ATTR onTimer() {
  for (int i = 0; i < 2; i++) {
    Stp &s = S[i];
    // Sau 1 xung: ha xung o tick nay, nhung van cong don toc do (bo qua thi chay cham hon lenh).
    // MAX_SPS < TICK_HZ / 2 nen tick nay khong bao gio can phat xung moi.
    bool low = s.pulse;
    if (low) { digitalWrite(PUL_PIN[i], !PUL_ACTIVE); s.pulse = false; }
    uint32_t r = s.rate;
    if (!r) continue;
    if (s.moving && s.remaining <= 0) { s.rate = 0; s.moving = false; continue; }
    s.acc += r;
    if (low) continue;
    if (s.acc >= TICK_HZ) {
      s.acc -= TICK_HZ;
      digitalWrite(PUL_PIN[i], PUL_ACTIVE);
      s.pulse = true;
      if (!s.corr) s.pos += s.dir;
      if (s.moving) s.remaining--;
    }
  }
}

inline bool pressed(int i) { return digitalRead(LIM_PIN[i]) == LIM_PRESSED; }

// Chi goi khi motor dung (rate = 0) hoac chieu khong doi
void setDir(int i, int8_t d) {
  S[i].dir = d;
  digitalWrite(DIR_PIN[i], d > 0 ? DIR_FWD_LEVEL : !DIR_FWD_LEVEL);
  delayMicroseconds(DIR_SETUP_US);
}

bool clReady(int i) {
  uint32_t at = encTurnAt[i];
  return clOn && calOk[i] && at && millis() - at < 150;
}
// Vi tri that theo encoder (xung)
float clMeas(int i) {
  Stp &s = S[i];
  return s.refPos + calSign[i] * (encTurn[i] - s.refTurn) * STEPS_REV / 360.0f;
}
bool clRefGood(int i) { return S[i].refOk && clReady(i) && S[i].refGen == encGen[i]; }

void haltStp(int i) {
  Stp &s = S[i];
  s.rate = 0; s.running = false; s.moving = false; s.homing = false;
  s.cur = 0; s.tgt = 0;
  // bi dung giua luc bu: pos dang la goc mong muon, khong phai goc that
  if ((s.cl == CL_SETTLE || s.cl == CL_CORR) && clRefGood(i)) s.pos = lroundf(clMeas(i));
  s.cl = CL_IDLE; s.corr = false;
}

bool limBlocked(int i, int8_t d) {
  Stp &s = S[i];
  return limSafety && !s.homing && pressed(i) && s.hitDir != 0 && s.hitDir == d;
}

void stpRun(int i, float speed) {
  Stp &s = S[i];
  if (speed == 0) { s.tgt = 0; return; }              // dung co giam toc
  int8_t d = speed > 0 ? 1 : -1;
  if (limBlocked(i, d)) { Serial.println("ERR,limit"); s.homing = false; return; }
  if (s.rate > 0 && d != s.dir) haltStp(i);
  setDir(i, d);
  s.tgt = min(fabsf(speed), (float)MAX_SPS);
  if (s.cl != CL_IDLE) { s.cl = CL_IDLE; s.corr = false; s.refOk = false; }
  s.moving = false;
  if (!s.running || s.rate == 0) { s.cur = min(s.vmin, s.tgt); s.rate = (uint32_t)s.cur; }
  s.running = true;
}

void startPulses(int i, long steps, float speed) {
  Stp &s = S[i];
  setDir(i, steps > 0 ? 1 : -1);
  s.tgt = constrain(fabsf(speed), 1.0f, (float)MAX_SPS);
  s.remaining = labs(steps);
  s.cur = min(s.vmin, s.tgt);
  s.moving = true;
  s.rate = (uint32_t)s.cur;
}

void stpMove(int i, long steps, float speed) {
  Stp &s = S[i];
  if (steps == 0) return;
  int8_t d = steps > 0 ? 1 : -1;
  if (limBlocked(i, d)) { Serial.println("ERR,limit"); return; }
  bool wasMoving = s.rate > 0;
  haltStp(i);
  // moc de so goc: giu moc cu (sai so khong cong don), tru khi motor vua bi xoay tay luc dung yen
  bool keep = clRefGood(i) && (wasMoving || fabsf(clMeas(i) - s.pos) * 360.0f / STEPS_REV <= CL_HAND_DEG);
  if (!keep) {
    s.refOk = clReady(i) && !wasMoving;
    s.refPos = s.pos; s.refTurn = encTurn[i]; s.refGen = encGen[i];
  }
  s.clHas = s.refOk; s.clMove = labs(steps);
  s.clTries = s.clNoGain = s.clTrim = s.clSent = 0;
  s.clErr = 0;
  s.cl = CL_MOVE;
  startPulses(i, steps, speed);
}

void clEnd(int i, const char* fmt, float err) {
  Stp &s = S[i];
  // msgPend truoc, cl sau: STAT khong bao "xong" truoc khi dong CL,... duoc in
  if (fmt) { snprintf(s.msg, sizeof(s.msg), fmt, i + 1, err, s.clTries, s.clSent); s.msgPend = true; }
  s.cl = CL_IDLE;
}

// MOVE xong ma khong kiem tra goc duoc: bao ly do (khong duoc im lang). CL 0 = nguoi dung tu tat, khong bao
const char* clSkipWhy(int i) {
  uint32_t at = encTurnAt[i];
  if (!clOn) return NULL;
  if (!at || millis() - at >= 150) return "CL,%d,skip,enc";      // encoder khong tra loi / khong thay nam cham
  return calOk[i] ? "CL,%d,skip,ref" : "CL,%d,skip,nocal";
}

// Goi moi 2 ms tu motionTask (dang giu khoa)
void clStep(int i) {
  Stp &s = S[i];
  if (s.cl == CL_IDLE) return;
  uint32_t now = millis();
  if (s.cl == CL_MOVE || s.cl == CL_CORR) {
    if (s.moving) return;
    s.corr = false;
    if (!s.clHas) { clEnd(i, clSkipWhy(i), 0); return; }
    if (s.cl == CL_MOVE) s.clStart = now;
    s.cl = CL_SETTLE; s.clT = now;
    return;
  }
  if (now - s.clT < CL_SETTLE_MS) return;
  if (!clRefGood(i)) { s.refOk = false; clEnd(i, "CL,%d,fail,enc,%.1f,%d,%d", 0); return; }
  float meas = clMeas(i);
  float miss = s.pos - meas;                                  // xung con thieu, co dau
  float err = miss * 360.0f / STEPS_REV, a = fabsf(err);
  if (a <= CL_TOL_DEG) { clEnd(i, "CL,%d,ok,%.1f,%d,%d", err); return; }
  const char* why = NULL;
  if (s.clTries && a > s.clErr - 0.5f) s.clNoGain++; else s.clNoGain = 0;
  int32_t n; bool trim = false;
  if (a >= CL_SLIP_DEG) n = lroundf(miss / CYCLE_STEPS) * CYCLE_STEPS;
  else { n = lroundf(miss); trim = true; }
  if (a > s.clMove * 360.0f / STEPS_REV + 20.0f) why = "CL,%d,fail,range,%.1f,%d,%d";      // so do vo ly: khong dam bu
  else if (s.clTries && a > s.clErr + 15.0f)     why = "CL,%d,fail,worse,%.1f,%d,%d";
  else if (s.clNoGain >= 2)                      why = "CL,%d,fail,stuck,%.1f,%d,%d";
  else if (s.clTries >= CL_MAX_TRIES)            why = "CL,%d,fail,tries,%.1f,%d,%d";
  else if (now - s.clStart > CL_MAX_MS)          why = "CL,%d,fail,time,%.1f,%d,%d";
  else if (trim && abs(s.clTrim + n) > CL_MAX_TRIM) why = "CL,%d,fail,trim,%.1f,%d,%d";
  else if (limBlocked(i, n > 0 ? 1 : -1))        why = "CL,%d,fail,limit,%.1f,%d,%d";
  if (why) { s.pos = lroundf(meas); clEnd(i, why, err); return; }
  if (trim) s.clTrim += n;
  s.clErr = a; s.clTries++; s.clSent += n;
  s.corr = true; s.cl = CL_CORR;
  startPulses(i, n, CL_SPS);
}

void motionTask(void*) {
  const float dt = 0.002f;
  for (;;) {
    for (int i = 0; i < 2; i++) {
      StpLock lock;
      Stp &s = S[i];
      clStep(i);
      bool pr = pressed(i);
      if (!pr) s.hitDir = 0;
      if (pr && s.homing) { haltStp(i); s.pos = 0; s.refOk = false; }      // homing xong
      else if (pr && limSafety && s.rate > 0 && s.hitDir == 0) { s.hitDir = s.dir; haltStp(i); }

      if (!(s.running || s.moving)) { s.cur = 0; s.rate = 0; continue; }
      float accel = s.corr ? CL_ACC : s.accel;
      float target = s.tgt;
      if (s.moving) {
        // toc do lon nhat ma van kip dung o dich voi gia toc nay (tru 4 ms di tiep do chu ky dieu khien)
        float left = s.remaining - s.cur * 0.004f;
        float vstop = left > 0 ? sqrtf(2 * accel * left) : 0;
        target = min(target, max(vstop, min(s.vmin, s.tgt)));
      }
      if (s.cur < target) s.cur = min(target, s.cur + accel * dt);
      else if (s.cur > target) s.cur = max(target, s.cur - accel * dt);
      if (s.running && s.tgt == 0 && s.cur <= s.vmin) { s.cur = 0; s.rate = 0; s.running = false; s.corr = false; continue; }
      s.rate = (uint32_t)s.cur;
      if (!(s.running || s.moving)) s.rate = 0;          // ISR vua ket thuc MOVE: khong duoc bat lai xung
    }
    vTaskDelay(2);
  }
}

// ===================== DC / SERVO =====================
void dcSet(int v) {
  v = constrain(v, -255, 255); dcVal = v;
  if (v > 0)      { digitalWrite(PIN_DC_IN1, HIGH); digitalWrite(PIN_DC_IN2, LOW); }
  else if (v < 0) { digitalWrite(PIN_DC_IN1, LOW);  digitalWrite(PIN_DC_IN2, HIGH); }
  else            { digitalWrite(PIN_DC_IN1, LOW);  digitalWrite(PIN_DC_IN2, LOW); }
  pwmWrite(PIN_DC_ENA, abs(v));
}
void dcBrake() { dcVal = 0; digitalWrite(PIN_DC_IN1, HIGH); digitalWrite(PIN_DC_IN2, HIGH); pwmWrite(PIN_DC_ENA, 255); }

uint32_t svHoldMs = SV_HOLD_DEFAULT_MS;
uint32_t svLastMs = 0;

void svWriteUs(uint32_t us) {
  svUs = constrain(us, SV_ABS_MIN, SV_ABS_MAX);
  uint32_t duty = (uint32_t)svUs * 16383UL / 20000UL;   // 50Hz, 14 bit
  pwmWrite(PIN_SERVO, duty);
  svLastMs = millis();
  Serial.printf("SVDBG,us=%lu,duty=%lu\n", (unsigned long)svUs, (unsigned long)duty);
}
void svOff() { svUs = 0; pwmWrite(PIN_SERVO, 0); }

// Test bo qua LEDC: tu bam xung bang digitalWrite (xac dinh loi do LEDC hay do phan cung)
void svBitBang(uint32_t us, uint32_t ms) {
  us = constrain(us, SV_ABS_MIN, SV_ABS_MAX);
  svOff();
  pwmDetach(PIN_SERVO);
  pinMode(PIN_SERVO, OUTPUT);
  Serial.printf("SVDBG,bitbang us=%lu for %lu ms\n", (unsigned long)us, (unsigned long)ms);
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    digitalWrite(PIN_SERVO, HIGH); delayMicroseconds(us);
    digitalWrite(PIN_SERVO, LOW);  delay(19);
  }
  digitalWrite(PIN_SERVO, LOW);
  pwmAttach(PIN_SERVO, 50, 14, CH_SERVO);
  svOff();
  Serial.println("SVDBG,bitbang done");
}

// Chuoi test cham: giua -> lech trai -> lech phai -> giua -> tat (moi buoc 1.2s)
void svSeq() {
  const uint32_t seq[4] = {1500, 1300, 1700, 1500};
  for (int i = 0; i < 4; i++) { svWriteUs(seq[i]); delay(1200); }
  svOff();
  Serial.println("SVDBG,seq done");
}

// ===================== AS5600 (I2C) =====================
#define AS5600_ADDR    0x36
#define AS5600_STATUS  0x0B    // bit 5 MD: thay nam cham, bit 4 ML: nam cham yeu (xa), bit 3 MH: nam cham manh (gan)
#define AS5600_RAW     0x0C    // goc tho 12 bit, 4096 = 360 do (khong phu thuoc ZPOS/MPOS)
#define AS5600_AGC     0x1A
#define AS5600_MAG     0x1B
#define I2C_HZ         100000  // 100kHz: on dinh voi day dai
#define I2C_TIMEOUT_MS 10
#define ENC_PERIOD_MS  20      // chu ky doc moi cam bien
#define ENC_RETRY_MS   500     // cam bien khong tra loi: thu lai sau khoang nay
#define ENC_STALE_MS   300     // so do cu hon khoang nay coi nhu khong doc duoc
#define SCAN_WAIT_MS   2500    // qua khoang nay bao "none" (app cho tra loi 3 s)
#define ENC_NO_ANSWER  (-1.0f) // gia tri trong STAT: khong doc duoc qua I2C
#define ENC_NO_MAGNET  (-2.0f) // gia tri trong STAT: doc duoc nhung khong thay nam cham

// Moi cam bien co mot task rieng: loi I2C (co the treo toi 1 s) khong lam cham loop(), noi nhan lenh STOP.
// Chi task cua cam bien do moi duoc dung bus cua no.
TwoWire* const BUS[2] = {&Wire, &Wire1};
volatile bool encOK[2] = {false, false};
volatile float encVal[2] = {ENC_NO_ANSWER, ENC_NO_ANSWER};
volatile uint32_t encAt[2] = {0, 0};
volatile bool scanReq[2] = {true, true};   // quet ngay luc khoi dong
volatile int capReq = 0, capN = 0;         // capReq: cam bien dang do nhieu (1, 2), 0 = khong
bool scanActive = true;
uint32_t scanAt = 0;
char i2cList[2][48] = {"", ""};
char encInfo[2][80] = {"", ""};

bool encReadOnce(int i, uint8_t reg, uint8_t* out, uint8_t n) {
  TwoWire &w = *BUS[i];
  w.beginTransmission(AS5600_ADDR);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  if (w.requestFrom((uint8_t)AS5600_ADDR, n) != n) return false;
  for (uint8_t k = 0; k < n; k++) out[k] = w.read();
  return true;
}

// Nhieu dong co co the lam hong 1 lan doc: cam bien dang tot thi thu lai toi da 2 lan
bool encRead(int i, uint8_t reg, uint8_t* out, uint8_t n) {
  for (int tryN = encOK[i] ? 3 : 1; tryN > 0; tryN--) if (encReadOnce(i, reg, out, n)) return true;
  return false;
}

// Goc tho 0..4095, -1 = loi I2C
int encRaw(int i) {
  uint8_t b[2];
  if (!encRead(i, AS5600_RAW, b, 2)) return -1;
  return ((b[0] & 0x0F) << 8) | b[1];
}

// Goc 0..360 do, hoac ENC_NO_ANSWER / ENC_NO_MAGNET (chi goi trong task cua cam bien i)
float encMeasure(int i) {
  if (!encOK[i]) {                                         // do truoc bang lenh rong: khong co cam bien thi khong goi requestFrom
    BUS[i]->beginTransmission(AS5600_ADDR);
    if (BUS[i]->endTransmission() != 0) return ENC_NO_ANSWER;
  }
  uint8_t st;
  int raw = -1;
  bool ok = encRead(i, AS5600_STATUS, &st, 1);
  if (ok) { raw = encRaw(i); ok = raw >= 0; }
  encOK[i] = ok;
  if (!ok) return ENC_NO_ANSWER;
  if (!(st & 0x20)) return ENC_NO_MAGNET;
  return raw * 360.0f / 4096.0f;
}

float linDeg(int i, float v) {
  if (!calOk[i]) return v;
  float x = v * CAL_N / 360.0f;
  int k = (int)x;
  float f = x - k;
  return v + (calTab[i][k % CAL_N] * (1 - f) + calTab[i][(k + 1) % CAL_N] * f) / 100.0f;
}

// Cong don goc (chi goi trong task cua cam bien i). Dut quang > 100 ms: goc cu khong con noi duoc, tang gen
void trackTurn(int i, float v) {
  static float last[2];
  static uint32_t lastAt[2] = {0, 0};
  if (v < 0) return;
  float lin = linDeg(i, v);
  uint32_t now = millis();
  if (linReset[i] || !lastAt[i] || now - lastAt[i] > 100) { linReset[i] = false; encGen[i] = encGen[i] + 1; encTurn[i] = lin; }
  else encTurn[i] = encTurn[i] + wrap180(lin - last[i]);
  last[i] = lin; lastAt[i] = now; encTurnAt[i] = now;
}

void calLoad() {
  if (!prefs.begin("enccal", true)) return;                // chua tung luu
  for (int i = 0; i < 2; i++) {
    char key[4] = {'t', (char)('1' + i), 0}, ks[4] = {'s', (char)('1' + i), 0};
    int8_t sg = prefs.getChar(ks, 0);
    if ((sg == 1 || sg == -1) && prefs.getBytes(key, calTab[i], sizeof(calTab[i])) == sizeof(calTab[i])) { calSign[i] = sg; calOk[i] = true; }
  }
  prefs.end();
}

// CAL n SET k v (v = 1/100 do) x 64, roi CAL n SAVE chieu | CAL n CLEAR
void calCmd(char** t, int n) {
  int i = atoi(t[1]) - 1;
  if (i < 0 || i > 1) return;
  if (!strcmp(t[2], "SET") && n > 4) {
    int k = atoi(t[3]), v = atoi(t[4]);
    if (k < 0 || k >= CAL_N || abs(v) > 4500) { Serial.println("ERR,cal,value"); return; }
    calBuf[i][k] = v; calMask[i] |= 1ULL << k;
    Serial.printf("OK,cal,%d,%d\n", i + 1, k);
    return;
  }
  StpLock lock;
  for (int m = 0; m < 2; m++) if (S[m].rate || S[m].cl != CL_IDLE) { Serial.println("ERR,cal,busy"); return; }
  char key[4] = {'t', (char)('1' + i), 0}, ks[4] = {'s', (char)('1' + i), 0};
  if (!strcmp(t[2], "SAVE") && n > 3) {
    int sg = atoi(t[3]);
    if (calMask[i] != ~0ULL || (sg != 1 && sg != -1)) { Serial.println("ERR,cal,incomplete"); return; }
    prefs.begin("enccal", false);
    bool ok = prefs.putBytes(key, calBuf[i], sizeof(calBuf[i])) == sizeof(calBuf[i]) && prefs.putChar(ks, sg) == 1;
    prefs.end();
    if (!ok) { Serial.println("ERR,cal,flash"); return; }
    calOk[i] = false;
    memcpy(calTab[i], calBuf[i], sizeof(calTab[i])); calSign[i] = sg; calOk[i] = true;
    calMask[i] = 0; linReset[i] = true; S[i].refOk = false;
    Serial.printf("OK,calsave,%d\n", i + 1);
  } else if (!strcmp(t[2], "CLEAR")) {
    calOk[i] = false; calMask[i] = 0; linReset[i] = true; S[i].refOk = false;
    prefs.begin("enccal", false); prefs.remove(key); prefs.remove(ks); prefs.end();
    Serial.printf("OK,calclear,%d\n", i + 1);
  }
}

// So do moi nhat, goi tu loop(): khong bao gio cho I2C
float encLatest(int i) {
  uint32_t at = encAt[i];
  return (at && millis() - at < ENC_STALE_MS) ? encVal[i] : ENC_NO_ANSWER;
}

void beginI2C() {
  for (int i = 0; i < 2; i++) {
    BUS[i]->begin(ENC_SDA[i], ENC_SCL[i], (uint32_t)I2C_HZ);
    BUS[i]->setTimeOut(I2C_TIMEOUT_MS);
  }
}

// Quet bus cua cam bien i (chi goi trong task cua cam bien i)
void scanBus(int i) {
  i2cList[i][0] = 0; encInfo[i][0] = 0;
  bool found = false;
  for (uint8_t a = 1; a < 127; a++) {
    BUS[i]->beginTransmission(a);
    uint8_t e = BUS[i]->endTransmission();
    if (e != 0 && e != 2) break;                           // khong phai NACK: bus loi / khong co dien tro keo len, khong quet tiep
    if (e == 0) {
      if (a == AS5600_ADDR) found = true;
      if (strlen(i2cList[i]) < sizeof(i2cList[i]) - 6) {
        char b[8]; snprintf(b, sizeof(b), "0x%02X ", a); strcat(i2cList[i], b);
      }
    }
  }
  encOK[i] = found;
  uint8_t st, agc, m[2];
  int raw = -1;
  if (found && encRead(i, AS5600_STATUS, &st, 1) && encRead(i, AS5600_AGC, &agc, 1)
      && encRead(i, AS5600_MAG, m, 2) && (raw = encRaw(i)) >= 0)
    snprintf(encInfo[i], sizeof(encInfo[i]), "ENC,%d,md=%d,ml=%d,mh=%d,agc=%d,mag=%d,raw=%d", i + 1,
             (st >> 5) & 1, (st >> 4) & 1, (st >> 3) & 1, agc, ((m[0] & 0x0F) << 8) | m[1], raw);
}

void startScan() { scanActive = true; scanAt = millis(); scanReq[0] = scanReq[1] = true; }

// Goi tu loop(): in ket qua khi ca hai task quet xong, hoac het SCAN_WAIT_MS
void pollScan() {
  if (!scanActive) return;
  bool done[2] = {!scanReq[0], !scanReq[1]};
  if (!(done[0] && done[1]) && millis() - scanAt < SCAN_WAIT_MS) return;
  scanActive = false;
  bool ok[2]; const char* list[2];
  for (int i = 0; i < 2; i++) { ok[i] = done[i] && encOK[i]; list[i] = (done[i] && i2cList[i][0]) ? i2cList[i] : "none"; }
  Serial.printf("I2C,enc1=%s,found1=%s,enc2=%s,found2=%s\n", ok[0] ? "0x36" : "none", list[0], ok[1] ? "0x36" : "none", list[1]);
  for (int i = 0; i < 2; i++) if (done[i] && encInfo[i][0]) Serial.println(encInfo[i]);
}

// Do nhieu: doc lien tuc n goc tho (nhanh nhat co the) cua cam bien 1 hoac 2. Lenh va STOP van chay trong luc do.
void captureEnc(int enc, int n) {
  static int16_t buf[2000];
  n = constrain(n, 16, 2000);
  uint32_t t0 = micros();
  for (int i = 0; i < n; i++) {
    int raw = encOK[enc - 1] ? encRaw(enc - 1) : -1;
    if (raw < 0) { Serial.printf("CAPERR,enc%d\n", enc); return; }
    buf[i] = raw;
  }
  uint32_t dt = micros() - t0;
  Serial.printf("CAPBEGIN,%d,%d,%lu\n", enc, n, (unsigned long)dt);
  for (int i = 0; i < n; i += 20) {
    char row[128]; int len = snprintf(row, sizeof(row), "CAP");
    for (int j = i; j < n && j < i + 20; j++) len += snprintf(row + len, sizeof(row) - len, ",%d", buf[j]);
    Serial.println(row);
  }
  Serial.println("CAPEND");
}

void encTask(void* arg) {
  int i = (int)(intptr_t)arg;
  for (;;) {
    if (scanReq[i]) { scanBus(i); scanReq[i] = false; }
    if (capReq == i + 1) { captureEnc(i + 1, capN); capReq = 0; }
    float v = encMeasure(i);
    encVal[i] = v; encAt[i] = millis();
    trackTurn(i, v);
    // ngu tung doan ngan de SCAN / CAP duoc phuc vu ngay
    for (uint32_t t = 0, w = encOK[i] ? ENC_PERIOD_MS : ENC_RETRY_MS; t < w && !scanReq[i] && capReq != i + 1; t += 10) vTaskDelay(pdMS_TO_TICKS(10));
    if (scanReq[i] || capReq == i + 1) vTaskDelay(1);
  }
}

// ===================== LENH =====================
void handle(char* buf) {
  char* t[6]; int n = 0;
  for (char* p = strtok(buf, " ,"); p && n < 6; p = strtok(NULL, " ,")) t[n++] = p;
  if (!n) return;
  if (!strcmp(t[0], "PING")) { Serial.printf("PONG,%d,%d,fw=svtest\n", encOK[0], encOK[1]); }
  else if (!strcmp(t[0], "STAT") && n > 1) { statOn = atoi(t[1]); Serial.printf("OK,stat=%d\n", statOn); }
  else if (!strcmp(t[0], "SCAN")) startScan();
  else if (!strcmp(t[0], "CAP") && n > 2) {
    int enc = atoi(t[1]);
    if (enc < 1 || enc > 2) Serial.println("CAPERR,channel");
    else if (capReq) Serial.println("CAPERR,busy");
    else { capN = atoi(t[2]); capReq = enc; }
  }
  else if (!strcmp(t[0], "STOP")) { { StpLock lock; haltStp(0); haltStp(1); } dcSet(0); }
  else if (!strcmp(t[0], "CAL") && n > 2) calCmd(t, n);
  else if (!strcmp(t[0], "CL") && n > 1) {
    StpLock lock;
    if (!strcmp(t[1], "REF")) S[0].refOk = S[1].refOk = false;
    else if (!strcmp(t[1], "0") || !strcmp(t[1], "1")) clOn = t[1][0] == '1';
    Serial.printf("OK,cl=%d,cal1=%d,cal2=%d\n", clOn, calOk[0], calOk[1]);
  }
  else if (!strcmp(t[0], "LIMSAFE") && n > 1) { limSafety = atoi(t[1]); }
  else if (!strcmp(t[0], "DC") && n > 1) {
    if (!strcmp(t[1], "BRAKE")) dcBrake(); else dcSet(atoi(t[1]));
  }
  else if (!strcmp(t[0], "SV") && n > 1) {
    if (!strcmp(t[1], "OFF")) { svOff(); Serial.println("SVDBG,off"); }
    else if (!strcmp(t[1], "US") && n > 2) svWriteUs(atoi(t[2]));
    else if (!strcmp(t[1], "BB")) svBitBang(n > 2 ? atoi(t[2]) : 1500, 1500);
    else if (!strcmp(t[1], "SEQ")) svSeq();
    else if (!strcmp(t[1], "HOLD") && n > 2) { svHoldMs = atoi(t[2]); Serial.printf("SVDBG,hold=%lu\n", (unsigned long)svHoldMs); }
    else { float a = constrain(atof(t[1]), 0.0f, 180.0f); svWriteUs(SV_MIN_US + (SV_MAX_US - SV_MIN_US) * a / 180.0f); }
  }
  else if (!strcmp(t[0], "ST") && n > 2) {
    int i = atoi(t[1]) - 1; if (i < 0 || i > 1) return;
    StpLock lock;
    const char* c = t[2];
    if      (!strcmp(c, "RUN")  && n > 3) { S[i].homing = false; stpRun(i, atof(t[3])); }
    else if (!strcmp(c, "MOVE") && n > 4) stpMove(i, atol(t[3]), atof(t[4]));
    else if (!strcmp(c, "STOP")) { if (S[i].cl != CL_IDLE && S[i].cl != CL_MOVE) haltStp(i); S[i].cl = CL_IDLE; S[i].tgt = 0; if (S[i].moving) { S[i].moving = false; S[i].running = true; } S[i].homing = false; }
    else if (!strcmp(c, "HALT")) haltStp(i);
    else if (!strcmp(c, "EN")   && n > 3) { digitalWrite(ENA_PIN[i], atoi(t[3]) ? ENA_ON_LEVEL : !ENA_ON_LEVEL); if (!atoi(t[3])) haltStp(i); S[i].refOk = false; }
    else if (!strcmp(c, "ACC")  && n > 3) S[i].accel = max(100.0f, (float)atof(t[3]));
    else if (!strcmp(c, "ZERO")) { S[i].pos = 0; S[i].refOk = false; }
    else if (!strcmp(c, "HOME") && n > 3) { if (pressed(i)) { S[i].pos = 0; S[i].refOk = false; } else { S[i].homing = true; stpRun(i, atof(t[3])); } }
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 2; i++) {
    digitalWrite(PUL_PIN[i], !PUL_ACTIVE); pinMode(PUL_PIN[i], OUTPUT);
    digitalWrite(DIR_PIN[i], !DIR_FWD_LEVEL); pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(ENA_PIN[i], ENA_ON_LEVEL); pinMode(ENA_PIN[i], OUTPUT);
    pinMode(LIM_PIN[i], INPUT);                 // GPIO34/35 chi input, da co pull-down ngoai
  }
  pinMode(PIN_DC_IN1, OUTPUT); pinMode(PIN_DC_IN2, OUTPUT);
  pwmAttach(PIN_DC_ENA, DC_PWM_HZ, 8, CH_DC);
  pwmAttach(PIN_SERVO, 50, 14, CH_SERVO);
  dcSet(0); svOff();

  stpLock = xSemaphoreCreateMutex();
  calLoad();
  beginI2C();
  delay(300);                                            // cho AS5600 on dinh nguon

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  tmr = timerBegin(1000000);
  timerAttachInterrupt(tmr, &onTimer);
  timerAlarm(tmr, 1000000 / TICK_HZ, true, 0);
#else
  tmr = timerBegin(0, 80, true);
  timerAttachInterrupt(tmr, &onTimer, true);
  timerAlarmWrite(tmr, 1000000 / TICK_HZ, true);
  timerAlarmEnable(tmr);
#endif
  xTaskCreatePinnedToCore(motionTask, "motion", 4096, NULL, 2, NULL, 0);
  Serial.println("READY,fw=svtest");                     // chi in khi khoi dong (app coi READY la bo vua reset)
  scanAt = millis();
  xTaskCreatePinnedToCore(encTask, "enc1", 4096, (void*)0, 1, NULL, 0);
  xTaskCreatePinnedToCore(encTask, "enc2", 4096, (void*)1, 1, NULL, 0);
}

void loop() {
  static char line[96]; static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (len) { line[len] = 0; handle(line); len = 0; } }
    else if (len < sizeof(line) - 1) line[len++] = c;
  }
  if (svUs && svHoldMs && millis() - svLastMs > svHoldMs) { svOff(); Serial.println("SVDBG,auto-off"); }
  static uint32_t last = 0;
  for (int i = 0; i < 2; i++) if (S[i].msgPend) { Serial.println(S[i].msg); S[i].msgPend = false; }
  pollScan();
  if (statOn && !capReq && millis() - last >= 50) {
    last = millis();
    float d1 = encLatest(0), d2 = encLatest(1);
    // dang cho kiem tra / bu goc: bao rate = 1 de app biet motor CHUA xong
    uint32_t r[2];
    for (int i = 0; i < 2; i++) { bool busy = S[i].cl != CL_IDLE || S[i].msgPend; r[i] = S[i].rate ? S[i].rate : (busy ? 1 : 0); }
    // STAT,pos1,rate1,pos2,rate2,lim1,lim2,enc1_deg,enc2_deg,dc,servo_us  (enc: -1 = khong tra loi, -2 = khong co nam cham)
    Serial.printf("STAT,%ld,%lu,%ld,%lu,%d,%d,%.2f,%.2f,%d,%lu\n",
                  (long)S[0].pos, (unsigned long)r[0], (long)S[1].pos, (unsigned long)r[1],
                  pressed(0), pressed(1), d1, d2, dcVal, (unsigned long)svUs);
  }
}
