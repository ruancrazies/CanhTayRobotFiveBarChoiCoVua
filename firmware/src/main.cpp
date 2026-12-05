/*
 * ESP32 Hardware Tester  -  3x Stepper (2x TB6600 khop alpha/beta + A4988 truc Z), SG90, 2 limit switch (Z), 2x AS5600 (I2C)
 * AS5600 #1: bus Wire  (SDA = GPIO21, SCL = GPIO22) | AS5600 #2: bus Wire1 (SDA = GPIO16 = RX2, SCL = GPIO17 = TX2)
 * Hai AS5600 co cung dia chi 0x36 nen moi con phai o mot bus rieng. Khong dung Serial2 (trung chan RX2/TX2).
 * Board: ESP32 Dev Module | Arduino-ESP32 core 2.x hoac 3.x | Khong can thu vien ngoai
 * ESP32 CHI dieu khien ngoai vi: nhan lenh, phat xung, bao bo dem xung va goc encoder THO. Moi phep tinh (goc khop, bu goc,
 * hieu chinh encoder, goc servo, toc do truc Z, YOLO, nuoc co) nam tren may tinh (fivebar_app/angle_servo.py, real_arm.py ...).
 * Truc Z (Nema17 + A4988, MS1/MS2/MS3 = 3V3 -> 1/16 buoc) la dong co buoc so 3: "ST 3 ...". Chieu "+" = NANG.
 * Ngoai le duy nhat ve "chi phat xung": Z tu dung khi cham cong tac TREN/DUOI (bao ve co khi, khong cho may tinh 50 ms).
 * Giao thuc: Serial 115200, moi lenh 1 dong ASCII (xem handle()).
 */
#include <Arduino.h>
#include <Wire.h>

// ===================== PIN (theo so do) =====================
#define NM 3                            // so dong co buoc: 0, 1 = TB6600 (khop alpha, beta), 2 = A4988 (truc Z)
#define ZI 2                            // chi so dong co truc Z
#define PIN_SERVO  32
const uint8_t ENC_SDA[2] = {21, 16};    // AS5600 #1: D21, AS5600 #2: RX2
const uint8_t ENC_SCL[2] = {22, 17};    // AS5600 #1: D22, AS5600 #2: TX2
const uint8_t PUL_PIN[NM] = {27, 33, 18};   // TB6600 #1, #2: PUL- | A4988: STEP (D18)
const uint8_t DIR_PIN[NM] = {14, 25, 19};   // TB6600: DIR-        | A4988: DIR  (D19)
const uint8_t ENA_PIN[NM] = {13, 26, 4};    // TB6600: ENA-        | A4988: EN   (D4)
const uint8_t LIM_PIN[2] = {35, 34};   // cong tac hanh trinh truc Z: [0] = TREN (D35), [1] = DUOI (D34) (NC -> 3V3, pull-down 10k)

// ===================== MUC LOGIC (doi neu can) =====================
// TB6600 noi common-anode (ENA+/DIR+/PUL+ = 3V3) => tin hieu tich cuc o muc LOW
// A4988: STEP tich cuc HIGH, EN tich cuc LOW (LOW = driver bat). RST noi SLP (ngoai mach) nen driver luon thuc.
const uint8_t PUL_ACTIVE[NM] = {LOW, LOW, HIGH};
const uint8_t ENA_ON_LEVEL[NM] = {HIGH, HIGH, LOW};   // TB6600: opto TAT (HIGH) = driver duoc enable | A4988: EN = LOW
uint8_t dirFwd[NM] = {LOW, LOW, HIGH};                // muc DIR ung voi chieu "+"; Z: "+" = NANG. Doi luc chay: ST 3 FWD 0/1
#define LIM_PRESSED    LOW     // NC + pull-down: nha = HIGH, nhan/dut day = LOW

#define TICK_HZ   20000        // ISR tao xung step
#define MAX_SPS   8000         // toc do toi da (steps/s)
#define VMIN_SPS  20.0f        // toc do luc bat dau / luc dung (steps/s). Cao qua = giat khi khoi dong (truoc day 150)
#define DIR_SETUP_US 50        // cho sau khi doi DIR, truoc xung dau tien (opto DIR cua TB6600 cham; A4988 chi can 200 ns)

// Bao ve truc Z (motionTask doc cong tac moi 2 ms)
#define Z_STABLE_TICKS 2       // cong tac doc CHAM 2 lan lien tiep (4 ms) moi tinh la cham (chong nhieu)
#define Z_ARM_TICKS    10      // cong tac phai NHA >= 20 ms thi lan cham sau moi la "cham moi" (chong doi tiep diem khi roi cong tac)
#define Z_LEAVE_STEPS  1600    // da chay chung nay xung ma cong tac phia SAU van cham => DIR nguoc chieu: dung (ZSTOP,leave)

#define SV_ABS_MIN 500         // gioi han cung cho lenh SV US
#define SV_ABS_MAX 2500
#define SV_HOLD_DEFAULT_MS 0   // 0 = giu mai; dat SV HOLD 3000 de tu tat xung sau 3s (chong nong)

// ===================== PWM compat core 2.x / 3.x =====================
// Kenh LEDC chon tuong minh: ESP32 gop kenh (0,1) vao chung 1 timer, (2,3) timer khac... Chi con servo (50Hz, 14bit) o kenh 2.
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
  volatile bool corr = false;       // lenh CORR: phat xung nhung khong dem vao pos
  float corrAcc = 300;
} S[NM];

SemaphoreHandle_t stpLock;          // motionTask (core 0) va lenh tu loop() (core 1) khong duoc dong vao motor cung luc
struct StpLock { StpLock() { xSemaphoreTake(stpLock, portMAX_DELAY); } ~StpLock() { xSemaphoreGive(stpLock); } };

bool statOn = true;   // STAT 0 / STAT 1: tat/bat in STAT
bool limSafety = true; // chi cho 2 dong co khop (cong tac i -> dong co i, kieu firmware test cu); may tinh gui LIMSAFE 0
uint32_t svUs = 0;

// Truc Z: trang thai cong tac (chi motionTask ghi)
uint8_t zPress[2] = {0, 0}, zRel[2] = {255, 255};
bool zArmed[2] = {false, false};
int32_t zFrom = 0;                  // vi tri Z luc bat dau chay tu dung yen
const char* volatile zStopWhy = nullptr;   // motionTask dat, loop() in "ZSTOP,<why>,<pos>"

hw_timer_t* tmr = nullptr;

void IRAM_ATTR onTimer() {
  for (int i = 0; i < NM; i++) {
    Stp &s = S[i];
    // Sau 1 xung: ha xung o tick nay, nhung van cong don toc do (bo qua thi chay cham hon lenh).
    // MAX_SPS < TICK_HZ / 2 nen tick nay khong bao gio can phat xung moi.
    bool low = s.pulse;
    if (low) { digitalWrite(PUL_PIN[i], !PUL_ACTIVE[i]); s.pulse = false; }
    uint32_t r = s.rate;
    if (!r) continue;
    if (s.moving && s.remaining <= 0) { s.rate = 0; s.moving = false; continue; }
    s.acc += r;
    if (low) continue;
    if (s.acc >= TICK_HZ) {
      s.acc -= TICK_HZ;
      digitalWrite(PUL_PIN[i], PUL_ACTIVE[i]);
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
  digitalWrite(DIR_PIN[i], d > 0 ? dirFwd[i] : !dirFwd[i]);
  delayMicroseconds(DIR_SETUP_US);
}

void haltStp(int i) {
  Stp &s = S[i];
  s.rate = 0; s.running = false; s.moving = false; s.homing = false;
  s.cur = 0; s.tgt = 0;
  s.corr = false;
}

// Z: khong cho chay ve phia cong tac dang cham (TREN khi nang, DUOI khi ha). Khop: LIMSAFE kieu cu.
bool limBlocked(int i, int8_t d) {
  if (i == ZI) return (d > 0 && pressed(0)) || (d < 0 && pressed(1));
  Stp &s = S[i];
  return limSafety && !s.homing && pressed(i) && s.hitDir != 0 && s.hitDir == d;
}

void limErr(int i) { Serial.println(i == ZI ? "ERR,zlimit" : "ERR,limit"); }

void stpRun(int i, float speed) {
  Stp &s = S[i];
  if (speed == 0) { s.tgt = 0; return; }              // dung co giam toc
  int8_t d = speed > 0 ? 1 : -1;
  if (limBlocked(i, d)) { limErr(i); s.homing = false; return; }
  if (s.rate > 0 && d != s.dir) haltStp(i);
  setDir(i, d);
  s.tgt = min(fabsf(speed), (float)MAX_SPS);
  s.corr = false;
  s.moving = false;
  if (!s.running || s.rate == 0) {
    s.cur = min(s.vmin, s.tgt); s.rate = (uint32_t)s.cur;
    if (i == ZI) zFrom = s.pos;
  }
  s.running = true;
}

void startPulses(int i, long steps, float speed) {
  Stp &s = S[i];
  setDir(i, steps > 0 ? 1 : -1);
  s.tgt = constrain(fabsf(speed), 1.0f, (float)MAX_SPS);
  s.remaining = labs(steps);
  s.cur = min(s.vmin, s.tgt);
  if (i == ZI) zFrom = s.pos;
  s.moving = true;
  s.rate = (uint32_t)s.cur;
}

void stpMove(int i, long steps, float speed) {
  if (steps == 0) return;
  int8_t d = steps > 0 ? 1 : -1;
  if (limBlocked(i, d)) { limErr(i); return; }
  haltStp(i);
  startPulses(i, steps, speed);
}

// Phat xung ma khong doi bo dem (may tinh da tinh so xung, toc do, gia toc)
void stpCorr(int i, long steps, float speed, float acc) {
  Stp &s = S[i];
  if (steps == 0) return;
  if (limBlocked(i, steps > 0 ? 1 : -1)) { limErr(i); return; }
  haltStp(i);
  s.corr = true; s.corrAcc = max(100.0f, acc);
  startPulses(i, steps, speed);
}

// Bao ve truc Z, goi trong motionTask (da giu StpLock). Dung ngay (khong giam toc) khi:
//  top / bottom: cham cong tac o phia dang chay (TREN khi nang, DUOI khi ha);
//  cham moi mot cong tac khong o phia dang chay (DIR dao chieu so voi phan mem): bao ten cong tac do;
//  leave: da chay Z_LEAVE_STEPS xung ma cong tac phia sau van cham (dang ep vao cong tac do: DIR dao chieu).
void zGuard() {
  Stp &s = S[ZI];
  bool st[2], fresh[2];
  for (int k = 0; k < 2; k++) {
    if (pressed(k)) {
      if (zPress[k] == 0) zArmed[k] = zRel[k] >= Z_ARM_TICKS;
      if (zPress[k] < 255) zPress[k]++;
      zRel[k] = 0;
    } else {
      if (zRel[k] < 255) zRel[k]++;
      zPress[k] = 0;
    }
    st[k] = zPress[k] >= Z_STABLE_TICKS;
    fresh[k] = zPress[k] == Z_STABLE_TICKS && zArmed[k];
  }
  if (!(s.rate > 0 || s.running || s.moving)) return;
  const char* why = nullptr;
  if (s.dir > 0 && st[0]) why = "top";
  else if (s.dir < 0 && st[1]) why = "bottom";
  else if (fresh[0]) why = "top";
  else if (fresh[1]) why = "bottom";
  else if ((s.dir > 0 ? st[1] : st[0]) && labs(s.pos - zFrom) > Z_LEAVE_STEPS) why = "leave";
  if (!why) return;
  bool homed = s.homing && why[0] == 't' && s.dir > 0;
  haltStp(ZI);
  if (homed) s.pos = 0;                                    // ST 3 HOME: dinh TREN = 0
  zStopWhy = why;
}

void motionTask(void*) {
  const float dt = 0.002f;
  for (;;) {
    for (int i = 0; i < NM; i++) {
      StpLock lock;
      Stp &s = S[i];
      if (i == ZI) zGuard();
      else {
        bool pr = pressed(i);
        if (!pr) s.hitDir = 0;
        if (pr && s.homing) { haltStp(i); s.pos = 0; }                       // homing xong
        else if (pr && limSafety && s.rate > 0 && s.hitDir == 0) { s.hitDir = s.dir; haltStp(i); }
      }

      if (!(s.running || s.moving)) { s.cur = 0; s.rate = 0; continue; }
      float accel = s.corr ? s.corrAcc : s.accel;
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

// ===================== SERVO =====================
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
  if (!strcmp(t[0], "PING")) { Serial.printf("PONG,%d,%d,fw=svtest,pc=1,z=step\n", encOK[0], encOK[1]); }
  else if (!strcmp(t[0], "STAT") && n > 1) { statOn = atoi(t[1]); Serial.printf("OK,stat=%d\n", statOn); }
  else if (!strcmp(t[0], "SCAN")) startScan();
  else if (!strcmp(t[0], "CAP") && n > 2) {
    int enc = atoi(t[1]);
    if (enc < 1 || enc > 2) Serial.println("CAPERR,channel");
    else if (capReq) Serial.println("CAPERR,busy");
    else { capN = atoi(t[2]); capReq = enc; }
  }
  else if (!strcmp(t[0], "STOP")) { StpLock lock; for (int i = 0; i < NM; i++) haltStp(i); }
  else if (!strcmp(t[0], "LIMSAFE") && n > 1) { limSafety = atoi(t[1]); }
  else if (!strcmp(t[0], "DC")) { StpLock lock; haltStp(ZI); Serial.println("ERR,nodc"); }   // L298 da bo: Z la "ST 3 ..."
  else if (!strcmp(t[0], "SV") && n > 1) {
    if (!strcmp(t[1], "OFF")) { svOff(); Serial.println("SVDBG,off"); }
    else if (!strcmp(t[1], "US") && n > 2) svWriteUs(atoi(t[2]));
    else if (!strcmp(t[1], "BB")) svBitBang(n > 2 ? atoi(t[2]) : 1500, 1500);
    else if (!strcmp(t[1], "SEQ")) svSeq();
    else if (!strcmp(t[1], "HOLD") && n > 2) { svHoldMs = atoi(t[2]); Serial.printf("SVDBG,hold=%lu\n", (unsigned long)svHoldMs); }
  }
  else if (!strcmp(t[0], "ST") && n > 2) {
    // ST 1 / ST 2: khop alpha / beta (TB6600) | ST 3: truc Z (A4988), "+" = NANG, tu dung o cong tac TREN / DUOI
    int i = atoi(t[1]) - 1; if (i < 0 || i >= NM) return;
    StpLock lock;
    const char* c = t[2];
    if      (!strcmp(c, "RUN")  && n > 3) { S[i].homing = false; stpRun(i, atof(t[3])); }
    else if (!strcmp(c, "MOVE") && n > 4) stpMove(i, atol(t[3]), atof(t[4]));
    else if (!strcmp(c, "CORR") && n > 5) stpCorr(i, atol(t[3]), atof(t[4]), atof(t[5]));
    else if (!strcmp(c, "POS")  && n > 3) { if (S[i].rate == 0) S[i].pos = atol(t[3]); else Serial.println("ERR,busy"); }
    else if (!strcmp(c, "STOP")) { S[i].tgt = 0; if (S[i].moving) { S[i].moving = false; S[i].running = true; } S[i].homing = false; }
    else if (!strcmp(c, "HALT")) haltStp(i);
    else if (!strcmp(c, "EN")   && n > 3) { digitalWrite(ENA_PIN[i], atoi(t[3]) ? ENA_ON_LEVEL[i] : !ENA_ON_LEVEL[i]); if (!atoi(t[3])) haltStp(i); }
    else if (!strcmp(c, "ACC")  && n > 3) S[i].accel = max(100.0f, (float)atof(t[3]));
    else if (!strcmp(c, "ZERO")) S[i].pos = 0;
    else if (!strcmp(c, "FWD")  && n > 3) {                // muc DIR cua chieu "+" (Z: chieu NANG); may tinh gui tu settings.yaml
      if (S[i].rate == 0 && !S[i].running && !S[i].moving) { dirFwd[i] = atoi(t[3]) ? HIGH : LOW; digitalWrite(DIR_PIN[i], S[i].dir > 0 ? dirFwd[i] : !dirFwd[i]); }
      else Serial.println("ERR,busy");
    }
    else if (!strcmp(c, "HOME") && n > 3) {
      if (i == ZI) {                                       // Z: nang toi cong tac TREN, dat vi tri 0
        if (pressed(0)) S[i].pos = 0; else { stpRun(i, fabsf(atof(t[3]))); S[i].homing = S[i].running; }
      }
      else if (pressed(i)) S[i].pos = 0; else { S[i].homing = true; stpRun(i, atof(t[3])); }
    }
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NM; i++) {
    digitalWrite(PUL_PIN[i], !PUL_ACTIVE[i]); pinMode(PUL_PIN[i], OUTPUT);
    digitalWrite(DIR_PIN[i], !dirFwd[i]); pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(ENA_PIN[i], ENA_ON_LEVEL[i]); pinMode(ENA_PIN[i], OUTPUT);   // ca 3 driver bat (giu vi tri, Z khong tu roi)
  }
  for (int k = 0; k < 2; k++) pinMode(LIM_PIN[k], INPUT);   // GPIO34/35 chi input, da co pull-down ngoai
  pwmAttach(PIN_SERVO, 50, 14, CH_SERVO);
  svOff();

  stpLock = xSemaphoreCreateMutex();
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
  Serial.println("READY,fw=svtest,pc=1,z=step");              // chi in khi khoi dong (app coi READY la bo vua reset)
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
  const char* why = zStopWhy;
  if (why) { zStopWhy = nullptr; Serial.printf("ZSTOP,%s,%ld\n", why, (long)S[ZI].pos); }
  static uint32_t last = 0;
  pollScan();
  if (statOn && !capReq && millis() - last >= 50) {
    last = millis();
    float d1 = encLatest(0), d2 = encLatest(1);
    long zr = S[ZI].rate ? (long)S[ZI].rate * S[ZI].dir : 0;
    // STAT,pos1,rate1,pos2,rate2,lim1,lim2,enc1_deg,enc2_deg,zrate,servo_us,zpos
    // (enc: -1 = khong tra loi, -2 = khong co nam cham; zrate: xung/s co dau, + = dang NANG; zpos: bo dem xung truc Z)
    Serial.printf("STAT,%ld,%lu,%ld,%lu,%d,%d,%.2f,%.2f,%ld,%lu,%ld\n",
                  (long)S[0].pos, (unsigned long)S[0].rate, (long)S[1].pos, (unsigned long)S[1].rate,
                  pressed(0), pressed(1), d1, d2, zr, (unsigned long)svUs, (long)S[ZI].pos);
  }
}
