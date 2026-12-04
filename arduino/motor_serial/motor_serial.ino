/*
 * motor_serial.ino - Raspberry Pi의 시리얼 명령으로 바퀴 2개 제어 (L9110S 모터 드라이버, cv_lab · linecar 공용)
 *   + 온습도 센서(DHT11 / DHT22)로 모터 온도를 재서 기준을 넘으면 감속, 상태를 시리얼 · LCD로 출력
 *
 * 추가 배선
 *   DHT    VCC → 5V,  GND → GND,  DATA → D2   (인터럽트를 쓰므로 D2. 라이브러리 설치는 필요 없음)
 *   배터리  (+) ─ R1 ─┬─ R2 ─ GND,  ┬ → A0     (선택. 저항 없이 직접 연결하면 보드가 망가짐)
 *   LCD    시리얼 16x2 (SerLCD 방식)  VCC → 5V,  GND → GND,  LCD의 RX → D4,  LCD의 TX는 연결 안 함
 *          D1(TX)에 연결하지 말 것: D1은 Pi와 통신하는 USB 시리얼과 같은 선이라 글자가 섞이고 속도도 하나뿐
 */

// ================= 기능 켜기 / 끄기 =================
// 끄려면 그 줄 앞에 // 를 붙여 주석 처리
#define USE_TEMP_SLOWDOWN    // [추가 1] 온도가 TEMP_LIMIT_C를 넘으면 감속
#define USE_STATUS_PRINT     // [추가 1] 온도 · 습도 · 속도 · 배터리를 시리얼로 출력
// #define USE_BATTERY       // [추가 1] 배터리 잔량 측정 (분압 회로를 A0에 연결한 뒤 켜기)
#define USE_LCD              // [추가 1] 시리얼 16x2 LCD에 온도 · 습도 · 속도 · 배터리 표시

#ifdef USE_LCD
#include <SoftwareSerial.h>    // 아두이노 기본 포함 (설치 필요 없음)
#endif

// ================= 설정 (온도 · 배터리) =================
const unsigned long TEMP_INTERVAL_MS = 100;    // 온도를 확인하는 간격 (100 = 0.1초)
const unsigned long PRINT_INTERVAL_MS = 500;   // 시리얼 모니터에 출력하는 간격
const float TEMP_LIMIT_C = 40.0;               // 기준 온도: 이보다 높으면 감속 (DHT11은 50도까지만 측정)
const float TEMP_HYST_C = 2.0;                 // 기준보다 이만큼 식어야 원래 속도로 (감속 · 해제 반복 방지)
const float HOT_SPEED_SCALE = 0.6;             // 과열 시 속도 배율 (0.6 = 60%)

const int DHT_PIN = 2;
const int DHT_TYPE = 11;                       // 11 = DHT11, 22 = DHT22
// 센서가 새 값을 만드는 데 걸리는 최소 시간. 이보다 자주 읽으면 응답하지 않으므로 줄이지 말 것
const unsigned long DHT_MIN_INTERVAL_MS = (DHT_TYPE == 22) ? 2000 : 1000;
const unsigned long DHT_LOST_MS = 5000;        // 이 시간 동안 못 읽으면 TEMP=ERR

const int BATTERY_PIN = A0;                    // 분압 회로를 연결한 핀 (USE_BATTERY를 켰을 때만 사용)
const float BATTERY_R1 = 20000.0;              // 배터리 (+) 쪽 저항 (옴)
const float BATTERY_R2 = 10000.0;              // GND 쪽 저항 (옴)
const float BATTERY_FULL_V = 8.4;              // 100% 전압 (예: 리튬이온 2개 직렬 8.4)
const float BATTERY_EMPTY_V = 6.4;             // 0% 전압

const unsigned long LCD_INTERVAL_MS = 500;     // LCD 화면을 새로 그리는 간격
const int LCD_TX_PIN = 4;                      // LCD의 RX에 연결하는 핀
const int LCD_UNUSED_RX_PIN = 12;              // SoftwareSerial에 넣어야 하는 받기 핀 (실제로는 안 씀)
const long LCD_BAUD = 9600;                    // LCD 통신 속도 (SerLCD 기본 9600)
const unsigned long LCD_START_MS = 1000;       // 켜진 뒤 LCD 첫 화면(로고)이 지나갈 때까지 기다리는 시간
const uint8_t LCD_BYTES_PER_GAP = 4;           // Pi 명령 한 줄을 받을 때마다 LCD로 보낼 글자 수 (약 4ms)
const unsigned long LCD_QUIET_MS = 100;        // 이 시간 동안 Pi가 아무것도 안 보내면 쉬지 않고 보냄

const int L_IA = 3,  L_IB = 11;   // 왼쪽 바퀴  (L9110S A-IA, A-IB)
const int R_IA = 9,  R_IB = 10;   // 오른쪽 바퀴 (L9110S B-IA, B-IB)

const unsigned long TIMEOUT_MS = 500;   // 명령이 끊기면 정지할 시간
const int MIN_PWM = 125;                // 이보다 작으면 모터가 돌지 않음

const int LEFT_BOOST = 0;
const int RIGHT_BOOST = 10;             // 전진 시 오른쪽 모터 보정 (10부터 시작해 튜닝)

const int LEFT_DIR = 1;
const int RIGHT_DIR = 1;

char buf[32];
int len = 0;
unsigned long lastCmd = 0;
unsigned long lastRx = 0;              // Pi에서 마지막으로 글자를 받은 시각
uint8_t lcdQuota = 0;                  // 명령 한 줄을 받은 뒤 LCD로 보내도 되는 글자 수
uint8_t dhtStep = 0;                   // DHT 읽기 단계: 0 대기, 1 시작 신호, 2 응답 받는 중
bool stopped = true;

int outLeft = 0, outRight = 0;         // 감속까지 반영한 현재 명령 (-255 ~ 255)
bool overheated = false;               // true면 감속 중
float tempC = 0, humidity = 0;
bool dhtEverRead = false;
unsigned long lastDhtOk = 0;

// DHT 신호: 하강 에지 사이의 시간(us)을 인터럽트로 기록
volatile uint8_t dhtGap[44];
volatile uint8_t dhtEdges = 0;
volatile unsigned long dhtLastEdge = 0;

void setMotor(int ia, int ib, int speed, int boost) {
  speed = constrain(speed, -255, 255);
  int pwm = abs(speed);

  // 전진(speed > 0)일 때만 boost 적용, 후진은 기존 MIN_PWM 유지
  int appliedBoost = (speed > 0) ? boost : 0;
  if (pwm > 0) {
    pwm = map(pwm, 1, 255, constrain(MIN_PWM + appliedBoost, 0, 255), 255);
  }

  if (speed > 0) {          // 전진
    analogWrite(ia, pwm);
    digitalWrite(ib, LOW);
  } else if (speed < 0) {   // 후진
    digitalWrite(ia, LOW);
    analogWrite(ib, pwm);
  } else {                  // 정지
    digitalWrite(ia, LOW);
    digitalWrite(ib, LOW);
  }
}

void drive(int left, int right) {
  if (overheated) {                    // 좌우 비율(조향)은 그대로 두고 속도만 줄임
    left = (int)(left * HOT_SPEED_SCALE);
    right = (int)(right * HOT_SPEED_SCALE);
  }
  outLeft = left;
  outRight = right;
  setMotor(L_IA, L_IB, left * LEFT_DIR, LEFT_BOOST);
  setMotor(R_IA, R_IB, right * RIGHT_DIR, RIGHT_BOOST);
  stopped = (left == 0 && right == 0);
}

// 모터 테스트용: 변환 없이 PWM 값 그대로 두 바퀴 전진
void rawForward(int pwm) {
  pwm = constrain(pwm, 0, 255);
  digitalWrite(L_IB, LOW);  analogWrite(L_IA, pwm);
  digitalWrite(R_IB, LOW);  analogWrite(R_IA, pwm);
  outLeft = outRight = pwm;
  stopped = (pwm == 0);
}

// ---------------------------------------------------------------------
// DHT 읽기: 기다리지 않고(delay 없이) 조금씩 진행.
// 인터럽트를 막지 않으므로 읽는 중에도 Pi의 모터 명령을 놓치지 않음
// ---------------------------------------------------------------------
void dhtEdge() {
  unsigned long now = micros();
  unsigned long gap = now - dhtLastEdge;
  dhtLastEdge = now;
  if (dhtEdges < sizeof(dhtGap)) dhtGap[dhtEdges++] = (gap > 255) ? 255 : gap;
}

// 마지막 40개 간격 = 데이터 40비트 (짧으면 0: 약 77us, 길면 1: 약 120us)
bool decodeDht() {
  uint8_t n = dhtEdges;
  if (n < 40) return false;
  uint8_t d[5] = {0, 0, 0, 0, 0};
  for (uint8_t i = 0; i < 40; i++) {
    d[i / 8] = (d[i / 8] << 1) | (dhtGap[n - 40 + i] > 100 ? 1 : 0);
  }
  if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;   // 체크섬
  if (d[0] == 0 && d[1] == 0) return false;                         // 잡음만 들어온 경우

  if (DHT_TYPE == 22) {
    humidity = (d[0] * 256 + d[1]) * 0.1;
    tempC = ((d[2] & 0x7F) * 256 + d[3]) * 0.1;
    if (d[2] & 0x80) tempC = -tempC;
  } else {
    humidity = d[0] + d[1] * 0.1;
    tempC = d[2] + (d[3] & 0x7F) * 0.1;
    if (d[3] & 0x80) tempC = -tempC;
  }
  return true;
}

void updateDht() {
  static unsigned long since = 0;
  unsigned long now = millis();

  if (dhtStep == 0 && now - since >= max(TEMP_INTERVAL_MS, DHT_MIN_INTERVAL_MS)) {
    pinMode(DHT_PIN, OUTPUT);
    digitalWrite(DHT_PIN, LOW);
    since = now;
    dhtStep = 1;
  } else if (dhtStep == 1 && now - since >= 20) {
    dhtEdges = 0;
    pinMode(DHT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(DHT_PIN), dhtEdge, FALLING);
    dhtStep = 2;
  } else if (dhtStep == 2 && now - since >= 35) {
    detachInterrupt(digitalPinToInterrupt(DHT_PIN));
    if (decodeDht()) {
      dhtEverRead = true;
      lastDhtOk = now;
    }
    dhtStep = 0;
  }
}

bool tempValid() {
  return dhtEverRead && millis() - lastDhtOk < DHT_LOST_MS;
}

// ---------------------------------------------------------------------
// [추가 1] 모터 온도 확인 → 기준 초과 시 감속 (실제 감속은 drive에서)
//   센서를 못 읽는 동안에는 마지막 상태(정상 / 감속)를 유지
// ---------------------------------------------------------------------
void checkMotorTemp() {
  static unsigned long last = 0;
  if (millis() - last < TEMP_INTERVAL_MS) return;
  last = millis();
  if (!tempValid()) return;

  if (!overheated && tempC > TEMP_LIMIT_C) {
    overheated = true;
  } else if (overheated && tempC <= TEMP_LIMIT_C - TEMP_HYST_C) {
    overheated = false;
  }
}

// SPEED는 실제 주행 속도가 아니라 모터에 준 명령의 크기 (엔코더가 없음)
int speedPercent() {
  return (int)((abs(outLeft) + abs(outRight)) * 100L / 510);
}

float batteryVolts() {
  return analogRead(BATTERY_PIN) * 5.0 / 1023.0 * (BATTERY_R1 + BATTERY_R2) / BATTERY_R2;
}

int batteryPercent(float v) {
  float pct = (v - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100;
  return (int)constrain(pct, 0, 100);
}

// 예: TEMP=36.0C HUM=45% SPEED=35% BATT=7.42V(51%) STATE=NORMAL
void printStatus() {
  static unsigned long last = 0;
  if (millis() - last < PRINT_INTERVAL_MS) return;
  last = millis();

  Serial.print(F("TEMP="));
  if (tempValid()) {
    Serial.print(tempC, 1);
    Serial.print(F("C HUM="));
    Serial.print(humidity, 0);
    Serial.print('%');
  } else {
    Serial.print(F("ERR HUM=ERR"));
  }
  Serial.print(F(" SPEED="));
  Serial.print(speedPercent());
  Serial.print(F("% BATT="));
#ifdef USE_BATTERY
  {
    float v = batteryVolts();
    Serial.print(v, 2);
    Serial.print(F("V("));
    Serial.print(batteryPercent(v));
    Serial.print(F("%)"));
  }
#else
  Serial.print(F("N/A"));
#endif
  Serial.print(F(" STATE="));
  Serial.println(overheated ? F("SLOW") : F("NORMAL"));
}

// ---------------------------------------------------------------------
// [추가 1] 시리얼 16x2 LCD (SerLCD 방식: 0xFE 다음 바이트가 LCD 명령, 0x80 + 위치 = 커서 이동)
//   화면  T36.0C H45% OK      ← 온도 · 습도 · 상태 (과열 감속 중이면 SLOW)
//         SPD 35% BAT 78%     ← 속도(명령 크기) · 배터리 (측정을 끄면 BAT N/A)
//
//   SoftwareSerial은 한 글자(9600에서 약 1ms)를 보내는 동안 인터럽트를 막는다.
//   그 사이에 Pi의 모터 명령이 들어오면 글자를 잃으므로,
//   명령 한 줄을 다 받은 직후(다음 명령까지 비는 시간)에 LCD_BYTES_PER_GAP 글자씩만 보낸다.
// ---------------------------------------------------------------------
#ifdef USE_LCD
SoftwareSerial lcdSerial(LCD_UNUSED_RX_PIN, LCD_TX_PIN);
uint8_t lcdQueue[18];                  // 보낼 줄: 0xFE, 커서 위치, 글자 16개
uint8_t lcdQueueLen = 0, lcdQueuePos = 0;

void lcdBegin() {
  lcdSerial.begin(LCD_BAUD);
  lcdSerial.stopListening();           // 받기는 안 함 (받기 핀 인터럽트 끄기)
}

// 한 줄을 보낼 차례로 넣기
void lcdQueueLine(uint8_t row, const char *text) {
  lcdQueue[0] = 0xFE;
  lcdQueue[1] = 0x80 | (row ? 0x40 : 0x00);
  for (uint8_t i = 0; i < 16; i++) lcdQueue[2 + i] = *text ? *text++ : ' ';
  lcdQueueLen = sizeof(lcdQueue);
  lcdQueuePos = 0;
}

// 보내도 안전할 때 한 글자씩
void lcdPump() {
  if (lcdQueuePos >= lcdQueueLen) return;
  bool quiet = millis() - lastRx > LCD_QUIET_MS;         // Pi 없이 PC로 시험하는 중
  if (len > 0 || Serial.available() > 0) return;         // 명령이 들어오는 중
  if (dhtStep == 2) return;                              // DHT 응답을 받는 중 (신호를 놓치지 않게)
  bool gap = lcdQuota > 0 && millis() - lastRx < 10;     // 명령 한 줄을 받은 직후 10ms 안
  if (!quiet && !gap) return;
  lcdSerial.write(lcdQueue[lcdQueuePos++]);
  if (lcdQuota > 0) lcdQuota--;
}

// 한 줄씩 번갈아 새로 그림
void updateLcd() {
  static unsigned long last = 0;
  static uint8_t row = 0;
  lcdPump();
  if (lcdQueuePos < lcdQueueLen) return;                 // 아직 보내는 중
  if (millis() < LCD_START_MS || millis() - last < LCD_INTERVAL_MS / 2) return;
  last = millis();

  char line[24];
  if (row == 0) {
    if (tempValid()) {
      char t[8];
      dtostrf(tempC, 1, 1, t);
      snprintf(line, sizeof(line), "T%sC H%d%%", t, (int)(humidity + 0.5));
    } else {
      snprintf(line, sizeof(line), "TEMP ERR");
    }
    // 상태는 오른쪽 끝(13번째 칸부터)에
    int n = strlen(line);
    while (n < 12) line[n++] = ' ';
    snprintf(line + 12, sizeof(line) - 12, "%s", overheated ? "SLOW" : "OK");
  } else {
#ifdef USE_BATTERY
    snprintf(line, sizeof(line), "SPD%3d%% BAT%3d%%", speedPercent(), batteryPercent(batteryVolts()));
#else
    snprintf(line, sizeof(line), "SPD%3d%% BAT N/A", speedPercent());
#endif
  }
  line[16] = '\0';
  lcdQueueLine(row, line);
  row ^= 1;
}
#endif

void handleLine(char *line) {
  int left, right, pwm;
  if (sscanf(line, "M,%d,%d", &left, &right) == 2) {
    drive(left, right);
    lastCmd = millis();
  } else if (sscanf(line, "P,%d", &pwm) == 1) {
    rawForward(pwm);
    lastCmd = millis();                 // 0.5초 뒤 자동 정지
    Serial.print("raw PWM ");
    Serial.println(pwm);
  } else if (strcmp(line, "PING") == 0) {
    Serial.println("PONG");
  }
}

void setup() {
  int pins[] = {L_IA, L_IB, R_IA, R_IB};
  for (int i = 0; i < 4; i++) pinMode(pins[i], OUTPUT);
  drive(0, 0);
  Serial.begin(115200);
#ifdef USE_LCD
  lcdBegin();
#endif
  Serial.println("READY");
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    lastRx = millis();
    if (c == '\n') {
      buf[len] = '\0';
      handleLine(buf);
      len = 0;
      lcdQuota = LCD_BYTES_PER_GAP;    // 다음 명령까지 비는 시간에 LCD로 조금 보냄
    } else if (c != '\r' && len < (int)sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }

  if (!stopped && millis() - lastCmd > TIMEOUT_MS) {
    drive(0, 0);   // 명령이 끊김 → 자동 정지
  }

#if defined(USE_TEMP_SLOWDOWN) || defined(USE_STATUS_PRINT) || defined(USE_LCD)
  updateDht();         // 감속이나 출력 중 하나라도 켜져 있으면 센서를 읽음
#endif
#ifdef USE_TEMP_SLOWDOWN
  checkMotorTemp();
#endif
#ifdef USE_STATUS_PRINT
  printStatus();
#endif
#ifdef USE_LCD
  updateLcd();
#endif
}
