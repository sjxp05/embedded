/*
 * motor_serial.ino - Raspberry Pi의 시리얼 명령으로 바퀴 2개 제어 (L9110S 모터 드라이버, cv_lab · linecar 공용)
 *   + 온습도 센서(DHT11)로 모터 온도를 측정하여 기준을 넘으면 감속, 상태를 LCD로 출력
 *
 * 추가 배선
 *   DHT    VCC → 5V,  GND → GND,  DATA → D2   (인터럽트를 사용하므로 D2)
 *   배터리  (+) ─ R1 ─┬─ R2 ─ GND,  ┬ → A0
 *   LCD    시리얼 16x2 (SerLCD 방식, 9600 = LCD 기본값)  VCC → 5V,  GND → GND,  LCD의 RX → D1(TX),  LCD의 TX는 연결 안 함
 *          D1은 Pi와 통신하는 USB 시리얼과 같은 선이므로 아두이노가 보내는 글자를 LCD와 Pi가 함께 받음
 */

// ================= 기능 켜기 / 끄기 =================
// 끄려면 그 줄 앞에 // 를 붙여 주석 처리
#define USE_TEMP_SLOWDOWN    // [추가 1] 온도가 TEMP_LIMIT_C를 넘으면 감속
// #define USE_BATTERY       // [추가 1] 배터리 잔량 측정 (A0에 분압 회로 연결 시 사용 가능)
#define USE_LCD              // [추가 1] 시리얼 16x2 LCD에 온도, 습도, 속도, 배터리 표시

// ================= 설정 (온도, 배터리) =================
const unsigned long TEMP_INTERVAL_MS = 100;    // 온도를 확인하는 간격 (100 = 0.1초)
const unsigned long PRINT_INTERVAL_MS = 500;   // 시리얼 모니터에 출력하는 간격
const float TEMP_LIMIT_C = 40.0;               // 기준 온도. 이보다 높으면 감속 (DHT11은 50도까지만 측정 가능)
const float TEMP_HYST_C = 2.0;                 // 기준보다 이만큼 온도가 내려가야 원래 속도로 복귀 (감속 · 해제 반복 방지)
const float HOT_SPEED_SCALE = 0.4;             // 과열 시 속도 배율 (0.4 = 40%)

const int DHT_PIN = 2;
const int DHT_TYPE = 11;
const unsigned long DHT_MIN_INTERVAL_MS = (DHT_TYPE == 22) ? 2000 : 1000; // 센서가 값을 새로 읽는 데 필요한 최소 시간
const unsigned long DHT_LOST_MS = 5000;        // 이 시간 동안 못 읽으면 TEMP=ERR

const int BATTERY_PIN = A0;                    // 분압 회로를 연결한 핀 (USE_BATTERY를 켰을 때만 사용)
const float BATTERY_R1 = 20000.0;              // 배터리 (+) 쪽 저항 (옴)
const float BATTERY_R2 = 10000.0;              // GND 쪽 저항 (옴)
const float BATTERY_FULL_V = 8.4;              // 100% 전압 (예: 리튬이온 2개 직렬 8.4)
const float BATTERY_EMPTY_V = 6.4;             // 0% 전압

const unsigned long LCD_INTERVAL_MS = 500;     // LCD 화면을 새로 그리는 간격
const unsigned long LCD_START_MS = 1000;       // 켜진 뒤 LCD 첫 화면(로고)이 지나갈 때까지 기다리는 시간
const long SERIAL_BAUD = 9600;                 // Pi와 LCD가 같은 선을 쓰므로 둘 다 이 속도 (LCD 기본 9600, cv_lab.py MotorLink도 9600)

const int L_IA = 9,  L_IB = 10;   // 왼쪽 바퀴  (L9110S A-IA, A-IB)
const int R_IA = 3,  R_IB = 11;   // 오른쪽 바퀴 (L9110S B-IA, B-IB)

const unsigned long TIMEOUT_MS = 500;   // 명령이 끊겼을 때 정지할 시간
const int MIN_PWM = 125;

const int LEFT_BOOST = 0;
const int RIGHT_BOOST = 10;

const int LEFT_DIR = 1;
const int RIGHT_DIR = 1;

char buf[32];
int len = 0;
unsigned long lastCmd = 0;
uint8_t dhtStep = 0;                   // DHT 읽기 단계: 0 대기, 1 시작 신호, 2 응답 받는 중
bool stopped = true;

int outLeft = 0, outRight = 0;         // 감속까지 반영한 현재 명령 (-255 ~ 255)
bool overheated = false;               // 과열 여부 (true면 감속)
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
  if (overheated) {  
    // 과열 시 감속                  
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

// DHT 신호 읽기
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
  if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;   // checksum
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
// [추가 1] 모터 온도 확인, 기준 초과 시 감속
//   온습도 센서 신호를 받지 못하는 동안에는 마지막 상태(정상 / 감속) 유지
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
// [추가 1] 시리얼 16x2 LCD (D1, SerLCD 방식: 0xFE 다음 바이트가 LCD 명령, 0x80 + 위치 = 커서 이동)
//   예시 화면  T36.0C H45% OK      ← 온도 · 습도 · 상태 (과열 감속 중이면 SLOW)
//             SPD 35% BAT 78%     ← 속도(명령 크기) · 배터리 (측정을 끄면 BAT N/A)
// ---------------------------------------------------------------------
#ifdef USE_LCD
void lcdLine(uint8_t row, const char *text) {
  Serial.write((uint8_t)0xFE);
  Serial.write((uint8_t)(0x80 | (row ? 0x40 : 0x00)));
  for (uint8_t i = 0; i < 16; i++) Serial.write((uint8_t)(*text ? *text++ : ' '));
}

// 한 줄씩 번갈아 새로 그림 (한 번에 18바이트, baud rate 9600에서 약 19ms)
void updateLcd() {
  static unsigned long last = 0;
  static uint8_t row = 0;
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
    // 상태는 오른쪽 끝(13번째 칸부터)에 표시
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
  lcdLine(row, line);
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
    lastCmd = millis(); // 0.5초 뒤 자동 정지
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
  Serial.begin(SERIAL_BAUD);
  Serial.println("READY");
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      buf[len] = '\0';
      handleLine(buf);
      len = 0;
    } else if (c != '\r' && len < (int)sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }

  if (!stopped && millis() - lastCmd > TIMEOUT_MS) {
    drive(0, 0);   // 명령이 끊기면 자동 정지
  }

#if defined(USE_TEMP_SLOWDOWN) || defined(USE_LCD)
  updateDht();  // 감속이나 출력 중 하나라도 켜져 있으면 센서를 읽음
#endif
#ifdef USE_TEMP_SLOWDOWN
  checkMotorTemp();
#endif
#ifdef USE_LCD
  updateLcd();
#endif
}
