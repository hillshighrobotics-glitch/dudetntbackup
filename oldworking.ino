#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>

// =====================================================================
//  ESP32 robot firmware for the Sparky robot-face web page.
//  Understands everything the page sends over USB serial or Bluetooth:
//    MOVE:<F|B|L|R|S>:<speed>:<ms>[:<led>]   ms = 0 means "keep going"
//    DRV:<left>:<right>:<ms>[:<led>]         wheel speeds -255..255
//    FLIP:L | FLIP:R | FLIP:T                flip left wheel / right wheel / swap left-right (saved)
//    TSTREAM:0 | TSTREAM:1                   stream the touch value (TV:<value>:<idle>)
//  plus the old single-letter commands (W A S D Q E X space, 1-9 = speed).
//  <led>: 0 = one blink per move, 1 = direction codes, 2 = silent.
//  Sends back: EVT:TOUCH:<value> when the touch wire is touched.
// =====================================================================

// MOTOR PINS
#define ENA 26
#define IN1 13
#define IN2 14

#define ENB 32
#define IN3 12
#define IN4 33

// STATUS LED (built-in)
#define LED_PIN 2

// TOUCH WIRE (the page's text says GPIO32, but 32 is ENB in your wiring, so GPIO27 is used instead).
// Any free touch pin works: 4, 15, 27. Set ENABLE_TOUCH to 0 if you have no touch wire.
#define ENABLE_TOUCH 1
#define TOUCH_PIN 27

// BLUETOOTH (Nordic UART layout, which is what the page looks for)
#define BLE_NAME     "RobotFace"
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   // page -> robot
#define TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   // robot -> page

#define PWM_FREQ 1000
#define PWM_RES 8

Preferences prefs;
String usbBuffer = "";
String bleBuffer = "";
NimBLECharacteristic* rxChar = nullptr;
NimBLECharacteristic* txChar = nullptr;
volatile bool bleConnected = false;

int driveSpeed = 200;                 // used by letter commands, 1-9 changes it
bool flipL = false, flipR = false, flipT = false;   // saved wheel corrections
bool stopArmed = false;               // auto-stop timer for MOVE / DRV with a time
unsigned long stopAt = 0;

// =====================================================================
//  Output to the page (USB + Bluetooth)
// =====================================================================
void sendLine(const char* s) {
  Serial.println(s);
  if (bleConnected && txChar) {
    String t = String(s) + "\n";
    txChar->setValue((const uint8_t*)t.c_str(), t.length());
    txChar->notify();
  }
}

// =====================================================================
//  LED (non-blocking blink patterns)
// =====================================================================
int ledBlinksLeft = 0;
bool ledIsOn = false;
unsigned long ledNextAt = 0;
unsigned int ledOnMs = 50, ledOffMs = 50;

void ledPlay(int blinks, unsigned int onMs, unsigned int offMs) {
  ledBlinksLeft = blinks;
  ledOnMs = onMs;
  ledOffMs = offMs;
  ledIsOn = true;
  digitalWrite(LED_PIN, HIGH);
  ledNextAt = millis() + onMs;
}

void updateLed() {
  if (!ledIsOn && ledBlinksLeft <= 0) return;
  if ((long)(millis() - ledNextAt) < 0) return;
  if (ledIsOn) {
    digitalWrite(LED_PIN, LOW);
    ledIsOn = false;
    ledBlinksLeft--;
    ledNextAt = millis() + ledOffMs;
  } else if (ledBlinksLeft > 0) {
    digitalWrite(LED_PIN, HIGH);
    ledIsOn = true;
    ledNextAt = millis() + ledOnMs;
  }
}

// =====================================================================
//  Motors
// =====================================================================
void motorLeft(int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(IN1, speed > 0);
  digitalWrite(IN2, speed < 0);
  ledcWrite(ENA, abs(speed));
}

void motorRight(int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(IN3, speed > 0);
  digitalWrite(IN4, speed < 0);
  ledcWrite(ENB, abs(speed));
}

// l / r are what the page means by left and right; the flips fix wiring.
void moveRobot(int l, int r) {
  if (flipT) { int t = l; l = r; r = t; }   // swap which motor is "left"
  if (flipL) l = -l;
  if (flipR) r = -r;
  motorLeft(l);
  motorRight(r);
}

void stopRobot() {
  moveRobot(0, 0);
  stopArmed = false;
}

// ledMode: 0 = one blink, 1 = direction code, 2 = silent
void drive(int l, int r, unsigned long ms, int ledMode) {
  l = constrain(l, -255, 255);
  r = constrain(r, -255, 255);
  moveRobot(l, r);
  stopArmed = (ms > 0 && (l != 0 || r != 0));
  stopAt = millis() + ms;

  if (ledMode == 2) return;
  if (ledMode == 1) {
    if (l == 0 && r == 0) ledPlay(1, 600, 100);           // stop: one long blink
    else if (l > 0 && r > 0) ledPlay(1, 120, 120);        // forward: 1
    else if (l < 0 && r < 0) ledPlay(2, 120, 120);        // backward: 2
    else if (l < r) ledPlay(3, 120, 120);                 // left: 3
    else ledPlay(4, 120, 120);                            // right: 4
  } else {
    ledPlay(1, 50, 50);
  }
}

void updateAutoStop() {
  if (stopArmed && (long)(millis() - stopAt) >= 0) stopRobot();
}

// =====================================================================
//  Old single-letter commands
// =====================================================================
// W = both forward        S = both back
// A = right motor forward D = right motor back
// Q = left motor forward  E = left motor back
// Space or X = stop, 1-9 = speed
void letterCommand(char c) {
  int sp = driveSpeed;
  switch (c) {
    case 'W': drive( sp,  sp, 0, 0); break;
    case 'S': drive(-sp, -sp, 0, 0); break;
    case 'A': drive(  0,  sp, 0, 0); break;
    case 'D': drive(  0, -sp, 0, 0); break;
    case 'Q': drive( sp,   0, 0, 0); break;
    case 'E': drive(-sp,   0, 0, 0); break;
    case ' ':
    case 'X': drive(0, 0, 0, 0); break;
    default:
      if (c >= '1' && c <= '9') driveSpeed = (c - '0') * 255 / 9;
      return;
  }
  Serial.printf("CMD=%c\n", c);
}

// =====================================================================
//  Touch wire
// =====================================================================
#if ENABLE_TOUCH
int touchIdle = 0, touchHits = 0;
bool touchOn = false, touchStream = false;
unsigned long touchNextRead = 0, touchNextStream = 0;

void touchCalibrate() {
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += (int)touchRead(TOUCH_PIN); delay(10); }
  touchIdle = sum / 20;
}

void updateTouch() {
  unsigned long now = millis();
  if ((long)(now - touchNextRead) < 0) return;
  touchNextRead = now + 30;

  int v = (int)touchRead(TOUCH_PIN);
  bool hit = abs(v - touchIdle) > max(6, touchIdle * 35 / 100);
  if (!hit) touchIdle += (v - touchIdle) / 32;      // follow slow drift
  touchHits = hit ? touchHits + 1 : 0;

  char b[32];
  if (!touchOn && touchHits >= 2) {
    touchOn = true;
    snprintf(b, sizeof b, "EVT:TOUCH:%d", v);
    sendLine(b);
  } else if (touchOn && touchHits == 0) {
    touchOn = false;
  }

  if (touchStream && (long)(now - touchNextStream) >= 0) {
    touchNextStream = now + 200;
    snprintf(b, sizeof b, "TV:%d:%d", v, touchIdle);
    sendLine(b);
  }
}
#endif

// =====================================================================
//  Command parser
// =====================================================================
int splitFields(const String& s, String* out, int maxN) {
  int n = 0, start = 0;
  while (n < maxN) {
    int i = s.indexOf(':', start);
    if (i < 0) { out[n++] = s.substring(start); break; }
    out[n++] = s.substring(start, i);
    start = i + 1;
  }
  return n;
}

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  // single letter command
  if (cmd.length() == 1) {
    letterCommand(toupper(cmd[0]));
    return;
  }

  String f[6];
  int n = splitFields(cmd, f, 6);
  f[0].toUpperCase();

  // MOVE:<dir>:<speed>:<ms>[:<led>]
  if (f[0] == "MOVE" && n >= 4) {
    char dir = toupper(f[1].charAt(0));
    int sp = constrain(f[2].toInt(), 0, 255);
    long ms = max(0L, f[3].toInt());
    int led = (n >= 5) ? f[4].toInt() : 0;
    switch (dir) {
      case 'F': drive( sp,  sp, ms, led); break;
      case 'B': drive(-sp, -sp, ms, led); break;
      case 'L': drive(-sp,  sp, ms, led); break;   // spin left
      case 'R': drive( sp, -sp, ms, led); break;   // spin right
      case 'S': drive(0, 0, 0, led); break;
      default: return;
    }
    if (led != 2) Serial.printf("MOVE=%c SPEED=%d TIME=%ld\n", dir, sp, ms);
    return;
  }

  // DRV:<left>:<right>:<ms>[:<led>]
  if (f[0] == "DRV" && n >= 4) {
    int l = f[1].toInt(), r = f[2].toInt();
    long ms = max(0L, f[3].toInt());
    int led = (n >= 5) ? f[4].toInt() : 0;
    drive(l, r, ms, led);
    if (led != 2) Serial.printf("LEFT=%d RIGHT=%d\n", l, r);
    return;
  }

  // FLIP:L / FLIP:R / FLIP:T  (saved, so it is remembered after a restart)
  if (f[0] == "FLIP" && n >= 2) {
    char c = toupper(f[1].charAt(0));
    if (c == 'L') { flipL = !flipL; prefs.putBool("fl", flipL); }
    else if (c == 'R') { flipR = !flipR; prefs.putBool("fr", flipR); }
    else if (c == 'T') { flipT = !flipT; prefs.putBool("ft", flipT); }
    else return;
    stopRobot();
    char b[32];
    snprintf(b, sizeof b, "FLIP L%d R%d T%d", flipL, flipR, flipT);
    sendLine(b);
    return;
  }

  // TSTREAM:0 / TSTREAM:1
  if (f[0] == "TSTREAM" && n >= 2) {
#if ENABLE_TOUCH
    touchStream = f[1].toInt() != 0;
#else
    sendLine("TOUCH OFF");
#endif
    return;
  }
}

// =====================================================================
//  Line buffers
// =====================================================================
void feedChar(String &buf, char c) {
  if (c == '\n') {
    processCommand(buf);
    buf = "";
  } else if (c != '\r') {
    buf += c;
  }
  if (buf.length() > 80) buf = "";
}

// USB INPUT
void readUSB() {
  while (Serial.available()) {
    feedChar(usbBuffer, (char)Serial.read());
  }
}

// BLE INPUT: the Bluetooth task drops bytes in a ring buffer, loop() reads them out,
// so fast writes (like the page's steering commands) are never lost.
#define RING_SIZE 512
volatile uint8_t ring[RING_SIZE];
volatile uint16_t ringHead = 0, ringTail = 0;
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

void ringPush(const uint8_t* d, size_t n) {
  portENTER_CRITICAL(&ringMux);
  for (size_t i = 0; i < n; i++) {
    uint16_t next = (ringHead + 1) % RING_SIZE;
    if (next == ringTail) break;               // full: drop the rest
    ring[ringHead] = d[i];
    ringHead = next;
  }
  portEXIT_CRITICAL(&ringMux);
}

int ringPop() {
  int c = -1;
  portENTER_CRITICAL(&ringMux);
  if (ringTail != ringHead) {
    c = ring[ringTail];
    ringTail = (ringTail + 1) % RING_SIZE;
  }
  portEXIT_CRITICAL(&ringMux);
  return c;
}

void ringClear() {
  portENTER_CRITICAL(&ringMux);
  ringTail = ringHead;
  portEXIT_CRITICAL(&ringMux);
}

void readBLE() {
  int c;
  while ((c = ringPop()) >= 0) feedChar(bleBuffer, (char)c);
}

// =====================================================================
//  BLE setup
// =====================================================================
class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& info) override {
    NimBLEAttValue value = characteristic->getValue();
    ringPush(value.data(), value.size());
  }
};

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
    bleConnected = true;
    Serial.println("BLE CONNECTED");
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& info, int reason) override {
    bleConnected = false;
    stopRobot();                       // never keep driving after the link drops
    bleBuffer = "";
    ringClear();
    NimBLEDevice::startAdvertising();
    Serial.println("BLE DISCONNECTED");
  }
};

RxCallbacks rxCallbacks;
ServerCallbacks serverCallbacks;

void setupBLE() {
  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setMTU(517);           // room for the longer DRV commands

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCallbacks, false);

  NimBLEService* service = server->createService(SERVICE_UUID);

  rxChar = service->createCharacteristic(
    RX_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  rxChar->setCallbacks(&rxCallbacks);

  // The page subscribes to this one; without it Bluetooth connecting fails.
  txChar = service->createCharacteristic(
    TX_UUID,
    NIMBLE_PROPERTY::NOTIFY
  );

  service->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->enableScanResponse(true);
  advertising->start();

  Serial.println("BLUETOOTH READY");
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);

  prefs.begin("robot", false);
  flipL = prefs.getBool("fl", false);
  flipR = prefs.getBool("fr", false);
  flipT = prefs.getBool("ft", false);

  stopRobot();

  Serial.println("ESP32 ROBOT STARTING");
#if ENABLE_TOUCH
  touchCalibrate();
  Serial.printf("TOUCH idle=%d\n", touchIdle);
#endif
  setupBLE();
  Serial.println("ROBOT READY");
}

void loop() {
  readUSB();
  readBLE();
  updateAutoStop();
#if ENABLE_TOUCH
  updateTouch();
#endif
  updateLed();
  delay(2);
}
