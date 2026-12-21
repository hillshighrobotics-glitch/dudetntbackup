
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebSocketsClient.h>

// ---- internet control through the Render relay (added by patcher) ----
#define WIFI_SSID   "ATL-LAB"
#define WIFI_PASS   "28117317"
#define RELAY_HOST  "renderserverdudetnt.onrender.com"
#define RELAY_PORT  443
#define RELAY_PATH  "/ws"
#define RELAY_KEY   "patrick"
#define NET_ROOM    "fTxCFg9sqfAFv7WF"
#define NET_TIMEOUT_MS 1500
void netPublishEvt(const char* message);
bool cmdFromNet = false;
bool netCommand(const String& cmd);

// ============================================================
// SPARKY ROBOT - ESP32 COMPLETE FIRMWARE
// NimBLE-Arduino 2.5.1
// ESP32 Arduino Core 3.x
// USB + BLE + MOTORS + TOUCH + LED
// ============================================================

// ---------------- MOTOR PINS ----------------

#define ENA 26
#define IN1 13
#define IN2 14

#define ENB 32
#define IN3 12
#define IN4 33

// ---------------- LED ----------------

#define LED_PIN 2

// ---------------- TOUCH ----------------

#define ENABLE_TOUCH 1
#define TOUCH_PIN 27

// ---------------- BLUETOOTH ----------------

#define BLE_NAME "RobotFace"

#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// ---------------- PWM ----------------

#define PWM_FREQ 1000
#define PWM_RES 8

// ============================================================
// GLOBAL VARIABLES
// ============================================================

Preferences prefs;

String usbBuffer = "";
String bleBuffer = "";

NimBLECharacteristic* rxChar = nullptr;
NimBLECharacteristic* txChar = nullptr;

volatile bool bleConnected = false;

int driveSpeed = 200;

bool flipL = false;
bool flipR = false;
bool flipT = false;

bool stopArmed = false;
unsigned long stopAt = 0;

// ============================================================
// BLE RING BUFFER
// ============================================================

#define RING_SIZE 512

volatile uint8_t ring[RING_SIZE];

volatile uint16_t ringHead = 0;
volatile uint16_t ringTail = 0;

portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

void ringPush(const uint8_t* data, size_t len) {

  portENTER_CRITICAL(&ringMux);

  for (size_t i = 0; i < len; i++) {

    uint16_t next = (ringHead + 1) % RING_SIZE;

    if (next == ringTail) break;

    ring[ringHead] = data[i];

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

// ============================================================
// OUTPUT TO USB + BLUETOOTH
// ============================================================

void sendLine(const char* message) {

  Serial.println(message);
  netPublishEvt(message);

  if (bleConnected && txChar) {

    String data = String(message) + "\n";

    txChar->setValue(
      (const uint8_t*)data.c_str(),
      data.length()
    );

    txChar->notify();
  }
}

// ============================================================
// LED CONTROL
// ============================================================

int ledBlinksLeft = 0;

bool ledIsOn = false;

unsigned long ledNextAt = 0;

unsigned int ledOnMs = 50;
unsigned int ledOffMs = 50;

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
  }

  else if (ledBlinksLeft > 0) {

    digitalWrite(LED_PIN, HIGH);

    ledIsOn = true;

    ledNextAt = millis() + ledOnMs;
  }
}

// ============================================================
// MOTOR CONTROL
// ============================================================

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

void moveRobot(int left, int right) {

  if (flipT) {

    int temp = left;

    left = right;
    right = temp;
  }

  if (flipL) left = -left;

  if (flipR) right = -right;

  motorLeft(left);

  motorRight(right);
}

void stopRobot() {

  moveRobot(0, 0);

  stopArmed = false;
}

// ============================================================
// DRIVE FUNCTION
// ============================================================

void drive(int left, int right, unsigned long ms, int ledMode) {

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  moveRobot(left, right);

  stopArmed = (ms > 0 && (left != 0 || right != 0));

  stopAt = millis() + ms;

  if (ledMode == 2) return;

  if (ledMode == 1) {

    if (left == 0 && right == 0)
      ledPlay(1, 600, 100);

    else if (left > 0 && right > 0)
      ledPlay(1, 120, 120);

    else if (left < 0 && right < 0)
      ledPlay(2, 120, 120);

    else if (left < right)
      ledPlay(3, 120, 120);

    else
      ledPlay(4, 120, 120);
  }

  else {

    ledPlay(1, 50, 50);
  }
}

void updateAutoStop() {

  if (stopArmed && (long)(millis() - stopAt) >= 0) {

    stopRobot();
  }
}

// ============================================================
// OLD KEYBOARD COMMANDS
// W = FORWARD
// S = BACKWARD
// A = RIGHT MOTOR FORWARD
// D = RIGHT MOTOR BACKWARD
// Q = LEFT MOTOR FORWARD
// E = LEFT MOTOR BACKWARD
// X / SPACE = STOP
// 1-9 = SPEED
// ============================================================

void letterCommand(char c) {

  int sp = driveSpeed;

  switch (c) {

    case 'W':
      drive(sp, sp, 0, 0);
      break;

    case 'S':
      drive(-sp, -sp, 0, 0);
      break;

    case 'A':
      drive(0, sp, 0, 0);
      break;

    case 'D':
      drive(0, -sp, 0, 0);
      break;

    case 'Q':
      drive(sp, 0, 0, 0);
      break;

    case 'E':
      drive(-sp, 0, 0, 0);
      break;

    case ' ':
    case 'X':
      drive(0, 0, 0, 0);
      break;

    default:

      if (c >= '1' && c <= '9') {

        driveSpeed = (c - '0') * 255 / 9;
      }

      return;
  }

  Serial.printf("CMD=%c\n", c);
}

// ============================================================
// TOUCH SENSOR
// ============================================================

#if ENABLE_TOUCH

int touchIdle = 0;
int touchHits = 0;

bool touchOn = false;
bool touchStream = false;

unsigned long touchNextRead = 0;
unsigned long touchNextStream = 0;

void touchCalibrate() {

  long sum = 0;

  for (int i = 0; i < 20; i++) {

    sum += (int)touchRead(TOUCH_PIN);

    delay(10);
  }

  touchIdle = sum / 20;
}

void updateTouch() {

  unsigned long now = millis();

  if ((long)(now - touchNextRead) < 0) return;

  touchNextRead = now + 30;

  int value = (int)touchRead(TOUCH_PIN);

  bool hit = abs(value - touchIdle) >
             max(6, touchIdle * 35 / 100);

  if (!hit) {

    touchIdle += (value - touchIdle) / 32;
  }

  touchHits = hit ? touchHits + 1 : 0;

  char buffer[32];

  if (!touchOn && touchHits >= 2) {

    touchOn = true;

    snprintf(
      buffer,
      sizeof(buffer),
      "EVT:TOUCH:%d",
      value
    );

    sendLine(buffer);
  }

  else if (touchOn && touchHits == 0) {

    touchOn = false;
  }

  if (touchStream &&
      (long)(now - touchNextStream) >= 0) {

    touchNextStream = now + 200;

    snprintf(
      buffer,
      sizeof(buffer),
      "TV:%d:%d",
      value,
      touchIdle
    );

    sendLine(buffer);
  }
}

#endif

// ============================================================
// COMMAND PARSER
// ============================================================

int splitFields(
  const String& s,
  String* out,
  int maxN
) {

  int n = 0;

  int start = 0;

  while (n < maxN) {

    int i = s.indexOf(':', start);

    if (i < 0) {

      out[n++] = s.substring(start);

      break;
    }

    out[n++] = s.substring(start, i);

    start = i + 1;
  }

  return n;
}

void processCommand(String cmd) {

  cmd.trim();

  if (cmd.length() == 0) return;
  if (netCommand(cmd)) return;

  // SINGLE LETTER COMMAND

  if (cmd.length() == 1) {

    letterCommand(toupper(cmd[0]));

    return;
  }

  String f[6];

  int n = splitFields(cmd, f, 6);

  f[0].toUpperCase();

  // MOVE:DIRECTION:SPEED:TIME:LED

  if (f[0] == "MOVE" && n >= 4) {

    char dir = toupper(f[1].charAt(0));

    int sp = constrain(f[2].toInt(), 0, 255);

    long ms = max(0L, f[3].toInt());

    int led = (n >= 5) ? f[4].toInt() : 0;

    switch (dir) {

      case 'F':
        drive(sp, sp, ms, led);
        break;

      case 'B':
        drive(-sp, -sp, ms, led);
        break;

      case 'L':
        drive(-sp, sp, ms, led);
        break;

      case 'R':
        drive(sp, -sp, ms, led);
        break;

      case 'S':
        drive(0, 0, 0, led);
        break;

      default:
        return;
    }

    if (led != 2) {

      Serial.printf(
        "MOVE=%c SPEED=%d TIME=%ld\n",
        dir,
        sp,
        ms
      );
    }

    return;
  }

  // DRV:LEFT:RIGHT:TIME:LED

  if (f[0] == "DRV" && n >= 4) {

    int left = f[1].toInt();

    int right = f[2].toInt();

    long ms = max(0L, f[3].toInt());

    int led = (n >= 5) ? f[4].toInt() : 0;

    drive(left, right, ms, led);

    if (led != 2) {

      Serial.printf(
        "LEFT=%d RIGHT=%d\n",
        left,
        right
      );
    }

    return;
  }

  // FLIP:L / FLIP:R / FLIP:T

  if (f[0] == "FLIP" && n >= 2) {

    char c = toupper(f[1].charAt(0));

    if (c == 'L') {

      flipL = !flipL;

      prefs.putBool("fl", flipL);
    }

    else if (c == 'R') {

      flipR = !flipR;

      prefs.putBool("fr", flipR);
    }

    else if (c == 'T') {

      flipT = !flipT;

      prefs.putBool("ft", flipT);
    }

    else {

      return;
    }

    stopRobot();

    char buffer[32];

    snprintf(
      buffer,
      sizeof(buffer),
      "FLIP L%d R%d T%d",
      flipL,
      flipR,
      flipT
    );

    sendLine(buffer);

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

// ============================================================
// INPUT BUFFER
// ============================================================

void feedChar(String &buffer, char c) {

  if (c == '\n') {

    processCommand(buffer);

    buffer = "";
  }

  else if (c != '\r') {

    buffer += c;
  }

  if (buffer.length() > 80) {

    buffer = "";
  }
}

void readUSB() {

  while (Serial.available()) {

    feedChar(usbBuffer, (char)Serial.read());
  }
}

void readBLE() {

  int c;

  while ((c = ringPop()) >= 0) {

    feedChar(bleBuffer, (char)c);
  }
}

// ============================================================
// NIMBLE 2.5.1 CALLBACKS
// ============================================================

// RX CALLBACK

class RxCallbacks : public NimBLECharacteristicCallbacks {

  void onWrite(
    NimBLECharacteristic* characteristic,
    NimBLEConnInfo& info
  ) override {

    NimBLEAttValue value = characteristic->getValue();

    ringPush(value.data(), value.size());
  }
};

// SERVER CALLBACK

class ServerCallbacks : public NimBLEServerCallbacks {

  void onConnect(
    NimBLEServer* server,
    NimBLEConnInfo& info
  ) override {

    bleConnected = true;

    Serial.println("BLE CONNECTED");
  }

  void onDisconnect(
    NimBLEServer* server,
    NimBLEConnInfo& info,
    int reason
  ) override {

    bleConnected = false;

    stopRobot();

    bleBuffer = "";

    ringClear();

    NimBLEDevice::startAdvertising();

    Serial.println("BLE DISCONNECTED");
  }
};

// CALLBACK OBJECTS

RxCallbacks rxCallbacks;

ServerCallbacks serverCallbacks;

// ============================================================
// BLUETOOTH SETUP
// ============================================================

void setupBLE() {

  NimBLEDevice::init(BLE_NAME);

  NimBLEDevice::setMTU(517);

  NimBLEServer* server = NimBLEDevice::createServer();

  // NimBLE 2.5.1 POINTER API
  server->setCallbacks(&serverCallbacks, false);

  NimBLEService* service =
    server->createService(SERVICE_UUID);

  rxChar = service->createCharacteristic(
    RX_UUID,
    NIMBLE_PROPERTY::WRITE |
    NIMBLE_PROPERTY::WRITE_NR
  );

  // NimBLE 2.5.1 POINTER API
  rxChar->setCallbacks(&rxCallbacks);

  txChar = service->createCharacteristic(
    TX_UUID,
    NIMBLE_PROPERTY::NOTIFY
  );

  service->start();

  NimBLEAdvertising* advertising =
    NimBLEDevice::getAdvertising();

  advertising->addServiceUUID(SERVICE_UUID);

  advertising->enableScanResponse(true);

  advertising->start();

  Serial.println("BLUETOOTH READY");
}

// ============================================================
// SETUP
// ============================================================

// ============================================================
// INTERNET CONTROL (Wi-Fi + Render relay), added by patcher
// Settings are saved on the ESP32. Change them in the Serial Monitor
// (115200 baud, line ending = Newline):
//   SET:SSID:<wifi name>      SET:WPASS:<wifi password>
//   SET:HOST:<app.onrender.com>   SET:PORT:443
//   SET:KEY:<robot key>       SET:ROOM:<secret room> (8+ letters or numbers)
//   NET:SHOW   NET:APPLY (use the new values)   NET:RESET (back to the built-in ones)
// These commands only work over USB, never over the internet.
// ============================================================
WebSocketsClient webSocket;
String netSsid, netWpass, netHost, netKey, netRoom;
int netPort = 443;
unsigned long netLastCmd = 0, netNextWifi = 0;
bool netDrive = false, netWifiWas = false, wsStarted = false, wsAuthed = false;

bool netRoomOk(const String& r) {
  if (r.length() < 8) return false;
  for (unsigned int i = 0; i < r.length(); i++) if (!isalnum((unsigned char)r[i])) return false;
  return true;
}

void netLoadSaved() {
  netSsid  = prefs.getString("ssid",  WIFI_SSID);
  netWpass = prefs.getString("wpass", WIFI_PASS);
  netHost  = prefs.getString("host",  RELAY_HOST);
  netPort  = prefs.getInt("port", RELAY_PORT);
  netKey   = prefs.getString("key",   RELAY_KEY);
  netRoom  = prefs.getString("room",  NET_ROOM);
}

void netPublishEvt(const char* message) {
  if (wsAuthed) { String s(message); webSocket.sendTXT(s); }
}

void wsEvent(WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_CONNECTED) {
    wsAuthed = false;
    String a = String("AUTH:robot:") + netRoom + ":" + netKey;
    webSocket.sendTXT(a);
    Serial.println("RELAY CONNECTED, signing in");
  } else if (type == WStype_DISCONNECTED) {
    if (wsAuthed) Serial.println("RELAY DISCONNECTED");
    wsAuthed = false;
    if (netDrive) { stopRobot(); netDrive = false; }
  } else if (type == WStype_TEXT) {
    String msg;
    for (size_t i = 0; i < length && i < 80; i++) msg += (char)payload[i];
    msg.trim();
    if (!wsAuthed) {
      if (msg == "OK") { wsAuthed = true; Serial.println("RELAY READY"); }
      else if (msg == "AUTH-FAIL") Serial.println("RELAY REFUSED THE KEY OR ROOM. Check SET:KEY and SET:ROOM");
      return;
    }
    if (msg.startsWith("STATUS:")) return;
    cmdFromNet = true;
    processCommand(msg);
    cmdFromNet = false;
    netLastCmd = millis();
    netDrive = !stopArmed;   // a drive with no time limit must be kept alive by the page
  }
}

// (re)start Wi-Fi and the relay connection with the current values
void netApply() {
  if (netDrive) { stopRobot(); netDrive = false; }
  if (wsStarted) webSocket.disconnect();
  wsStarted = false; wsAuthed = false;
  WiFi.disconnect();
  if (netSsid.length()) WiFi.begin(netSsid.c_str(), netWpass.c_str());
  WiFi.setAutoReconnect(true);
  netWifiWas = false;
  netNextWifi = millis() + 15000;
}

void netShow() {
  Serial.println("---- internet settings ----");
  Serial.printf("SSID  : %s\n", netSsid.c_str());
  Serial.printf("WPASS : %s\n", netWpass.length() ? "****" : "(empty)");
  Serial.printf("HOST  : %s\n", netHost.c_str());
  Serial.printf("PORT  : %d\n", netPort);
  Serial.printf("KEY   : %s\n", netKey.length() ? "****" : "(empty)");
  Serial.printf("ROOM  : %s\n", netRoom.c_str());
  Serial.printf("WIFI  : %s   RELAY: %s\n", WiFi.status() == WL_CONNECTED ? "connected" : "not connected", wsAuthed ? "ready" : "not ready");
  Serial.println("---------------------------");
}

// SET:<KEY>:<value> and NET:<SHOW|APPLY|RESET>. Returns true if the line was one of these.
bool netCommand(const String& cmd) {
  String head = cmd.substring(0, 4);
  head.toUpperCase();
  if (head == "SET:") {
    if (cmdFromNet) return true;                 // never from the internet
    int i = cmd.indexOf(':', 4);
    if (i < 0) { Serial.println("USE: SET:SSID|WPASS|HOST|PORT|KEY|ROOM:value"); return true; }
    String key = cmd.substring(4, i);
    key.toUpperCase();
    String val = cmd.substring(i + 1);
    if (key == "SSID")       { netSsid = val;  prefs.putString("ssid", val); }
    else if (key == "WPASS") { netWpass = val; prefs.putString("wpass", val); }
    else if (key == "HOST")  { netHost = val;  prefs.putString("host", val); }
    else if (key == "PORT")  { netPort = val.toInt(); prefs.putInt("port", netPort); }
    else if (key == "KEY")   { netKey = val;   prefs.putString("key", val); }
    else if (key == "ROOM") {
      if (!netRoomOk(val)) { Serial.println("ROOM must be 8+ letters or numbers, nothing else"); return true; }
      netRoom = val; prefs.putString("room", val);
    }
    else { Serial.println("UNKNOWN KEY: " + key); return true; }
    Serial.println("SAVED " + key + ". Send NET:APPLY when you are done changing things.");
    return true;
  }
  if (head == "NET:") {
    if (cmdFromNet) return true;
    String a = cmd.substring(4);
    a.toUpperCase();
    if (a == "SHOW") netShow();
    else if (a == "APPLY") { netApply(); Serial.println("APPLYING..."); }
    else if (a == "RESET") {
      const char* keys[] = {"ssid", "wpass", "host", "port", "key", "room"};
      for (const char* k : keys) prefs.remove(k);
      netLoadSaved();
      Serial.println("BACK TO THE BUILT-IN VALUES. Send NET:APPLY to use them.");
    }
    else Serial.println("USE: NET:SHOW | NET:APPLY | NET:RESET");
    return true;
  }
  return false;
}

void netSetup() {
  netLoadSaved();
  WiFi.mode(WIFI_STA);
  webSocket.onEvent(wsEvent);
  webSocket.setReconnectInterval(5000);
  webSocket.enableHeartbeat(15000, 3000, 2);
  netApply();
  Serial.println(netSsid.length() ? "WIFI STARTING (NET:SHOW to see settings)" : "NO WIFI NAME SET. Use SET:SSID:<name> then NET:APPLY");
}

void netLoop() {
  if (!netSsid.length()) return;
  unsigned long now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (netDrive) { stopRobot(); netDrive = false; }
    if (wsStarted) { webSocket.disconnect(); wsStarted = false; wsAuthed = false; }
    netWifiWas = false;
    if ((long)(now - netNextWifi) >= 0) { netNextWifi = now + 15000; WiFi.reconnect(); }
    return;
  }
  if (!netWifiWas) { netWifiWas = true; Serial.print("WIFI OK ip="); Serial.println(WiFi.localIP()); }
  if (!netHost.length()) return;
  if (!wsStarted) {
    wsStarted = true;
    if (netPort == 443) webSocket.beginSSL(netHost.c_str(), netPort, RELAY_PATH);
    else webSocket.begin(netHost.c_str(), netPort, RELAY_PATH);
    Serial.println("CONNECTING TO THE RELAY (up to a minute if it was asleep)");
  }
  webSocket.loop();
  if (netDrive && (long)(now - netLastCmd) > NET_TIMEOUT_MS) { stopRobot(); netDrive = false; }
}

void setup() {

  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // ESP32 Arduino Core 3.x PWM

  ledcAttach(ENA, PWM_FREQ, PWM_RES);

  ledcAttach(ENB, PWM_FREQ, PWM_RES);

  // LOAD SAVED MOTOR SETTINGS

  prefs.begin("robot", false);

  flipL = prefs.getBool("fl", false);

  flipR = prefs.getBool("fr", false);

  flipT = prefs.getBool("ft", false);

  stopRobot();

  Serial.println("ESP32 ROBOT STARTING");

#if ENABLE_TOUCH

  touchCalibrate();

  Serial.printf(
    "TOUCH idle=%d\n",
    touchIdle
  );

#endif

  setupBLE();

  netSetup();
  Serial.println("ROBOT READY");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  readUSB();

  readBLE();

  updateAutoStop();
  netLoop();

#if ENABLE_TOUCH

  updateTouch();

#endif

  updateLed();

  delay(2);
}
