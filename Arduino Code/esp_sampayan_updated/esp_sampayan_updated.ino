#include <SoftwareSerial.h>
#include <ArduinoJson.h> // v5.13.2
#include <ESP8266WiFi.h>
#include <Firebase_ESP_Client.h>
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"
#include <time.h>

// ---------------- WiFi Credentials ----------------
#define WIFI_SSID "Iodry-Wifi"
#define WIFI_PASSWORD "Iodry-2025"

// ---------------- Firebase Credentials ----------------
#define API_KEY         "AIzaSyAB69B6yXt6btvZ02Aat2RqJrue3VNE6a4"
#define DATABASE_URL    "https://iodry-db-default-rtdb.firebaseio.com/"
#define FIREBASE_PROJECT_ID "iodry-db"
#define USER_EMAIL      "smart-rack@gmail.com"
#define USER_PASSWORD   "Password-123"

// ---------------- Time (PH GMT+8) ----------------
const long gmtOffset_sec = 28800;
const int  daylightOffset_sec = 0;

// ---------------- Firebase Objects ----------------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
bool signupOK = false;
String currentTimestamp;

// ---------------- Serial Communication ----------------
SoftwareSerial nodemcu(D5, D6); // RX, TX
const unsigned long UNO_BAUD = 9600;

// ---------------- Telemetry Globals ----------------
float temperature = 0.0f;
float humidity = 0.0f;
float rainsensorPercent = 0.0f;
float battery_percentage = 0.0f;
bool  rainStatus = false;

// ---------------- L298N Motor Driver Pins ----------------
#define IN1 D2 // Motor A (Slider)
#define IN2 D3
#define IN3 D4 // Motor B (Retractable Arm)
#define IN4 D7
bool motorAStatus = false;
bool motorBStatus = false;

// ---------------- Relay Pins ----------------
#define RELAY1_PIN D0
#define RELAY2_PIN D1
const bool RELAY_IS_ACTIVE_HIGH = true;

// ---------- L298N helpers ----------
inline void motorA_stop()    { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  motorAStatus = false; }
inline void motorA_forward() { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  motorAStatus = true; }
inline void motorA_reverse() { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); motorAStatus = true; }
inline void motorB_stop()    { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  motorBStatus = false; }
inline void motorB_forward() { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  motorBStatus = true; }
inline void motorB_reverse() { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); motorBStatus = true; }
void stopAllMotors() { motorA_stop(); motorB_stop(); }

// ---------- Automatic Sequence State Machine ----------
enum SeqType  { SEQ_NONE = 0, SEQ_CLOSING, SEQ_OPENING };
enum SeqState { S_IDLE = 0, S_RAIN_CLOSE_SLIDER, S_RAIN_CLOSE_ARM, S_DRY_OPEN_ARM, S_DRY_OPEN_SLIDER };
volatile SeqType  seqType  = SEQ_NONE;
volatile SeqState seqState = S_IDLE;
unsigned long     seqStartMs = 0;
const unsigned long AUTO_MOTOR_DURATION_MS = 90UL * 1000UL;
inline bool seqActive() { return seqState != S_IDLE; }

// --- Cached control states ---
bool last_heatFan1 = false, last_heatFan2 = false, last_retractableArm = false, last_slider = false;
// --- NEW: Emergency stop cache ---
bool emergencyStopActive = false;

// ---------------- Internal Buffers ----------------
String dataIn = "";

// ---------------- Function Prototypes ----------------
void connectToWiFi();
void checkWiFiConnection();
void receiver_code();
void Parse_the_Data();
void uploadToFirebase();
void time_code();
String isoTimestampUTC();
void startClosingSequence();
void startOpeningSequence();
void processMotorSequence();
void pollControls();

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println(F("\n===== ESP8266 Receiver Starting ====="));

  nodemcu.begin(UNO_BAUD);
  nodemcu.setTimeout(200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAllMotors();

  pinMode(RELAY1_PIN, OUTPUT); pinMode(RELAY2_PIN, OUTPUT);
  digitalWrite(RELAY1_PIN, RELAY_IS_ACTIVE_HIGH ? LOW : HIGH);
  digitalWrite(RELAY2_PIN, RELAY_IS_ACTIVE_HIGH ? LOW : HIGH);

  connectToWiFi();

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;
  config.token_status_callback = tokenStatusCallback;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  Serial.print(F("[SETUP] Signing in to Firebase"));
  unsigned long authStart = millis();
  while ((auth.token.uid == "") && (millis() - authStart < 15000UL)) {
    Serial.print("."); delay(500);
  }
  signupOK = (auth.token.uid != "");
  Serial.println(signupOK ? F("\n[SETUP] Firebase sign-in OK.") : F("\n[SETUP] Firebase sign-in FAILED."));

  configTime(gmtOffset_sec, daylightOffset_sec, "pool.ntp.org", "time.nist.gov");
  Serial.println(F("===== Setup Complete =====\n"));
}

// ---------------- Loop ----------------
void loop() {
  static unsigned long lastControlsCheck = 0;
  const unsigned long controlsInterval = 2000;

  checkWiFiConnection();

  // --- NEW: High-priority check for emergency stop ---
  // This check MUST run on every loop, before anything else.
  if (emergencyStopActive) {
    stopAllMotors();
    // Also turn off fans
    digitalWrite(RELAY1_PIN, RELAY_IS_ACTIVE_HIGH ? LOW : HIGH);
    digitalWrite(RELAY2_PIN, RELAY_IS_ACTIVE_HIGH ? LOW : HIGH);
    // Halt any running sequences
    if(seqActive()){
      seqState = S_IDLE;
      seqType = SEQ_NONE;
      Serial.println(F("[E-STOP] Auto sequence HALTED."));
    }
    // Check for new controls, which will include the reset command
    if (millis() - lastControlsCheck > controlsInterval) {
      lastControlsCheck = millis();
      pollControls(); // This will update emergencyStopActive to false when reset
    }
    return; // IMPORTANT: Skip the rest of the loop
  }

  receiver_code();
  processMotorSequence();

  if (millis() - lastControlsCheck > controlsInterval) {
    lastControlsCheck = millis();
    if (Firebase.ready()) {
      pollControls();
    }
  }
  time_code();
}

// ---------------- Main Logic Functions ----------------

void receiver_code() {
  while (nodemcu.available() > 0) {
    char ch = (char)nodemcu.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (dataIn.length() > 0) {
        Serial.print(F("[RECEIVE] Frame received: ")); Serial.println(dataIn);
        Parse_the_Data();
        uploadToFirebase();
      }
      dataIn = "";
    } else { dataIn += ch; }
  }
}

void Parse_the_Data() {
  StaticJsonBuffer<256> jsonBuffer;
  JsonObject& root = jsonBuffer.parseObject(dataIn);
  if (!root.success()) {
    Serial.println(F("[ERROR] JSON parse failed."));
    return;
  }

  temperature       = root["temperature"] | 0.0f;
  humidity          = root["humidity"] | 0.0f;
  battery_percentage = root["battery_percentage"] | 0.0f;
  rainsensorPercent  = root["rain_sensor_percentage"] | 0.0f;
  rainStatus = (rainsensorPercent >= 80.0f);

  if (rainsensorPercent >= 80.0 && seqType != SEQ_CLOSING) {
    if (motorAStatus || motorBStatus) {
      stopAllMotors();
      Serial.println(F("[MANUAL] Canceled by rain detection."));
    }
    startClosingSequence();
  }
  else if (rainsensorPercent < 60.0 && seqType != SEQ_OPENING) {
    if (motorAStatus || motorBStatus) {
      stopAllMotors();
      Serial.println(F("[MANUAL] Canceled by dry detection."));
    }
    startOpeningSequence();
  }
}

void pollControls() {
  if (!Firebase.ready() || !signupOK) return;

  // --- NEW, MORE STABLE LOGIC ---
  // Fetch each value individually to be more memory-friendly.
  
  bool heat1_val = last_heatFan1;
  if (Firebase.RTDB.getBool(&fbdo, "/iodry-controls/heatFan1Status")) {
    heat1_val = fbdo.to<bool>();
  }

  bool heat2_val = last_heatFan2;
  if (Firebase.RTDB.getBool(&fbdo, "/iodry-controls/heatFan2Status")) {
    heat2_val = fbdo.to<bool>();
  }

  bool retractable_val = last_retractableArm;
  if (Firebase.RTDB.getBool(&fbdo, "/iodry-controls/retractableArmStatus")) {
    retractable_val = fbdo.to<bool>();
  }

  bool slider_val = last_slider;
  if (Firebase.RTDB.getBool(&fbdo, "/iodry-controls/sliderStatus")) {
    slider_val = fbdo.to<bool>();
  }
  
  bool estop_val = emergencyStopActive;
  if (Firebase.RTDB.getBool(&fbdo, "/iodry-controls/emergencyStop")) {
    estop_val = fbdo.to<bool>();
  }
  emergencyStopActive = estop_val; // Update global E-Stop state


  // --- Apply controls based on fetched values ---

  if (heat1_val != last_heatFan1) {
    last_heatFan1 = heat1_val;
    digitalWrite(RELAY1_PIN, RELAY_IS_ACTIVE_HIGH ? (heat1_val ? HIGH : LOW) : (heat1_val ? LOW : HIGH));
    Serial.printf("[CTRL] Heat Fan 1 set to %s\n", heat1_val ? "ON" : "OFF");
  }
  if (heat2_val != last_heatFan2) {
    last_heatFan2 = heat2_val;
    digitalWrite(RELAY2_PIN, RELAY_IS_ACTIVE_HIGH ? (heat2_val ? HIGH : LOW) : (heat2_val ? LOW : HIGH));
    Serial.printf("[CTRL] Heat Fan 2 set to %s\n", heat2_val ? "ON" : "OFF");
  }

  if (retractable_val != last_retractableArm) {
    last_retractableArm = retractable_val;
    if (!seqActive()) {
      if (retractable_val) { motorB_forward(); Serial.println(F("[MANUAL] Retractable Arm OPENING (continuous)."));}
      else { motorB_reverse(); Serial.println(F("[MANUAL] Retractable Arm CLOSING (continuous).")); }
    } else { Serial.println(F("[MANUAL] Ignored Arm command, an auto sequence is active.")); }
  }

  if (slider_val != last_slider) {
    last_slider = slider_val;
    if (!seqActive()) {
      if (slider_val) { motorA_forward(); Serial.println(F("[MANUAL] Slider OPENING (continuous).")); }
      else { motorA_reverse(); Serial.println(F("[MANUAL] Slider CLOSING (continuous).")); }
    } else { Serial.println(F("[MANUAL] Ignored Slider command, an auto sequence is active.")); }
  }
}

// ---------------- Motor Sequence Handlers ----------------

void startClosingSequence() {
  seqType = SEQ_CLOSING;
  seqState = S_RAIN_CLOSE_SLIDER;
  seqStartMs = millis();
  motorA_reverse();
  Serial.println(F("[AUTO] Closing Sequence Started: Step 1/2 -> Slider Closing (90s)."));
}

void startOpeningSequence() {
  seqType = SEQ_OPENING;
  seqState = S_DRY_OPEN_ARM;
  seqStartMs = millis();
  motorB_forward();
  Serial.println(F("[AUTO] Opening Sequence Started: Step 1/2 -> Arm Opening (90s)."));
}

void processMotorSequence() {
  if (!seqActive()) return;
  unsigned long now = millis();
  switch (seqState) {
    case S_RAIN_CLOSE_SLIDER:
      if (now - seqStartMs >= AUTO_MOTOR_DURATION_MS) {
        motorA_stop();
        motorB_reverse();
        seqState = S_RAIN_CLOSE_ARM;
        seqStartMs = now;
        Serial.println(F("[AUTO] Step 2/2 -> Arm Closing (90s)."));
      }
      break;
    case S_RAIN_CLOSE_ARM:
      if (now - seqStartMs >= AUTO_MOTOR_DURATION_MS) {
        motorB_stop();
        seqState = S_IDLE;
        Serial.println(F("[AUTO] Closing sequence complete. Roof is now CLOSED."));
      }
      break;
    case S_DRY_OPEN_ARM:
      if (now - seqStartMs >= AUTO_MOTOR_DURATION_MS) {
        motorB_stop();
        motorA_forward();
        seqState = S_DRY_OPEN_SLIDER;
        seqStartMs = now;
        Serial.println(F("[AUTO] Step 2/2 -> Slider Opening (90s)."));
      }
      break;
    case S_DRY_OPEN_SLIDER:
      if (now - seqStartMs >= AUTO_MOTOR_DURATION_MS) {
        motorA_stop();
        seqState = S_IDLE;
        Serial.println(F("[AUTO] Opening sequence complete. Roof is now OPEN."));
      }
      break;
  }
}

// ---------------- Firebase and Utility Functions ----------------

void uploadToFirebase() {
  static unsigned long sendDataPrevMillis = 0;
  if (!Firebase.ready() || !signupOK) return;
  if (millis() - sendDataPrevMillis <= 5000) return;
  sendDataPrevMillis = millis();

  FirebaseJson json;
  json.set("temperature", temperature);
  json.set("humidity", humidity);
  json.set("rainsensorPercent", rainsensorPercent);
  json.set("battery_percentage", battery_percentage);
  json.set("rainStatus", rainStatus);
  json.set("motorAStatus", motorAStatus);
  json.set("motorBStatus", motorBStatus);
  json.set("Timestamp", isoTimestampUTC());

  if (!Firebase.RTDB.setJSON(&fbdo, "/iodry-latest_data/", &json)) {
    Serial.printf(" -> Latest upload FAIL: %s\n", fbdo.errorReason().c_str());
  }
}

void connectToWiFi() {
  Serial.printf("[WIFI] Connecting to SSID: %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start < 15000UL)) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WIFI] Connected!");
  } else {
    Serial.println("\n[WIFI] Connection failed.");
  }
}

void checkWiFiConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("[WIFI] Lost connection. Reconnecting..."));
    connectToWiFi();
  }
}

String isoTimestampUTC() {
  time_t now = time(nullptr);
  struct tm* tm_info = gmtime(&now);
  char buf[32];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", tm_info);
  return String(buf);
}

void time_code() {
  time_t now = time(nullptr);
  struct tm* timeinfo = localtime(&now);
  char timeBuffer[30];
  strftime(timeBuffer, sizeof(timeBuffer), "%Y-%m-%d %H:%M:%S", timeinfo);
  currentTimestamp = String(timeBuffer);
}