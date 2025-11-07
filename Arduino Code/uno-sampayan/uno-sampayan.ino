#include <Wire.h>
#include <DHT.h>
#include <Adafruit_INA219.h>
#include <SoftwareSerial.h>
#include <ArduinoJson.h> // v5.13.2

// ---- DHT21 ----
#define DHTPIN   2
#define DHTTYPE  DHT21
DHT dht(DHTPIN, DHTTYPE);

// ---- Rain (Analog) ----
#define RAIN_PIN A0
const bool WET_IS_LOW = true;   // most modules: lower raw = wetter
const int  DRY_RAW_REF = 900;   // calibrate from your dry reading
const int  WET_RAW_REF = 250;   // calibrate from your wet reading

// ---- INA219 ----
Adafruit_INA219 ina219(0x40);
bool INA_OK = false;

// ---- Link to ESP8266 via SoftwareSerial ----
// UNO D5 (TX) -> ESP8266 D6 (GPIO12 RX) through voltage divider (5V->3.3V)
// UNO D6 (RX) <- ESP8266 D5 (GPIO14 TX) direct (3.3V safe for UNO input)
#define ESP_TX_PIN 5   // UNO TX to ESP
#define ESP_RX_PIN 6   // UNO RX from ESP
SoftwareSerial espSS(ESP_RX_PIN, ESP_TX_PIN); // RX, TX

// ---- Timing ----
const uint32_t SEND_PERIOD_MS = 2000;
uint32_t lastSend = 0;

// ---- Battery % via OCV map (12V SLA @ 25°C) ----
const float R_INTERNAL = 0.020f; // 20 mΩ, tune for your pack/wiring
const uint8_t SOC_POINTS = 11;
const float   V_OCV_25C[SOC_POINTS] = {12.73,12.62,12.50,12.42,12.32,12.20,12.06,11.90,11.75,11.58,10.50};
const uint8_t SOC_PCT[SOC_POINTS]   = {100,    90,   80,   70,   60,   50,   40,   30,   20,   10,    0};

static inline int readRainRawAvg(uint8_t n=10){
  long s=0; for(uint8_t i=0;i<n;i++){ s+=analogRead(RAIN_PIN); delay(2); } return (int)(s/n);
}
static inline int toWetPct(int raw){
  int norm = WET_IS_LOW ? (1023 - raw) : raw;
  long p = map(norm,(1023-DRY_RAW_REF),(1023-WET_RAW_REF),0,100);
  if(p<0) p=0; if(p>100) p=100; return (int)p;
}
static inline float adjustTo25C(float v, float tC){ return v - (tC - 25.0f) * 0.012f; } // ~-12mV/°C for 12V pack
static inline float socFromV25(float v25){
  if (v25 >= V_OCV_25C[0]) return 100.0f;
  if (v25 <= V_OCV_25C[SOC_POINTS-1]) return 0.0f;
  for (uint8_t i=0;i<SOC_POINTS-1;i++){
    float hi=V_OCV_25C[i], lo=V_OCV_25C[i+1];
    if (v25<=hi && v25>=lo){
      float f=(v25-lo)/(hi-lo);
      float s=SOC_PCT[i+1]+f*(SOC_PCT[i]-SOC_PCT[i+1]);
      if (s<0) s=0; if (s>100) s=100;
      return s;
    }
  }
  return 0.0f;
}

void setup(){
  Serial.begin(115200);
  dht.begin();
  analogReference(DEFAULT);

  Wire.begin();
  INA_OK = ina219.begin();
  if (INA_OK) {
    ina219.setCalibration_32V_2A();
    Serial.println(F("INA219 OK"));
  } else {
    Serial.println(F("INA219 NOT FOUND"));
  }

  espSS.begin(9600);
  Serial.println(F("UNO sender ready (JSON @9600 to ESP8266)"));
}

void loop(){
  uint32_t now = millis();
  if (now - lastSend < SEND_PERIOD_MS) { delay(2); return; }
  lastSend = now;

  // --- Read DHT21 ---
  float humidity = dht.readHumidity();
  float temperature = dht.readTemperature(); // °C
  bool dhtOK = !(isnan(humidity) || isnan(temperature));
  if (!dhtOK) { // graceful fallback
    humidity = -1;
    temperature = 25.0f;
  }

  // --- Read Rain -> percentage ---
  int rainRaw = readRainRawAvg(10);
  int rain_sensor_percentage = toWetPct(rainRaw);

  // --- Read INA219 and compute battery % ---
  float battery_percentage = -1.0f;
  if (INA_OK) {
    float busV     = ina219.getBusVoltage_V();
    float shunt_mV = ina219.getShuntVoltage_mV();
    float currentA = ina219.getCurrent_mA() / 1000.0f; // A
    float loadV    = busV + (shunt_mV / 1000.0f);      // terminal V

    // Estimate OCV and temp-adjust to 25C
    float vOCV = loadV + currentA * R_INTERNAL;
    float v25  = adjustTo25C(vOCV, temperature);
    battery_percentage = socFromV25(v25);
  }

  // --- Build minimal JSON (ArduinoJson v5.13.2) ---
  StaticJsonBuffer<256> jb;
  JsonObject& root = jb.createObject();
  root["temperature"]           = temperature;
  root["humidity"]              = humidity;
  root["battery_percentage"]    = battery_percentage;
  root["rain_sensor_percentage"]= rain_sensor_percentage;

  // Send to ESP8266 (newline-delimited JSON)
  root.printTo(espSS);
  espSS.println();

  // Echo to USB for debug
  root.printTo(Serial);
  Serial.println();
}
