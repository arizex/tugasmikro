#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ===================== PIN =====================
#define PIN_DS18B20    4
#define PIN_TRIG       5
#define PIN_ECHO       18
#define PIN_BUZZER     23
#define PIN_TDS        34
#define PIN_TURBIDITY  35
#define SDA_PIN        21
#define SCL_PIN        22

#define BUZZER_CH      0
#define BUZZER_FREQ    1000
#define BUZZER_RES     8

// ============== SETTING TANDON =================
#define TINGGI_TANDON_CM   35.0f  // jarak sensor ke dasar wadah (cm)
#define OFFSET_SENSOR_CM    0.0f

// ============== BATAS ALERT ====================
#define LEVEL_MIN_PCT    30.0f   // alert jika level air < 30%
#define TDS_MAX_PPM     500.0f   // alert jika TDS > 500 ppm
#define TURB_MAX_NTU    300.0f   // alert jika kekeruhan > 300 NTU

// ===============================================

LiquidCrystal_I2C lcd(0x27, 16, 2);

OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);

float suhu        = 28.0f;
float jarakCm     = 0;
float levelPct    = 0;
float tdsPpm      = 0;
float turbNTU     = 0;

bool alertLevel   = false;
bool alertTDS     = false;
bool alertTurb    = false;

uint8_t  halamanLCD    = 0;
unsigned long tLCD     = 0;
unsigned long tSensor  = 0;
unsigned long tBuzzer  = 0;

// =============================================
float bacaJarak() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (dur == 0) return -1;
  return dur * 0.034f / 2.0f;
}

float bacaTDS(float temp) {
  if (temp <= 0.0f) temp = 28.0f; // fallback jika sensor suhu tidak ada
  long raw = 0;
  for (int i = 0; i < 10; i++) { raw += analogRead(PIN_TDS); delay(5); }
  raw /= 10;
  float volt = raw / 4095.0f * 3.3f;
  float koef = 1.0f + 0.02f * (temp - 25.0f);
  float vKomp = volt / koef;
  float tds = (133.42f * pow(vKomp, 3) - 255.86f * pow(vKomp, 2) + 857.39f * vKomp) * 0.5f;
  return max(0.0f, tds);
}

float bacaTurbidity() {
  long raw = 0;
  for (int i = 0; i < 10; i++) { raw += analogRead(PIN_TURBIDITY); delay(5); }
  raw /= 10;
  float volt = raw / 4095.0f * 3.3f;
  float ntu = (1.0f - (volt / 3.0f)) * 3000.0f;
  return constrain(ntu, 0.0f, 3000.0f);
}

void cekAlert() {
  alertLevel = (levelPct < LEVEL_MIN_PCT);
  alertTDS   = (tdsPpm  > TDS_MAX_PPM);
  alertTurb  = (turbNTU > TURB_MAX_NTU);

  bool adaAlert = alertLevel || alertTDS || alertTurb;
  if (adaAlert && millis() - tBuzzer >= 2000) {
    tBuzzer = millis();
    ledcWriteTone(BUZZER_CH, BUZZER_FREQ);
    delay(300);
    ledcWriteTone(BUZZER_CH, 0);
  }
  if (!adaAlert) {
    ledcWriteTone(BUZZER_CH, 0);
  }
}

void printSerial() {
  Serial.println("----------------------------------------");
  Serial.printf("Suhu      : %.1f C\n",        suhu);
  Serial.printf("Level Air : %.1f%% (%.1f cm)\n", levelPct, jarakCm);
  Serial.printf("TDS       : %.0f ppm\n",      tdsPpm);
  Serial.printf("Kekeruhan : %.0f NTU\n",      turbNTU);
  if (alertLevel) Serial.println("[!] Level air rendah!");
  if (alertTDS)   Serial.println("[!] TDS terlalu tinggi!");
  if (alertTurb)  Serial.println("[!] Air keruh!");
}

void updateLCD() {
  if (millis() - tLCD < 3000) return;
  tLCD = millis();
  halamanLCD = (halamanLCD + 1) % 3;

  char b0[17], b1[17];

  switch (halamanLCD) {
    case 0:
      snprintf(b0, 17, "Suhu : %5.1f C  ", suhu);
      snprintf(b1, 17, "Level: %4.0f%%  %s ", levelPct, alertLevel ? "!" : " ");
      break;
    case 1:
      snprintf(b0, 17, "TDS  : %5.0fppm  ", tdsPpm);
      snprintf(b1, 17, "Keruh: %5.0fNTU  ", turbNTU);
      break;
    case 2:
      snprintf(b0, 17, "Jarak: %5.1f cm  ", jarakCm);
      bool anyAlert = alertLevel || alertTDS || alertTurb;
      snprintf(b1, 17, "Status: %s      ", anyAlert ? "ALERT!" : "NORMAL");
      break;
  }

  lcd.setCursor(0, 0); lcd.print(b0);
  lcd.setCursor(0, 1); lcd.print(b1);
}

// =============================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== SmartTandon Air v1.0 ===");

  Wire.begin(SDA_PIN, SCL_PIN);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("SmartTandon v1.0");
  lcd.setCursor(0, 1); lcd.print("  Menginisialisasi");

  analogSetAttenuation(ADC_11db);

  ds18b20.begin();

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  ledcSetup(BUZZER_CH, BUZZER_FREQ, BUZZER_RES);
  ledcAttachPin(PIN_BUZZER, BUZZER_CH);
  ledcWriteTone(BUZZER_CH, 0);

  delay(2000);
  lcd.clear();
  Serial.println("Sistem siap!\n");
}

void loop() {
  if (millis() - tSensor >= 2000) {
    tSensor = millis();

    // Suhu
    ds18b20.requestTemperatures();
    float s = ds18b20.getTempCByIndex(0);
    if (s != DEVICE_DISCONNECTED_C && s != 85.0f) suhu = s;

    // Level air
    float jarak = bacaJarak();
    if (jarak > 0) {
      jarakCm  = jarak;
      float tinggiAir = TINGGI_TANDON_CM - jarak + OFFSET_SENSOR_CM;
      levelPct = constrain(tinggiAir / TINGGI_TANDON_CM * 100.0f, 0.0f, 100.0f);
    }

    // TDS & Turbidity
    tdsPpm  = bacaTDS(suhu);
    turbNTU = bacaTurbidity();

    cekAlert();
    printSerial();
  }

  updateLCD();
}
