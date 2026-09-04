#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---- Ana beyine (Teensy) UART1 hatti ----
// PA9  (TX1) -> Teensy RX4 (Serial4 RX)
// PA10 (RX1) -> Teensy TX4 (Serial4 TX)
// Paket formati (bkz. AnaBeyinTEENSY.ino izole_oku()):
//   "#voltaj,direncKOhm,izoleBit,alarmBit,pozitifBit*\n"
#define ANABEYIN_BAUD 115200

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

const int analogPinPA0 = PA0;
const int analogPinPA1 = PA1;
const int BUZZER_PIN   = PB8;
const int ROLE_PIN     = PB4;

const float VOLTAGE_DIVIDER_RATIO = 29.294653015f;

// POZİTİF hat kalibrasyonu (ADC > baseline)
const float P_A_SLOPE     = -0.018688f;
const float P_A_INTERCEPT =  1870.5389f;
const float P_K_SLOPE     =  8730970.8711f;
const float P_K_INTERCEPT = -2864986.1542f;
const float P_R0_OFFSET   =  532707.3389f;

// NEGATİF hat kalibrasyonu (ADC < baseline) — tablo verisiyle optimize edildi
const float N_A_SLOPE     = -0.020138f;
const float N_A_INTERCEPT =  1861.9721f;
const float N_K_SLOPE     =  8778139.6316f;
const float N_K_INTERCEPT =  3274822.4569f;
const float N_R0_OFFSET   =  536948.4761f;

const float R_ALARM_THRESHOLD = 10000.0f;

const uint32_t IZOLE_ADC_MIN = 1800;
const uint32_t IZOLE_ADC_MAX = 1900;
const float    BASELINE_ADC  = 1848.0f;

float filteredVoltage = 0.0f;
float filteredR       = 0.0f;
const float ALPHA_V   = 0.20f;
const float ALPHA_R   = 0.15f;

bool lastPozitif = false;  // polarite değişimini takip et

uint32_t readADCAverage(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) {
    sum += analogRead(pin);
    delayMicroseconds(30);
  }
  return sum / 32;
}

// Pozitif hat direnci
float calcResistancePositive(uint32_t adc, float V) {
  float A = P_A_SLOPE * V + P_A_INTERCEPT;
  float K = P_K_SLOPE * V + P_K_INTERCEPT;
  float denom = (float)adc - A;
  if (denom <= 1.0f) return 1100000.0f;
  float R = K / denom - P_R0_OFFSET;
  if (R > 1100000.0f) return 1100000.0f;
  if (R < 0.0f)       return 100.0f;   // Kalibrasyon altı → çok düşük R → alarm
  return R;
}

// Negatif hat direnci
float calcResistanceNegative(uint32_t adc, float V) {
  float A = N_A_SLOPE * V + N_A_INTERCEPT;
  float K = N_K_SLOPE * V + N_K_INTERCEPT;
  float denom = A - (float)adc;
  if (denom <= 1.0f) return 1100000.0f;
  float R = K / denom - N_R0_OFFSET;
  if (R > 1100000.0f) return 1100000.0f;
  if (R < 0.0f)       return 100.0f;   // Kalibrasyon altı → çok düşük R → alarm
  return R;
}

void setup() {
  Serial.begin(ANABEYIN_BAUD);   // USB uzerinden debug (Serial Monitor)
  Serial1.begin(ANABEYIN_BAUD);  // Ana beyine (Teensy Serial4) UART1 hatti

#if defined(analogReadResolution)
  analogReadResolution(12);
#endif

  pinMode(analogPinPA0, INPUT_ANALOG);
  pinMode(analogPinPA1, INPUT_ANALOG);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ROLE_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(ROLE_PIN,   LOW);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    for (;;);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 20);
  display.println("IZOLASYON IZLEME");
  display.setCursor(25, 34);
  display.println("Baslatiliyor...");
  display.setCursor(15, 48);
  display.println("UART1 -> Ana Beyin");
  display.display();
  delay(1000);
}

void loop() {
  uint32_t rawADC_PA0 = readADCAverage(analogPinPA0);
  uint32_t rawADC_PA1 = readADCAverage(analogPinPA1);

  float pinVoltagePA0 = ((float)rawADC_PA0 / 4095.0f) * 3.3f;
  float realVoltage   = pinVoltagePA0 * VOLTAGE_DIVIDER_RATIO;

  if (filteredVoltage < 0.1f) {
    filteredVoltage = realVoltage;
  } else {
    filteredVoltage = realVoltage * ALPHA_V + filteredVoltage * (1.0f - ALPHA_V);
  }

  // PA1 orta nokta: 1848 üstü = + hat, altı = - hat
  bool izole   = (rawADC_PA1 >= IZOLE_ADC_MIN && rawADC_PA1 <= IZOLE_ADC_MAX);
  bool pozitif = ((float)rawADC_PA1 > BASELINE_ADC);

  // Polarite değişince filteredR sıfırla (hızlı tepki)
  if (!izole && pozitif != lastPozitif) {
    filteredR = 0.0f;
  }
  lastPozitif = pozitif;

  if (!izole) {
    float R_raw = pozitif
                  ? calcResistancePositive(rawADC_PA1, filteredVoltage)
                  : calcResistanceNegative(rawADC_PA1, filteredVoltage);
    if (filteredR < 1.0f) {
      filteredR = R_raw;
    } else {
      filteredR = R_raw * ALPHA_R + filteredR * (1.0f - ALPHA_R);
    }
  }

  bool alarm = !izole && (filteredR < R_ALARM_THRESHOLD);

  // ---- Ana beyine UART1 uzerinden gonder, ayni paketi Serial Monitor'e de yaz ----
  float direncKOhm = izole ? 1100.0f : (filteredR / 1000.0f);
  String paket = "#" + String(filteredVoltage, 1) + "," + String(direncKOhm, 1) + "," +
                 String(izole ? 1 : 0) + "," + String(alarm ? 1 : 0) + "," +
                 String(pozitif ? 1 : 0) + "*\n";

  Serial1.print(paket);
  Serial.print("Gonderildi: ");
  Serial.print(paket);

  if (alarm) {
    bool bip = (millis() / 400) % 2 == 0;
    digitalWrite(BUZZER_PIN, bip ? HIGH : LOW);
    digitalWrite(ROLE_PIN,   bip ? HIGH : LOW);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(ROLE_PIN,   LOW);
  }

  display.clearDisplay();

  // ---- UART1 aktivite gostergesi (saga ust kose, gonderim oldukce yanip soner) ----
  display.setTextSize(1);
  display.setCursor(106, 0);
  if ((millis() / 150) % 2 == 0) {
    display.print("TX");
  }

  // Satır 1: Direnç (büyük)
  display.setTextSize(2);
  display.setCursor(0, 0);
  if (izole) {
    display.print(">1.1MOhm");
  } else if (alarm) {
    display.print("<10KOhm");
  } else if (filteredR >= 1000.0f) {
    display.print(filteredR / 1000.0f, 1);
    display.print("KOhm");
  } else {
    display.print((int)filteredR);
    display.print("Ohm");
  }

  // Satır 2: Gerilim (büyük)
  display.setTextSize(2);
  display.setCursor(0, 20);
  display.print("V:");
  display.print(filteredVoltage, 1);
  display.print("V");

  // Satır 3: Durum + Hat bilgisi
  display.setTextSize(1);
  display.setCursor(0, 42);
  if (izole) {
    display.print("Durum: IZOLE OK");
  } else if (alarm) {
    if ((millis() / 400) % 2 == 0) {
      display.print("!ALARM! ");
      display.print(pozitif ? "+ HAT" : "- HAT");
    }
  } else {
    display.print("Kacak: ");
    display.print(pozitif ? "+ HAT" : "- HAT");
  }

  // Satır 4: Ham ADC
  display.setTextSize(1);
  display.setCursor(0, 54);
  display.print("P0:");
  display.print(rawADC_PA0);
  display.print(" P1:");
  display.print(rawADC_PA1);

  display.display();
  delay(30);
}