#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
// bu kodda eksı ve arti yok normal izolasyona bakiyor
// ---- Ana beyine (Teensy) UART1 hatti ----
// PA9  (TX1) -> Teensy RX4 (Serial4 RX)
// PA10 (RX1) -> Teensy TX4 (Serial4 TX)
// Paket formati (bkz. AnaBeyinTEENSY.ino izole_oku()):
//   "#voltaj,direncKOhm,izoleBit,alarmBit*\n"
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

const float A_SLOPE     = -0.018721f;
const float A_INTERCEPT =  1855.5412f;
const float K_SLOPE     =  8730995.3771f;
const float K_INTERCEPT = -2866768.9205f;
const float R0_OFFSET   =  532707.2004f;

const float R_ALARM_THRESHOLD = 10000.0f;

const uint32_t IZOLE_ADC_MIN = 1800;
const uint32_t IZOLE_ADC_MAX = 1900;

float filteredVoltage = 0.0f;
float filteredR       = 0.0f;
const float ALPHA_V   = 0.20f;
const float ALPHA_R   = 0.15f;

uint32_t readADCAverage(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) {
    sum += analogRead(pin);
    delayMicroseconds(30);
  }
  return sum / 32;
}

float calculateIsolationResistance(uint32_t adc_pa1, float V_bat) {
  if (V_bat < 10.0f) return 1100000.0f;

  float A = A_SLOPE * V_bat + A_INTERCEPT;
  float K = K_SLOPE * V_bat + K_INTERCEPT;

  float denom = (float)adc_pa1 - A;
  if (denom <= 1.0f) return 1100000.0f;

  float R_ohm = K / denom - R0_OFFSET;

  if (R_ohm < 0.0f)       return 1100000.0f;
  if (R_ohm > 1100000.0f) return 1100000.0f;

  return R_ohm;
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

  bool izole = (rawADC_PA1 >= IZOLE_ADC_MIN && rawADC_PA1 <= IZOLE_ADC_MAX);

  if (!izole) {
    float R_raw = calculateIsolationResistance(rawADC_PA1, filteredVoltage);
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
                 String(izole ? 1 : 0) + "," + String(alarm ? 1 : 0) + "*\n";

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

  display.setTextSize(2);
  display.setCursor(0, 20);
  display.print("V:");
  display.print(filteredVoltage, 1);
  display.print("V");

  display.setTextSize(1);
  display.setCursor(0, 42);
  if (izole) {
    display.print("Durum: IZOLE OK");
  } else if (alarm) {
    if ((millis() / 400) % 2 == 0) {
      display.print("!! ALARM: KACAK !!");
    }
  } else {
    display.print("Durum: Normal");
  }

  display.setTextSize(1);
  display.setCursor(0, 54);
  display.print("P0:");
  display.print(rawADC_PA0);
  display.print(" P1:");
  display.print(rawADC_PA1);

  display.display();
  delay(30);
}