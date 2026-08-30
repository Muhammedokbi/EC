// ====================================================================
// SICAKLIK OKUMA VE TEENSY'YE GONDERME - Raspberry Pi Pico
// Arduino IDE (arduino-pico core - Earle Philhower)
// ====================================================================
// Pin plani:
//   GP0 -> DS18B20 KABIN
//   GP1 -> DS18B20 LM (Sol Motor)
//   GP2 -> DS18B20 LM SURUCU
//   GP3 -> DS18B20 BAGAJ
//   GP4 -> DS18B20 RM (Sag Motor)
//   GP5 -> DS18B20 RM SURUCU
//   GP6 -> DS18B20 BATARYA 1
//   GP7 -> DS18B20 BATARYA 2
//   GP8 -> DS18B20 BATARYA 3
//   GP16 (TX) -> Teensy pin 34 (RX8)
//   GP17 (RX) -> Teensy pin 35 (TX8)
//   GND       -> Teensy GND (ORTAK TOPRAK SART!)
//
// Her DS18B20 kendi pininde TEK BASINA oldugu icin adres bulmaya gerek yok.
// Her pinin DATA bacagi ile 3.3V arasina 4.7k ohm pull-up direnc gerekir.
//
// Kutuphaneler (Library Manager'dan kur):
//   - OneWire (Paul Stoffregen)
//   - DallasTemperature (Miles Burton)
// ====================================================================
#include <OneWire.h>
#include <DallasTemperature.h>

// ---- 9 ayri OneWire hatti (her sensor kendi pininde tek basina) ----
OneWire owKabin(0);
OneWire owLM(1);
OneWire owLMSurucu(2);
OneWire owBagaj(3);
OneWire owRM(4);
OneWire owRMSurucu(5);
OneWire owBat1(6);
OneWire owBat2(7);
OneWire owBat3(8);

DallasTemperature sKabin(&owKabin);
DallasTemperature sLM(&owLM);
DallasTemperature sLMSurucu(&owLMSurucu);
DallasTemperature sBagaj(&owBagaj);
DallasTemperature sRM(&owRM);
DallasTemperature sRMSurucu(&owRMSurucu);
DallasTemperature sBat1(&owBat1);
DallasTemperature sBat2(&owBat2);
DallasTemperature sBat3(&owBat3);

// ---- Teensy'ye giden UART hatti: GP16=TX, GP17=RX ----
// Arduino Mbed OS RP2040 core'da ozel pinli UART soyle olusturulur:
UART teensyUART(16, 17, NC, NC);  // TX=GP16, RX=GP17

unsigned long sonOkumaMs = 0;
const unsigned long OKUMA_ARALIGI_MS = 1000;

int okuVeDondur(DallasTemperature &sensor) {
  sensor.requestTemperatures();
  float t = sensor.getTempCByIndex(0);
  if (t == DEVICE_DISCONNECTED_C || t < -50 || t > 125) {
    return -127;
  }
  return (int)t;
}

void setup() {
  Serial.begin(115200); // USB uzerinden debug (Arduino IDE Serial Monitor)
  pinMode(LED_BUILTIN, OUTPUT);  // EKSIKTI - LED pini OUTPUT olarak ayarlandi

  // Teensy'ye baglanan UART'i baslat
  teensyUART.begin(115200);

  sKabin.begin();
  sLM.begin();
  sLMSurucu.begin();
  sBagaj.begin();
  sRM.begin();
  sRMSurucu.begin();
  sBat1.begin();
  sBat2.begin();
  sBat3.begin();

  Serial.println("Pico sicaklik gonderici basladi.");
}

void loop() {
  if (millis() - sonOkumaMs >= OKUMA_ARALIGI_MS) {
    sonOkumaMs = millis();

    int kabin      = okuVeDondur(sKabin);
    int lm         = okuVeDondur(sLM);
    int lm_surucu  = okuVeDondur(sLMSurucu);
    int bagaj      = okuVeDondur(sBagaj);
    int rm         = okuVeDondur(sRM);
    int rm_surucu  = okuVeDondur(sRMSurucu);
    int bat1       = okuVeDondur(sBat1);
    int bat2       = okuVeDondur(sBat2);
    int bat3       = okuVeDondur(sBat3);

    String paket = "#" + String(kabin) + "," + String(lm) + "," + String(lm_surucu) + "," +
                   String(bagaj) + "," + String(rm) + "," + String(rm_surucu) + "," +
                   String(bat1) + "," + String(bat2) + "," + String(bat3) + "*\n";

    teensyUART.print(paket);    // Teensy'ye gonder
    Serial.print("Gonderildi: "); Serial.print(paket);

    // Dahili LED (GP25) - her gonderimde yanip sonsun
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(LED_BUILTIN, LOW);
  }
}
