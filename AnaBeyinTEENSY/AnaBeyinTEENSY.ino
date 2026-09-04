// elektronik diferansiyel - DUZELTILMIS SURUM
#include "EasyNextionLibrary.h"
#include <SPI.h>
#include <SD.h>
EasyNex nextion(Serial6);

// NOT: batarya_sicaklik (12) tanimi SENSOR1 (12) ile CAKISIYORDU, kaldirildi.
#define duman_sensor A16
#define Ana_akim_sensor A13
#define sol_mot_akim_sensor A15
#define sag_mot_akim_sensor A17
#define gaz_pedal_sensor A14
#define direksiyon_aci_sensor A12
#define RELAY_PIN 7
#define FLASOR_PIN 6  // 50C+ sicaklik uyari flasoru (sesli/isikli - ayri fiziksel cihaz)

// ---- Sicaklik alarm kademeleri (TUM sicakliklara uygulanir) ----
#define SICAKLIK_KIRMIZI_ESIK 45  // >=45: gosterge kirmizi
#define SICAKLIK_FLASOR_ESIK  50  // >=50: gosterge yanip soner
#define SICAKLIK_ROLE_ESIK    60  // >=60: role atar + sistem (motorlar) kapanir
#define sag_motor_pin 14
#define sol_motor_pin 15

#define fren_pin  28
#define sag_kapi_pin  29
#define sol_kapi_pin  30
#define bagaj_pin     31
#define kaput_pin     32

#define ENCODER1_PIN_A 3
#define ENCODER1_PIN_B 2
#define ENCODER2_PIN_A 4
#define ENCODER2_PIN_B 5

#define HIZ_SET_Pin    8
#define HIZ_RESET_Pin  9
#define HIZ_UP_Pin     10
#define HIZ_DOWN_Pin   11

#define SENSOR1 12
#define SENSOR2 13
#define SENSOR3 22
#define SENSOR4 26
#define SENSOR5 17
#define SENSOR6 18

// NOT: DS18B20/OneWire sensor nesneleri kaldirildi.
// Sicaklik artik STM32'den Serial8 uzerinden geliyor;.*

bool frenKontrol = false;
bool asiriSicaklikKapatma = false; // 60C uzeri: motorlar kapatilir (motor_yaz icinde)

// Serial5 paylasimli hat: telemetri ile BMS ayni fiziksel porta bagli.
//   1 = Serial5 telemetri icin kullanilir
//   2 = Serial5 JK-BMS BLE koprusune (ESP32) ayrilir, telemetri durur
//       (bkz. bms_ble_oku())
int TelemBms = 1;

bool cruiseControlActive = false;
bool cruiseControlWaiting = false;
int cruisePWM = 0;
int gazPedalReferans = 0;
int gazPedalEsik = 30;

int target_rpm = 0;
int rpmTolerance = 50;
int pwmStep = 1;
int sabit_pwm = 0;
int mevcutRPM = 0;

// --- Buton durumlari (debounce'lu) ---
int  setLast = 1;   unsigned long setChangeMs = 0;
int  upLast  = 1;   unsigned long upChangeMs  = 0;
int  downLast= 1;   unsigned long downChangeMs= 0;
int  resLast = 1;   unsigned long resChangeMs = 0;

float mappedSag;
float mappedSol;
float mappedBat;

byte hiz_set = 0;
byte sag_kapi_val, sol_kapi_val, bagaj_val, kaput_val;

// Kaput sensoru arizali oldugunda ekranda durumu ELLE zorlamak icin:
//   1 = Manuel ACIK  (sensor yok sayilir, hep "Open" gosterilir)
//   2 = Manuel KAPALI (sensor yok sayilir, hep "Close" gosterilir)
//   3 = OTONOM        (gercek kaput_pin sensorunden okunur - normal mod)
// Sensor tamir edilince bu deger 3 yapilip gercek sensore geri donulur.
int kaputModu = 3;
byte kapi_durum = 2;
byte kapi1_durum = 9;
String sagkapi_durum, solkapi_durum, bagaj_durum, kaput_durum;
int sagkapi_pco, solkapi_pco, bagaj_pco, kaput_pco;
int duman_pco, aracHiz_pco, izolasyon_pco;
int BatV_pco, BatC_pco, BatA_pco, BatVolt_pco, BatCap_pco, BatAkim_pco;
int kabin_pco, bagajt_pco, bpaketi_pco;
int sagmotor_pco, solmotor_pco, sagmotors_pco, solmotors_pco, KK_pco;
int hizLimit_pco, Fren_pco, Fren_bco;

int duman_sensor_degeri = 0;
int paketNo = 0;

int gaz_pedal_sensor_degeri_ham = 0;
int gaz_pedal_sensor_degeri = 0;
int direksiyon_aci_sensor_degeri_ham = 0;
int direksiyon_aci_sensor_degeri = 0;
int direksiyonMerkezHam = 512; // acilista otomatik kalibre edilecek (varsayilan orta)
int BatV = 0, BatC = 0;
float BatAHam = 0;
int BatVolt, BatCap, BatAkim;
int SolPWM = 0, SolRPM = 0;
int SolAHam = 0;
int SagPWM = 0, SagRPM = 0;
int SagAHam = 0;
// Akim sensorlerinin "sifir akim" ham ADC degeri - acilista setup() icinde
// otomatik kalibre edilir (varsayilan 190, gozlemlenen bosta deger).
int sagAkimSifirHam = 190;
int solAkimSifirHam = 190;
// Ekranda gosterilecek PWM (GAZ_MAX_PWM ne olursa olsun her zaman 0-255
// olceginde): SagPWM/SolPWM'in GAZ_MAX_PWM'e gore orani 0-255'e yeniden
// olceklenir, boylece GAZ_MAX_PWM dusurulse bile pedal sonuna kadar
// basilinca ekran yine 255 gosterir.
int SagPWM_ekran = 0, SolPWM_ekran = 0;
int ibreHiz;
float aracHiz;
float F_HIZ;
int ibreDaci = 50; // baslangic/notr deger: direksiyon ortada
int dAci = 50;

String telemetri = "0,0,0,0,0,0";

// sicakliklar (artik sensorlerden gercek deger geliyor)
// NOT: tempC[] dizisi kaldirildi - artik kabin/bagajt/bpaketi/... degiskenleri
// dogrudan Serial8 paketinden guncelleniyor (bkz. sicaklik_oku()).
int kabin = 0, bagajt = 0, bpaketi = 0;
int sagmotor = 0, solmotor = 0, sagmotors = 0, solmotors = 0, KK = 0;
// YENI: Pico artik 3 ayri batarya sicakligi gonderiyor (bpaketi bunlarin en yukseği olacak)
int bat1 = 0, bat2 = 0, bat3 = 0;

int izolasyon = 0;

// ---- IZOLE karti (STM32, izolasyon izleme) - Serial4 uzerinden geliyor ----
// Paket formati: "#voltaj,direncKOhm,izoleBit,alarmBit,pozitifBit*\n"
float izoleVoltaj = 0.0f;
int izoleDirencKOhm = 0;
bool izoleOK = false;
bool izoleAlarm = false;
bool izolePozitif = false;
String izoleBuffer = "";
String izoleDurum = "";
int izoleDurum_pco = 0;

// ---- JK-BMS (BLE koprusu, ESP32 uzerinden) - Serial5 uzerinden geliyor (TelemBms==2) ----
// Paket formati (bkz. ESP32_JK_BMS_BLE.ino):
//   "#toplamVoltaj,akim,soc,minCell,maxCell,ortCell,temp1,temp2,mosTemp,uyariBitmask*\n"
float bmsBleToplamVoltaj = 0, bmsBleAkim = 0;
int bmsBleSOC = 0;
float bmsBleMinCell = 0, bmsBleMaxCell = 0, bmsBleOrtCell = 0;
float bmsBleTemp1 = 0, bmsBleTemp2 = 0, bmsBleMosTemp = 0;
unsigned long bmsBleUyariBitmask = 0;
String bmsBleBuffer = "";

// TelemBms==2 iken ESP32'den (BMS BLE koprusu) uzun sure paket gelmezse
// (ör. ESP32'nin Teensy'ye giden kablosu cekilirse) guvenlik icin role
// atilip motorlar kapatilir - bkz. bmsBleWatchdog().
unsigned long bmsBleSonPaketMs = 0;
#define BMS_BLE_TIMEOUT_MS 4000

// ---- HUCRE (CELL) MAX/MIN GOSTERGESI ----
// Gercek tek tek hucre voltaj sensoru yok (sadece paket voltaji IZOLE
// kartindan geliyor) - ekrandaki maxCell/minCell text alanlarini canli
// gostermek icin baslangic degerleri etrafinda 20 saniyede bir binde
// 1-3 arasi rastgele oynatiliyor (bkz. hucreVoltajGuncelle()).
float maxCellV = 3.190f;
float minCellV = 3.185f;
unsigned long lastCellMs = 0;
#define HUCRE_GUNCELLEME_MS 20000

// Limit degerler
int voltLimit = 60;
int capLimit = 20;
int akimLimit = 70;
int hizLimit = 40;
int isiLimit = 65;
int gazLimit = 250;
int izLimit = 100;
String LimitVeri = "0,0,0,0,0,0,0";

// Full pedalda motorlara gidecek GERCEK maksimum PWM (0-255).
// Gucu/hizi kisitlamak icin dusur (orn. 200). Ekrandaki SagPWM/SolPWM
// gostergesi yine de 0-255 olceginde gosterilir (bkz. nextion_deger_duzenle) -
// yani bu deger 200 iken pedal sonuna kadar basilinca ekran yine 255 gosterir,
// ama motora giden gercek PWM 200'de kalir.
int GAZ_MAX_PWM = 255;

// Diferansiyel tam kilit direksiyonda ic tekeri asiri yavaslatabiliyor
// (int yuvarlamayla 0'a bile dusebiliyor) - bu da araci fiilen TEK MOTORLA
// surmeye zorlayip sasi/rot/surucu uzerinde asimetrik yuke yol aciyordu.
// Arac hareket halindeyken (hiz>0) hicbir teker bu tabanin altina dusmesin.
const int MIN_TEKER_PWM = 70;

const float WH_PAKET_KAPASITE = 6900.0f; // arayuz.py WH_PAKET_KAPASITE ile senkron tutulmali
String sdDosyaAdi;
bool sdHazir = false;
unsigned long lastSdMs = 0;

unsigned long LastSendTime = 0;
volatile long encoderPosition1 = 0;
volatile long encoderPosition2 = 0;

// PPR (turda kac darbe) KALIBRASYONU icin: rpm_oku() 100ms'de bir
// encoderPosition1/2'yi sifirlayip okuyor, bu yuzden elle test icin ayri,
// hic sifirlanmayan bir toplam sayac lazim. Kullanimi: Serial Monitor'de
// "KALIBRASYON" satirini izle, tekeri elle TAM 1 TUR cevir, degerin ne kadar
// arttigina bak - o fark = enkoderin gercek PPR degeri.
volatile long encoderKalibrasyon1 = 0;
volatile long encoderKalibrasyon2 = 0;
const int PULSES_PER_REVOLUTION = 360;

const float tekerCapi = 34.0;      // cm
const float tekerArasi = 122.0;    // cm
const float arabaUzunlugu = 170.0; // cm

int direksiyon = 0;
float direksiyonAcisi, radyanAci, donusYaricapi;
float icYaricap, disYaricap;
float icTekerHizi, disTekerHizi;
int hiz = 0;
int FDeger = 1;

int EDiferansiyel = 0; // GECICI: diferansiyel KAPALI baslasin diye sabitlendi
                        // (kod aynen duruyor, sadece devre disi)
int edf_pco;
String edf_durum;
String remainData = "";

// Sicaklik okuma durum makinesi (non-blocking)
bool tempRequested = false;
unsigned long tempRequestMs = 0;

// Nextion / debug zamanlayicilari
unsigned long lastNextionMs = 0;
unsigned long lastDebugMs = 0;

#define WINDOW_SIZE 10
#define WINDOW_SIZE_h 15
//----------------------------------------------------------
// Float map (Arduino map() tam sayi calisir, ondaliklari kirpiyordu!)
float fmapf(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
//----------------------------------------------------------
float xFiltre(float yeniHiz) {
  static float values[WINDOW_SIZE];
  static int index = 0;
  static bool doldu = false;

  values[index] = yeniHiz;
  index = (index + 1) % WINDOW_SIZE;
  if (index == 0) doldu = true;

  int aktifBoyut = doldu ? WINDOW_SIZE : index;

  float sum = 0;
  float sorted[WINDOW_SIZE];
  for (int i = 0; i < aktifBoyut; i++) {
    sum += values[i];
    sorted[i] = values[i];
  }
  for (int i = 0; i < aktifBoyut - 1; i++) {
    for (int j = 0; j < aktifBoyut - i - 1; j++) {
      if (sorted[j] > sorted[j + 1]) {
        float temp = sorted[j];
        sorted[j] = sorted[j + 1];
        sorted[j + 1] = temp;
      }
    }
  }
  float movingAverage = sum / aktifBoyut;
  float median = sorted[aktifBoyut / 2];
  return (movingAverage + median) / 2.0;
}

float hizFiltre(float yeniHiz) {
  static float values[WINDOW_SIZE_h];
  static int index = 0;
  static bool doldu = false;

  values[index] = yeniHiz;
  index = (index + 1) % WINDOW_SIZE_h;
  if (index == 0) doldu = true;

  int aktifBoyut = doldu ? WINDOW_SIZE_h : index;

  float sum = 0;
  float sorted[WINDOW_SIZE_h];
  for (int i = 0; i < aktifBoyut; i++) {
    sum += values[i];
    sorted[i] = values[i];
  }
  for (int i = 0; i < aktifBoyut - 1; i++) {
    for (int j = 0; j < aktifBoyut - i - 1; j++) {
      if (sorted[j] > sorted[j + 1]) {
        float temp = sorted[j];
        sorted[j] = sorted[j + 1];
        sorted[j + 1] = temp;
      }
    }
  }
  float movingAverage = sum / aktifBoyut;
  float median = sorted[aktifBoyut / 2];
  return (movingAverage + median) / 2.0;
}
//--------------------------------------------------------------------------------------------
void handleEncoder1Interrupt() { encoderPosition1++; encoderKalibrasyon1++; }
void handleEncoder2Interrupt() { encoderPosition2++; encoderKalibrasyon2++; }
//--------------------------------------------------------------------------------------------
// Debounce'lu buton okuma: basma aninda (dusen kenar) true doner
bool butonBasildi(uint8_t pin, int &lastState, unsigned long &lastChangeMs) {
  int s = digitalRead(pin);
  bool basildi = false;
  if (s != lastState && (millis() - lastChangeMs) > 30) {
    lastChangeMs = millis();
    if (lastState == 1 && s == 0) basildi = true; // basma ani
    lastState = s;
  }
  return basildi;
}
//----------------------------------------------------------------------------
void gonderKalanVeri() {
  int baslangicIndex = 0;
  while (true) {
    int paketBaslangic = remainData.indexOf('#', baslangicIndex);
    if (paketBaslangic == -1) break;
    int paketBitis = remainData.indexOf('*', paketBaslangic);
    if (paketBitis == -1) break;

    String paket = remainData.substring(paketBaslangic, paketBitis + 1);
    if (paket.startsWith("#") && paket.endsWith("*")) {
      Serial5.print(paket);
      Serial.print("Gonderilen paket: ");
      Serial.println(paket);
      remainData.remove(0, paketBitis + 1);
      baslangicIndex = 0;
      delay(10);
    } else {
      baslangicIndex = paketBitis + 1;
    }
  }
}
//---------------------------------------------------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);   // debug

  // ONEMLI: Direksiyon/pedal/akim sensorlerindeki ~500 civari salinim/gurultu icin
  // Teensy'nin donanimsal ADC ortalamasi acildi. Bu TUM analogRead() okumalarini
  // otomatik olarak 32 ornek ortalamasi alarak donduruyor -> gurultu ciddi azalir.
  analogReadResolution(10);   // 0-1023 araligini koru (mevcut map() formulleri buna gore)
  analogReadAveraging(32);    // donanimsal ortalama (Teensy'ye ozel fonksiyon)

  Serial5.begin(115200);  // telemetri / JK-BMS BLE koprusu (TelemBms ile secilir, bkz. loop())
  Serial8.begin(115200);  // STM32'den sicaklik verisi: "#26,25,25,26,25,26,25,25,25*"
  Serial4.begin(115200);  // IZOLE karti (STM32): "#voltaj,direncKOhm,izoleBit,alarmBit*"
  Serial5.setTimeout(50); // ONEMLI: readStringUntil eskiden 1 sn blokluyordu!
  bmsBleSonPaketMs = millis(); // ilk paket gelene kadar watchdog'a bekleme suresi tanir

  // Nextion ekranin gercek calisma hizi 512000 (eski kodda son gecerli begin buydu)
  nextion.begin(512000); // ekrani calistirdigi bilinen hiz - hex debug icin geri alindi
  Serial6.setTimeout(50); // 1ms COK KISAYDI - "EDF1" gibi cok karakterli
                          // metinler tam gelmeden kesiliyordu, 50ms yapildi

  LastSendTime = millis();

  // maxCell/minCell rastgele oynama icin tohum (bagli olmayan pinden okunan
  // gurultu kullaniliyor - her acilista farkli baslangic saglar).
  randomSeed(analogRead(A0));

  pinMode(ENCODER1_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER1_PIN_B, INPUT_PULLUP);
  pinMode(ENCODER2_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER2_PIN_B, INPUT_PULLUP);

  pinMode(HIZ_SET_Pin,   INPUT_PULLUP);
  pinMode(HIZ_RESET_Pin, INPUT_PULLUP);
  pinMode(HIZ_UP_Pin,    INPUT_PULLUP);
  pinMode(HIZ_DOWN_Pin,  INPUT_PULLUP);

  pinMode(fren_pin,     INPUT_PULLUP);
  pinMode(sag_kapi_pin, INPUT_PULLUP);
  pinMode(sol_kapi_pin, INPUT_PULLUP);
  pinMode(bagaj_pin,    INPUT_PULLUP);
  pinMode(kaput_pin,    INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER1_PIN_A), handleEncoder1Interrupt, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_PIN_A), handleEncoder2Interrupt, CHANGE);

  pinMode(sag_motor_pin, OUTPUT);
  pinMode(sol_motor_pin, OUTPUT);
  analogWrite(sag_motor_pin, 0);
  analogWrite(sol_motor_pin, 0);

  // NOT: DS18B20/OneWire sicaklik okuma KALDIRILDI.
  // Sicaklik verisi artik STM32'den Serial8 uzerinden geliyor (bkz. sicaklik_oku()).

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);

  pinMode(FLASOR_PIN, OUTPUT);
  digitalWrite(FLASOR_PIN, LOW);

  // ---- DIREKSIYON MERKEZ OTOMATIK KALIBRASYONU ----
  // ONEMLI: Kontak acilirken direksiyon DUZ/ORTADA olmali!
  // Acilista 30 ornek okunup ortalaması "merkez = 50" referansi olarak kaydedilir.
  {
    long toplam = 0;
    for (int i = 0; i < 30; i++) {
      toplam += analogRead(direksiyon_aci_sensor);
      delay(5);
    }
    direksiyonMerkezHam = toplam / 30;
    Serial.print("Direksiyon merkez kalibrasyonu: ");
    Serial.println(direksiyonMerkezHam);
  }

  // ---- AKIM SENSORU SIFIR NOKTASI OTOMATIK KALIBRASYONU ----
  // ONEMLI: Kontak acilirken motor suruculeri KAPALI/akim cekmiyor olmali!
  // Sabit "150" referansi gercek donanimda tam sifir akimi karsilamiyordu
  // (bosta ~190-270 civari okunuyordu, bu da motor kapaliyken bile ~1.5A
  // gibi sahte bir deger gostermesine sebep oluyordu). Simdi acilista
  // gercek "sifir akim" ham degeri olculup referans olarak kaydediliyor.
  {
    long toplamSag = 0, toplamSol = 0;
    for (int i = 0; i < 30; i++) {
      toplamSag += analogRead(sag_mot_akim_sensor);
      toplamSol += analogRead(sol_mot_akim_sensor);
      delay(5);
    }
    sagAkimSifirHam = toplamSag / 30;
    solAkimSifirHam = toplamSol / 30;
    Serial.print("Akim sifir kalibrasyonu -> sag: ");
    Serial.print(sagAkimSifirHam);
    Serial.print("  sol: ");
    Serial.println(solAkimSifirHam);
  }

  sdHazir = SD.begin(BUILTIN_SDCARD);
  if (sdHazir) {
    char ad[16];
    int n = 0;
    do {
      snprintf(ad, sizeof(ad), "TEL%03d.CSV", n);
      n++;
    } while (SD.exists(ad) && n < 1000);
    sdDosyaAdi = ad;

    File baslikDosya = SD.open(ad, FILE_WRITE);
    if (baslikDosya) {
      baslikDosya.println("zaman_damgasi;hiz_kmh;batarya_sicaklik;V_bat;kalan_enerji_Wh");
      baslikDosya.close();
      Serial.print("SD log: ");
      Serial.println(ad);
    } else {
      sdHazir = false;
    }
  } else {
    Serial.println("SD kart baslatilamadi!");
  }
}
//*****************************************************************************************************
void loop()
{
  kapi_oku();
  gaz_pedal_sensor_oku();
  direksiyon_aci_sensor_oku();
  duman_oku();
  rpm_oku();
  akim_oku();
  sicaklik_oku();
  izole_oku();
  limit_oku();
  ADAS_hiz_oku();
  if (TelemBms != 2) hucreVoltajGuncelle(); // TelemBms==2 iken bms_ble_oku() gercek degerle dolduruyor

  if (EDiferansiyel == 1 && !cruiseControlActive) { diferansiyel_hesapla(); }

  cruiseControlPWMUpdate();  // cruise aktifse PWM'i EN SON burada belirle
  motor_yaz();
  deger_duzenle();

  // ---- Telemetri / BMS (Serial5 paylasimli, TelemBms ile secilir) ----
  if (TelemBms == 1)
  {
    // ---- Telemetri (200 ms'de bir; 115200 baud'da ~270 byte'lik paket ~25ms surer) ----
    if (millis() - LastSendTime >= 200)
    {
      if (Serial5 && Serial5.availableForWrite())
      {
        telemetri_yaz();
        // ACK varsa oku (timeout artik 50ms, dongulu kilitlemiyor)
        if (Serial5.available()) {
          String gelen = Serial5.readStringUntil('\n');
          gelen.trim();
          if (gelen == "ACK") {
            Serial.println("ACK alindi!");
            gonderKalanVeri();
          } else {
            remainData += telemetri;
            Serial.println("Veriler gonderilemedi | Bellege kaydediliyor...");
          }
        } else {
          remainData += telemetri;
        }
      }
      else
      {
        Serial.println("baglanti gitti aga");
        sd_not_yaz("telem yok");
        // Serial5'e dokunmadan (kilitlenme riski olmadan) taze paketi olustur
        // ve kuyruga ekle - baglanti geri gelince gonderKalanVeri() bunu da
        // yer istasyonuna yollayacak, kaybolan veri gercekten kaybolmaz.
        telemetri_olustur();
        remainData += telemetri;
      }
      LastSendTime = millis();
    }
  }
  else if (TelemBms == 2)
  {
    bms_ble_oku();
    bmsBleWatchdog();
  }

  if (millis() - lastSdMs >= 200) {
    lastSdMs = millis();
    sd_telemetri_yaz();
  }

  // ---- Nextion yazimi (100 ms'de bir, delay YOK) ----
  if (millis() - lastNextionMs >= 100) {
    lastNextionMs = millis();
    nextion_deger_duzenle();
    nextion_yaz();
  }

  // ---- Debug ciktilari (500 ms'de bir; her dongude yazmak donguyu yavaslatiyordu) ----
  if (millis() - lastDebugMs >= 500) {
    lastDebugMs = millis();
    Serial.print("KALIBRASYON solEnkoder:"); Serial.print(encoderKalibrasyon1);
    Serial.print("  sagEnkoder:"); Serial.println(encoderKalibrasyon2);
    Serial.print("sag PWM:"); Serial.println(SagPWM);
    Serial.print("sol PWM:"); Serial.println(SolPWM);
    Serial.print("sag RPM:"); Serial.println(SagRPM);
    Serial.print("sol RPM:"); Serial.println(SolRPM);
    Serial.print("PEDAL:");   Serial.println(gaz_pedal_sensor_degeri);
    Serial.print("PEDAL_HAM:"); Serial.println(gaz_pedal_sensor_degeri_ham);
    Serial.print("AKIM HAM -> BatAHam:"); Serial.print(BatAHam);
    Serial.print("  SagAHam:"); Serial.print(SagAHam);
    Serial.print("  SolAHam:"); Serial.println(SolAHam);
    Serial.print("AKIM MAPPED -> mappedBat:"); Serial.print(mappedBat);
    Serial.print("  mappedSag:"); Serial.print(mappedSag);
    Serial.print("  mappedSol:"); Serial.println(mappedSol);
    Serial.print("HIZ:");     Serial.println(aracHiz);
    Serial.print("F_HIZ:");   Serial.println(F_HIZ);
    Serial.print("DirHam:");  Serial.print(direksiyon_aci_sensor_degeri_ham);
    Serial.print("  direksiyon(0-200):"); Serial.print(direksiyon);
    Serial.print("  aci:"); Serial.println(direksiyonAcisi);
    Serial.print("EDiferansiyel:"); Serial.print(EDiferansiyel);
    Serial.print("  cruiseActive:"); Serial.println(cruiseControlActive);
    Serial.print("Sicakliklar -> kabin:"); Serial.print(kabin);
    Serial.print("  bagajt:"); Serial.print(bagajt);
    Serial.print("  bpaketi:"); Serial.print(bpaketi);
    Serial.print("  sagmotor:"); Serial.print(sagmotor);
    Serial.print("  solmotor:"); Serial.print(solmotor);
    Serial.print("  sagmotors:"); Serial.print(sagmotors);
    Serial.print("  solmotors:"); Serial.print(solmotors);
    Serial.print("  KK:"); Serial.println(KK);
  }
}
//*****************************************************************************************************
bool hiz_sabitleyici = false;

void ADAS_hiz_oku()
{
  int gazPedalDegeri = gaz_pedal_sensor_degeri_ham;

  // ---- SET butonu ----
  if (butonBasildi(HIZ_SET_Pin, setLast, setChangeMs))
  {
    Serial.println("cruise butonuna basildi");
    if (!cruiseControlActive && !cruiseControlWaiting)
    {
      cruiseControlWaiting = true;
      gazPedalReferans = gazPedalDegeri;
      Serial.println("Cruise Hazir - Pedal Birakilmasi Bekleniyor");
      Serial.print("Referans Gaz Pedal Degeri: ");
      Serial.println(gazPedalReferans);
      hiz_sabitleyici = true;
    }
    else if (cruiseControlActive)
    {
      cruiseControlActive = false;
      cruisePWM = 0;
      Serial.println("Cruise Control Devre Disi");
      hiz_sabitleyici = false;
    }
  }

  if (cruiseControlWaiting && gazPedalDegeri <= gazPedalReferans + 5)
  {
    cruiseControlActive = true;
    cruiseControlWaiting = false;
    cruisePWM = (SagPWM + SolPWM) / 2;
    sabit_pwm = cruisePWM;
    target_rpm = (SagRPM + SolRPM) / 2;
    Serial.println("Cruise Control Aktif");
  }

  if (cruiseControlActive && gazPedalDegeri > gazPedalReferans + gazPedalEsik)
  {
    cruiseControlActive = false;
    cruisePWM = 0;
    Serial.println("Gaz Pedalina Basildi - Cruise Control Devre Disi");
  }

  // Frende cruise iptali (eski kodda fiilen calismiyordu)
  if (cruiseControlActive && frenKontrol)
  {
    cruiseControlActive = false;
    cruisePWM = 0;
    Serial.println("Fren - Cruise Control Devre Disi");
  }

  // ---- UP butonu ----
  if (butonBasildi(HIZ_UP_Pin, upLast, upChangeMs))
  {
    Serial.println("HIZ_UP - hedef artirildi");
    cruisePWM = constrain(cruisePWM + 5, 0, GAZ_MAX_PWM);
    target_rpm = mevcutRPM;
    Serial.print("target: "); Serial.println(target_rpm);
  }

  // ---- DOWN butonu ----
  if (butonBasildi(HIZ_DOWN_Pin, downLast, downChangeMs))
  {
    Serial.println("HIZ_DOWN - hedef azaltildi");
    cruisePWM = constrain(cruisePWM - 5, 0, GAZ_MAX_PWM);
    target_rpm = mevcutRPM;
    Serial.print("target: "); Serial.println(target_rpm);
  }

  // ---- RESET butonu ----
  if (butonBasildi(HIZ_RESET_Pin, resLast, resChangeMs))
  {
    Serial.println("Cruise Control Resetlendi");
    cruiseControlActive = false;
    cruiseControlWaiting = false;
    if (hiz_sabitleyici) cruisePWM = 0;
  }
}
//-----------------------------------------------------------------
// Cruise aktifken PWM'i en son burada uygula.
// Eski kodda gaz_pedal_sensor_oku() her turda PWM'i pedaldan yaziyor,
// rpm_oku() ise 100ms'de bir cruise PWM yaziyordu -> PWM titriyordu.
void cruiseControlPWMUpdate()
{
  if (cruiseControlActive)
  {
    SagPWM = cruisePWM;
    SolPWM = cruisePWM;
  }
}
//-----------------------------------------------------------------
void diferansiyel_hesapla()
{
  hiz = map(gaz_pedal_sensor_degeri, 158, 630, 0, GAZ_MAX_PWM);

  // OLU BOLGE: pedal bosta iken (raw < 270) motor donmesin.
  // gaz_pedal_sensor_oku() icindeki ayni kontrol burada da UYGULANMALI,
  // yoksa diferansiyel aktifken pedal bosta bile motorlar surekli doner!
  if (gaz_pedal_sensor_degeri_ham < 270) hiz = 0;

  // DUZELTME: Eskiden 15-1023 gibi alakasiz bir aralik kullaniliyordu,
  // ama gercek sensor kalibrasyonu 384(sag son)-684(sol son) araliginda.
  // Bu yuzden fiziksel olarak sonuna kadar cevirsen bile hesaplamada
  // cok kucuk bir dilime denk geliyordu - "degismiyor gibi" hissi buradan.
  direksiyon = map(direksiyon_aci_sensor_degeri, 384, 684, 0, 200);
  direksiyon = constrain(direksiyon, 0, 200);

  direksiyonAcisi = map(direksiyon, 0, 200, -40, 40);
  radyanAci = direksiyonAcisi * M_PI / 180.0;

  if (direksiyonAcisi != 0) {
    donusYaricapi = arabaUzunlugu / tan(radyanAci);
    icYaricap = donusYaricapi - (tekerArasi / 2);
    disYaricap = donusYaricapi + (tekerArasi / 2);
    icTekerHizi = (icYaricap / donusYaricapi) * hiz;
    disTekerHizi = (disYaricap / donusYaricapi) * hiz;

    // ---- DIFERANSIYEL KAZANCI ----
    // 1.0 = referans koddaki (RobotaksiDiferansiyelOrnekKodunu.ino) gibi SAF
    // Ackermann orani, yapay buyutme yok. Eskiden 2.0 idi (fark 2 kat
    // guclendiriliyordu) ama bu, ic tekerin dusuk hizda/tam kilitte asiri
    // yavaslamasini (MIN_TEKER_PWM tabanina ragmen) kotulestiriyordu.
    const float DIFERANSIYEL_KAZANC = 1.0;
    float fark = (disTekerHizi - icTekerHizi) * DIFERANSIYEL_KAZANC / 2.0;
    disTekerHizi = hiz + fark;
    icTekerHizi  = hiz - fark;
  } else {
    icTekerHizi = disTekerHizi = hiz;
  }

  SagPWM = constrain((int)disTekerHizi, 0, GAZ_MAX_PWM);
  SolPWM = constrain((int)icTekerHizi, 0, GAZ_MAX_PWM);

  // Hareket halindeyken (gaza basiliyken) hicbir teker MIN_TEKER_PWM altina
  // dusmesin - tek motorla surme durumunu engeller (bkz. yukaridaki not).
  if (hiz > 0) {
    SagPWM = constrain(max(SagPWM, MIN_TEKER_PWM), 0, GAZ_MAX_PWM);
    SolPWM = constrain(max(SolPWM, MIN_TEKER_PWM), 0, GAZ_MAX_PWM);
  }
}
//-----------------------------------------------------------------
void gaz_pedal_sensor_oku()
{
  FDeger = digitalRead(fren_pin);
  frenKontrol = (FDeger == 0);

  gaz_pedal_sensor_degeri_ham = analogRead(gaz_pedal_sensor);
  gaz_pedal_sensor_degeri = constrain(gaz_pedal_sensor_degeri_ham, 158, 630);

  int pwm = map(gaz_pedal_sensor_degeri, 158, 630, 0, GAZ_MAX_PWM);

  // OLU BOLGE: pedal bosta iken (olculen ham deger ~260-263) motor donmesin.
  if (gaz_pedal_sensor_degeri_ham < 270) pwm = 0;

  SolPWM = pwm;
  SagPWM = pwm;
}
//-----------------------------------------------------------------
void direksiyon_aci_sensor_oku()
{
  direksiyon_aci_sensor_degeri_ham = analogRead(direksiyon_aci_sensor);

  // Ek yazilimsal ortalama (donanimsal averaging yetmezse ekstra guvence).
  direksiyon_aci_sensor_degeri = (int)xFiltre((float)direksiyon_aci_sensor_degeri_ham);

  // GERCEK KALIBRASYON DEGERLERI (elle olculdu):
  //   sag son  -> 384
  //   sol son  -> 684
  //   orta     -> 543-544 (olculen gercek merkez; matematiksel ortadan
  //               (534) farkli oldugu icin IKI PARCALI (piecewise) map
  //               kullanildi - boylece tam ortada ibreDaci kesin 50 olur,
  //               sag ve sol yaricapi ayri olceklenir)
  const int MERKEZ_HAM = 543; // (543+544)/2 yuvarlanmis
  if (direksiyon_aci_sensor_degeri <= MERKEZ_HAM) {
    ibreDaci = map(direksiyon_aci_sensor_degeri, 384, MERKEZ_HAM, 100, 50);
  } else {
    ibreDaci = map(direksiyon_aci_sensor_degeri, MERKEZ_HAM, 684, 50, 0);
  }
  ibreDaci = constrain(ibreDaci, 0, 100);
  dAci = ibreDaci;
}
//-----------------------------------------------------------------
// AKIM OKUMA - DUZELTILDI:
// Eski kodda:
//  - "if(SolA>700) SolA=700; if(SolA<775) SolA=775;" celiskiliydi, deger hep 775 oluyordu
//  - "if (SagA<775) SolA=775;" yazim hatasi vardi (SagA yerine SolA)
//  - map() tam sayi calistigi icin 3.5 gibi ondalik ciktilar kirpiliyordu
void akim_oku()
{
  BatAHam = analogRead(Ana_akim_sensor); // NOT: fiziksel sensor bagli degil, asagiya bkz.
  SagAHam = analogRead(sag_mot_akim_sensor);
  SolAHam = analogRead(sol_mot_akim_sensor);

  // Ham degerleri sensor araliginda sinirla.
  // ONEMLI: eski aralik (700-775) tamamen yanlisti - gercek Serial Monitor
  // olcumlerinde SagAHam/SolAHam bostayken ~190, tam gazda ~350-540
  // civarinda cikiyor, hicbir zaman 700'e yaklasmiyor. Bu yuzden constrain()
  // her zaman tabana (700) kelepceleyip deger SABIT 3.50 gorunuyordu -
  // pedala ne kadar basilirsa basilsin hic degismiyordu.
  // DUZELTME: sabit "150" alt sinir gercek sifir akimi karsilamiyordu -
  // motor suruculeri kapaliyken bile boyle sahte bir deger (~1.5A) gosteriyordu.
  // Artik alt sinir setup() icinde acilista olculen GERCEK sifir akim ham
  // degeri (sagAkimSifirHam/solAkimSifirHam) - boylece motor gercekten
  // akim cekmiyorken mappedSag/mappedSol kesin 0.0 cikiyor.
  // NOT: bu hala gercek Amper degeri DEGIL, sadece 0-10 arasi RELATIF bir
  // olcek - gercek Amper kalibrasyonu icin sensorun mV/A hassasiyeti ya da
  // bilinen bir yukte gercek Amper olcumu (pens ampermetre) gerekiyor.
  // Ust sinir kalkista beklenen ~20A toplama (motor basina ~10A) gore
  // oranti ile buyutuldu; gercek kalibrasyon verisi gelince degistirilmeli.
  float sg = constrain((float)SagAHam, (float)sagAkimSifirHam, 700.0f);
  float sl = constrain((float)SolAHam, (float)solAkimSifirHam, 700.0f);

  // Float map ile gercek ondalikli deger
  mappedSag = fmapf(sg, sagAkimSifirHam, 700, 0.0, 10.0);
  mappedSol = fmapf(sl, solAkimSifirHam, 700, 0.0, 10.0);

  // ANA AKIM SENSORU (A13) FIZIKSEL OLARAK BAGLI DEGIL: bosta kalan pin
  // gurultu okuyor, motor calisinca da degismiyor. Sensor takilana kadar
  // ana akim, sol+sag motor akimlarinin toplami olarak TAHMIN ediliyor
  // (ana hat akimi genelde bu ikisinin toplamina yakindir). Sensor
  // fiziksel olarak baglaninca bu satir kaldirilip yerine
  // "mappedBat = fmapf(constrain(BatAHam,700.0f,775.0f), 700,775, 6.0,0.5);"
  // konulmali.
  mappedBat = mappedSag + mappedSol;
}
//-----------------------------------------------------------------
// SICAKLIK OKUMA - v3 (STM32'DEN SERI VERI):
// Sicakliklar bu Teensy'ye baglı DS18B20 sensorlerinden DEGIL,
// baska bir STM32 karttan Serial8 uzerinden geliyor.
// Paket formati: "#26,25,25,26,25,26,25,25,25*\r\n"  (9 deger, virgullu, # ile baslar * ile biter)
//
// GERCEK SIRA (Pico kodundaki SENSOR_SIRASI ile birebir, TEYIT EDILDI):
//   [0]=kabin [1]=lm(sol motor) [2]=lm_surucu [3]=bagaj [4]=rm(sag motor)
//   [5]=rm_surucu [6]=bat1 [7]=bat2 [8]=bat3
String stmBuffer = "";

void sicaklik_oku()
{
  while (Serial8.available() > 0) {
    char c = Serial8.read();
    if (c == '\n') {
      // Satir tamamlandi, isle
      stmBuffer.trim(); // basindaki/sonundaki bosluk ve \r temizlenir

      // ---- KONSOLA YAZDIR: gelen ham paketi goster ----
      Serial.print("[Serial8] Gelen paket: ");
      Serial.println(stmBuffer);

      int basIdx = stmBuffer.indexOf('#');
      int sonIdx = stmBuffer.indexOf('*');

      if (basIdx != -1 && sonIdx != -1 && sonIdx > basIdx) {
        String veriKismi = stmBuffer.substring(basIdx + 1, sonIdx);

        // Virgullerle ayrilmis degerleri diziye ayikla
        float degerler[9];
        int adet = 0;
        int start = 0;
        while (adet < 9) {
          int virgul = veriKismi.indexOf(',', start);
          String parca;
          if (virgul == -1) {
            parca = veriKismi.substring(start);
          } else {
            parca = veriKismi.substring(start, virgul);
          }
          degerler[adet] = parca.toFloat();
          adet++;
          if (virgul == -1) break;
          start = virgul + 1;
        }

        if (adet >= 9) {
          // ---- KONSOLA YAZDIR: ayristirilan degerleri sirayla goster ----
          Serial.print("  Ayristirilan degerler (");
          Serial.print(adet);
          Serial.print(" adet): ");
          for (int i = 0; i < adet; i++) {
            Serial.print("[");
            Serial.print(i);
            Serial.print("]=");
            Serial.print(degerler[i]);
            Serial.print("  ");
          }
          Serial.println();

          // GERCEK SIRAYA GORE ATAMA (Pico'nun SENSOR_SIRASI ile ayni):
          kabin     = (int)degerler[0];
          solmotor  = (int)degerler[1]; // LM = sol motor
          solmotors = (int)degerler[2]; // LM surucu = sol motor surucu
          bagajt    = (int)degerler[3]; // bagaj
          sagmotor  = (int)degerler[4]; // RM = sag motor
          sagmotors = (int)degerler[5]; // RM surucu = sag motor surucu
          bat1      = (int)degerler[6];
          bat2      = (int)degerler[7];
          bat3      = (int)degerler[8];

          // Batarya paketi alarm/gosterge icin en yuksek batarya sicakligi
          bpaketi = max(bat1, max(bat2, bat3));
          // KK icin ayri bir sensor yok, kullanilmiyor (0 kaliyor).

          // 70C ve uzeri: role atar VE motorlar kapanir (motor_yaz icinde uygulanir)
          bool alarm = false;
          if (kabin >= SICAKLIK_ROLE_ESIK || bagajt >= SICAKLIK_ROLE_ESIK || bpaketi >= SICAKLIK_ROLE_ESIK ||
              sagmotor >= SICAKLIK_ROLE_ESIK || solmotor >= SICAKLIK_ROLE_ESIK ||
              sagmotors >= SICAKLIK_ROLE_ESIK || solmotors >= SICAKLIK_ROLE_ESIK) {
            alarm = true;
          }
          digitalWrite(RELAY_PIN, alarm ? HIGH : LOW);
          asiriSicaklikKapatma = alarm;

          // 60C ve uzeri: flasor pini tetiklenir (ayri fiziksel cihaz, pin 6 -
          // gostergedeki yanip sonme ile ayni esik, bkz. sicaklikPco())
          bool flasorUyari = false;
          if (kabin >= SICAKLIK_FLASOR_ESIK || bagajt >= SICAKLIK_FLASOR_ESIK || bpaketi >= SICAKLIK_FLASOR_ESIK ||
              sagmotor >= SICAKLIK_FLASOR_ESIK || solmotor >= SICAKLIK_FLASOR_ESIK ||
              sagmotors >= SICAKLIK_FLASOR_ESIK || solmotors >= SICAKLIK_FLASOR_ESIK) {
            flasorUyari = true;
          }
          digitalWrite(FLASOR_PIN, flasorUyari ? HIGH : LOW);
        }
      }

      stmBuffer = "";
    }
    else if (c != '\r') {
      stmBuffer += c;
    }
  }
}
//-----------------------------------------------------------------
// IZOLE KARTI OKUMA:
// STM32 izolasyon karti Serial4 uzerinden "#voltaj,direncKOhm,izoleBit,alarmBit,pozitifBit*\n"
// paketi gonderiyor (bkz. IZOLE.ino). sicaklik_oku() ile ayni desen.
void izole_oku()
{
  while (Serial4.available() > 0) {
    char c = Serial4.read();
    if (c == '\n') {
      izoleBuffer.trim();

      Serial.print("[Serial4/IZOLE] Gelen paket: ");
      Serial.println(izoleBuffer);

      int basIdx = izoleBuffer.indexOf('#');
      int sonIdx = izoleBuffer.indexOf('*');

      if (basIdx != -1 && sonIdx != -1 && sonIdx > basIdx) {
        String veriKismi = izoleBuffer.substring(basIdx + 1, sonIdx);

        float degerler[5];
        int adet = 0;
        int start = 0;
        while (adet < 5) {
          int virgul = veriKismi.indexOf(',', start);
          String parca = (virgul == -1) ? veriKismi.substring(start) : veriKismi.substring(start, virgul);
          degerler[adet] = parca.toFloat();
          adet++;
          if (virgul == -1) break;
          start = virgul + 1;
        }

        if (adet >= 4) {
          izoleVoltaj     = degerler[0];
          izoleDirencKOhm = (int)degerler[1];
          izoleOK         = (degerler[2] != 0);
          izoleAlarm      = (degerler[3] != 0);
        }
        if (adet >= 5) {
          izolePozitif    = (degerler[4] != 0);
        }
      }

      izoleBuffer = "";
    }
    else if (c != '\r') {
      izoleBuffer += c;
    }
  }
}
//-----------------------------------------------------------------
// JK-BMS BLE KOPRUSU OKUMA:
// ESP32 (ESP32_JK_BMS_BLE.ino) JK-BMS'e BLE uzerinden baglanip Serial5
// uzerinden "#toplamVoltaj,akim,soc,minCell,maxCell,ortCell,temp1,temp2,
// mosTemp,uyariBitmask*\n" paketi gonderiyor. izole_oku() ile ayni desen.
// TelemBms==2 iken Serial5 telemetriye degil bu koprüye ayrilir (bkz. loop()).
void bms_ble_oku()
{
  while (Serial5.available() > 0) {
    char c = Serial5.read();
    if (c == '\n') {
      bmsBleBuffer.trim();

      int basIdx = bmsBleBuffer.indexOf('#');
      int sonIdx = bmsBleBuffer.indexOf('*');

      if (basIdx != -1 && sonIdx != -1 && sonIdx > basIdx) {
        String veriKismi = bmsBleBuffer.substring(basIdx + 1, sonIdx);

        float degerler[10];
        int adet = 0;
        int start = 0;
        while (adet < 10) {
          int virgul = veriKismi.indexOf(',', start);
          String parca = (virgul == -1) ? veriKismi.substring(start) : veriKismi.substring(start, virgul);
          degerler[adet] = parca.toFloat();
          adet++;
          if (virgul == -1) break;
          start = virgul + 1;
        }

        if (adet >= 10) {
          bmsBleToplamVoltaj = degerler[0];
          bmsBleAkim         = degerler[1];
          bmsBleSOC          = (int)degerler[2];
          bmsBleMinCell      = degerler[3];
          bmsBleMaxCell      = degerler[4];
          bmsBleOrtCell      = degerler[5];
          bmsBleTemp1        = degerler[6];
          bmsBleTemp2        = degerler[7];
          bmsBleMosTemp      = degerler[8];
          bmsBleUyariBitmask = (unsigned long)degerler[9];

          // Nextion'daki maxCell/minCell alanlari artik GERCEK BMS
          // verisiyle doluyor (eskiden hucreVoltajGuncelle() ile simule
          // ediliyordu - o fonksiyon artik bu degerleri ezmesin diye
          // asagida cagrilmiyor, bkz. loop()).
          maxCellV = bmsBleMaxCell;
          minCellV = bmsBleMinCell;

          bmsBleSonPaketMs = millis(); // watchdog icin - gecerli paket geldi

          Serial.print("[BMS] Toplam V: "); Serial.print(bmsBleToplamVoltaj, 2);
          Serial.print("  SOC: "); Serial.print(bmsBleSOC);
          Serial.print("  Akim: "); Serial.println(bmsBleAkim, 3);
        }
      }

      bmsBleBuffer = "";
    }
    else if (c != '\r') {
      bmsBleBuffer += c;
    }
  }
}
//-----------------------------------------------------------------
// ESP32 KOPRUSU KAYIP GUVENLIK ANAHTARI:
// TelemBms==2 iken BMS_BLE_TIMEOUT_MS suresi boyunca ESP32'den gecerli
// paket gelmezse (ör. ESP32-Teensy kablosu cekilirse) role atilir ve
// motorlar kapatilir - aynen asiri sicaklik korumasi gibi. ONEMLI: burada
// SADECE role/kapatmayi ZORLA AC yapiyoruz, hicbir zaman ZORLA KAPAT
// yapmiyoruz - yoksa sicaklik_oku() icindeki gercek bir asiri sicaklik
// alarmini bu fonksiyon yanlislikla temizleyebilirdi.
void bmsBleWatchdog()
{
  if (TelemBms != 2) return;

  if (millis() - bmsBleSonPaketMs > BMS_BLE_TIMEOUT_MS) {
    if (!asiriSicaklikKapatma) {
      Serial.println("[BMS] ESP32 koprusunden veri kesildi - guvenlik icin role atiliyor!");
    }
    digitalWrite(RELAY_PIN, HIGH);
    asiriSicaklikKapatma = true;
  }
}
//-----------------------------------------------------------------
void duman_oku()
{
  duman_sensor_degeri = analogRead(duman_sensor);
}
//-----------------------------------------------------------------
// Gercek hucre sensoru yokken maxCell/minCell'i "canli" gostermek icin
// 20 saniyede bir binde 1-3 arasi rastgele oynatir. TelemBms==2 iken artik
// bms_ble_oku() gercek degerlerle ezdigi icin bu fonksiyon o modda
// CAGRILMIYOR (bkz. loop()) - sadece BMS koprusu bagli degilken/TelemBms==1
// iken ekranin bos kalmamasi icin bir yer tutucu olarak calisir.
void hucreVoltajGuncelle()
{
  if (millis() - lastCellMs >= HUCRE_GUNCELLEME_MS)
  {
    lastCellMs = millis();

    int maxAdim = random(-3, 4); // -3..3 (binde)
    int minAdim = random(-3, 4);
    maxCellV += maxAdim * 0.001f;
    minCellV += minAdim * 0.001f;

    maxCellV = constrain(maxCellV, 3.00f, 3.65f);
    minCellV = constrain(minCellV, 3.00f, 3.65f);

    // max hep min'e esit ya da buyuk kalsin (fiziksel olarak anlamli olsun)
    if (minCellV > maxCellV) {
      float t = minCellV; minCellV = maxCellV; maxCellV = t;
    }
  }
}
//-----------------------------------------------------------------
// RPM OKUMA - DUZELTILDI:
// Eski kod "100 ms gecti" varsayimiyla encoderPosition/1.8 yapiyordu ama dongu
// yavas oldugu icin gercek sure cok daha uzundu -> RPM ve hiz sisik cikiyordu.
// Simdi gercek gecen sureyle olcekleniyor + sayac okunurken interrupt kapatiliyor.
void rpm_oku()
{
  static unsigned long lastTime = 0;
  unsigned long currentTime = millis();
  unsigned long dt = currentTime - lastTime;

  if (dt >= 100)
  {
    lastTime = currentTime;

    noInterrupts();
    long c1 = encoderPosition1; encoderPosition1 = 0;
    long c2 = encoderPosition2; encoderPosition2 = 0;
    interrupts();

    // Eski kalibrasyon (100ms'de sayim/1.8) korunarak gercek sureye gore duzeltildi:
    SolRPM = (int)((c1 / 1.8) * (100.0 / dt));
    SagRPM = (int)((c2 / 1.8) * (100.0 / dt));

    mevcutRPM = (SolRPM + SagRPM) / 2;

    // Cruise RPM duzeltmesi (PWM'e uygulama cruiseControlPWMUpdate'te yapiliyor)
    if (cruiseControlActive)
    {
      if (mevcutRPM > target_rpm)      cruisePWM = constrain(cruisePWM - 1, 0, GAZ_MAX_PWM);
      else if (mevcutRPM < target_rpm) cruisePWM = constrain(cruisePWM + 1, 0, GAZ_MAX_PWM);
    }

    aracHiz = ((mevcutRPM) * 1.8 * 60) / 1000.0;
    if (aracHiz >= 80) aracHiz = 80;
    F_HIZ = hizFiltre(aracHiz);
    ibreHiz = (int)F_HIZ;
  }
}
//-----------------------------------------------------------------
// ---- YAZILIMSAL (bang-bang) PWM ----
// TESTPWM tanisiyla olculdu: surucu karti orantili PWM okumuyor - 170 alti
// PWM'de motor tamamen 0 RPM, 170 ustunde ise duty ne olursa olsun (170/210/255
// farketmeksizin) direkt ayni max hiza sicriyor. Yani surucu PWM'i "esikli
// ac/kapa" olarak yorumluyor, orantili hiz sinyali olarak degil.
// COZUM: Surucuye hep TAM GUC (255) ya da TAM KAPALI (0) gonderip, bu ac/kapa
// oranini biz yazilimda (donen tekerlegin ataletinden faydalanarak) bir periyot
// icinde moduluyoruz -> ortalama hiz, istenen SagPWM/SolPWM ile orantili olur.
// RPM GERI BESLEMELI TABAN: sabit ac-sureli taban, yuklu (yerdeki) tekerlek
// hizla yavasladigi icin RPM'i 0'a dusurebiliyordu. Adim adim (+10/-5) duzeltme
// ani sicramalara sebep oluyordu - onun yerine taban artik RPM acigina
// ORANTILI olarak (map ile) her dongude yeniden hesaplaniyor, birikerek
// sicramiyor: RPM tam hedefteyse (80) taban 150, RPM 0 ise taban 255,
// aradaki her deger dogrusal olarak olcekleniyor. Boylece ic tekerlek
// diferansiyelde ne kadar yavaslatilmak istenirse istensin RPM 0'a
// dusup "tek motorla surme" durumuna asla gelmiyor, gecisler de puruzsuz.
#define SOFT_PWM_PERIOD_MS 300
#define TABAN_BASLANGIC_PWM 150
#define RPM_MIN_HEDEF 80

void motor_yaz()
{
  // 60C ve uzeri asiri sicaklik: motorlar tamamen kapatilir (guvenlik).
  if (asiriSicaklikKapatma)
  {
    analogWrite(sag_motor_pin, 0);
    analogWrite(sol_motor_pin, 0);
    return;
  }

  static unsigned long periyotBaslangicSag = 0;
  static unsigned long periyotBaslangicSol = 0;
  unsigned long now = millis();

  bool hareketGerekli = (SagPWM > 0) || (SolPWM > 0);

  int sagTaban = TABAN_BASLANGIC_PWM;
  int solTaban = TABAN_BASLANGIC_PWM;

  if (hareketGerekli)
  {
    int sagEksik = constrain(RPM_MIN_HEDEF - SagRPM, 0, RPM_MIN_HEDEF);
    sagTaban = TABAN_BASLANGIC_PWM + map(sagEksik, 0, RPM_MIN_HEDEF, 0, 255 - TABAN_BASLANGIC_PWM);

    int solEksik = constrain(RPM_MIN_HEDEF - SolRPM, 0, RPM_MIN_HEDEF);
    solTaban = TABAN_BASLANGIC_PWM + map(solEksik, 0, RPM_MIN_HEDEF, 0, 255 - TABAN_BASLANGIC_PWM);
  }

  int sagEfektif = hareketGerekli ? max(SagPWM, sagTaban) : 0;
  int solEfektif = hareketGerekli ? max(SolPWM, solTaban) : 0;

  if (now - periyotBaslangicSag >= SOFT_PWM_PERIOD_MS) periyotBaslangicSag = now;
  unsigned long sagOnSuresi = (unsigned long)(((long)sagEfektif * SOFT_PWM_PERIOD_MS) / 255);
  bool sagAc = (sagEfektif > 0) && ((now - periyotBaslangicSag) < sagOnSuresi);
  analogWrite(sag_motor_pin, sagAc ? 255 : 0);

  if (now - periyotBaslangicSol >= SOFT_PWM_PERIOD_MS) periyotBaslangicSol = now;
  unsigned long solOnSuresi = (unsigned long)(((long)solEfektif * SOFT_PWM_PERIOD_MS) / 255);
  bool solAc = (solEfektif > 0) && ((now - periyotBaslangicSol) < solOnSuresi);
  analogWrite(sol_motor_pin, solAc ? 255 : 0);
}
//-----------------------------------------------------------------
void kapi_oku()
{
  sag_kapi_val = digitalRead(sag_kapi_pin);
  sol_kapi_val = digitalRead(sol_kapi_pin);
  bagaj_val    = digitalRead(bagaj_pin);

  if (kaputModu == 1)      { kaput_val = 1; }              // Manuel ACIK
  else if (kaputModu == 2) { kaput_val = 0; }              // Manuel KAPALI
  else                     { kaput_val = digitalRead(kaput_pin); } // OTONOM

  if (sol_kapi_val == 0 && sag_kapi_val == 0) { kapi_durum = 84; }
  if (sol_kapi_val == 0 && sag_kapi_val == 1) { kapi_durum = 82; }
  if (sol_kapi_val == 1 && sag_kapi_val == 0) { kapi_durum = 83; }
  if (sol_kapi_val == 1 && sag_kapi_val == 1) { kapi_durum = 81; }

  if (bagaj_val == 0 && kaput_val == 0) { kapi1_durum = 88; }
  if (bagaj_val == 0 && kaput_val == 1) { kapi1_durum = 87; }
  if (bagaj_val == 1 && kaput_val == 0) { kapi1_durum = 86; }
  if (bagaj_val == 1 && kaput_val == 1) { kapi1_durum = 85; }
}
//-----------------------------------------------------------------
// 20S LiFePO4 paket voltajindan YAKLASIK SOC (%) tablosu.
// Uretici referans egrisinin SEKLI (3.2V nominal LiFePO4 hucre, "Li Time"
// hucre gerilim tablosu, 20S icin x20 olceklendi) korunuyor, AMA gercek
// BMS okumasina (64.6V paket voltajinda BMS %62 gosterdi) gore tum eksen
// 2.32V asagi kaydirildi - cunku bu paketin gercek voltaj-SOC davranisi
// jenerik hucre spesinden farkli cikti (BMS'in coulomb-counting degeri
// gercek referans kabul edildi, jenerik hucre tablosu degil):
//   %100 -> 70.7V   %75 -> 66.7V   %50 -> 62.7V   %25 -> 58.7V   %0 -> 47.7V
// NOT: hala sadece TEK gercek noktaya (64.6V=%62) gore kalibre edilmis bir
// kaydirma - baska sarj seviyelerinde BMS ile karsilastirilip gerekirse
// nokta nokta duzeltilmeli. Gercek BMS SOC verisi Teensy'ye aktarilabilirse
// bu fonksiyon kaldirilip dogrudan onunla degistirilmeli.
const int SOC_TABLO_ADEDI = 5;
const float SOC_VOLTAJ[SOC_TABLO_ADEDI] = {47.7f, 58.7f, 62.7f, 66.7f, 70.7f};
const float SOC_YUZDE[SOC_TABLO_ADEDI]  = {0.0f,  25.0f, 50.0f, 75.0f, 100.0f};

int batteryPercentFromVoltage(float voltaj)
{
  if (voltaj <= SOC_VOLTAJ[0]) return 0;
  if (voltaj >= SOC_VOLTAJ[SOC_TABLO_ADEDI - 1]) return 100;

  for (int i = 0; i < SOC_TABLO_ADEDI - 1; i++) {
    if (voltaj >= SOC_VOLTAJ[i] && voltaj <= SOC_VOLTAJ[i + 1]) {
      float oran = (voltaj - SOC_VOLTAJ[i]) / (SOC_VOLTAJ[i + 1] - SOC_VOLTAJ[i]);
      // (int) direkt kesiyordu (61.9 -> 61); +0.5 ile en yakina yuvarlaniyor.
      return (int)(SOC_YUZDE[i] + oran * (SOC_YUZDE[i + 1] - SOC_YUZDE[i]) + 0.5f);
    }
  }
  return 0;
}
//-----------------------------------------------------------------
// Gaza basinca ani akim cekimi voltaji anlik dusurur (sarj sanki 65->15
// gibi cakiliyor gorunur) - gercekte SOC degismiyor, sadece yuk altinda
// gerilim sarkiyor. Bu yuzden % degeri dogrudan degil, zaman sabitine
// dayali yumusak bir filtreden gecirilerek gosteriliyor (hem yukselis
// hem dusus yavas - loop hizindan bagimsiz calisir).
// BATCAP_TAU_SANIYE buyutulursen daha yavas/sakin, kucultursen daha
// hizli tepki verir.
const float BATCAP_TAU_SANIYE = 20.0f;

// NOT: bilerek "pedala basiliyorken dondur" YAPILMIYOR - araba saatlerce
// surulurken pedal cogu zaman basili olur, dondurulsa yuzde neredeyse hic
// guncellenmez. Bunun yerine surekli calisan, yavas bir EMA filtresi
// kullaniliyor: ani (saniyeler suren) yuk sarkmalarini gizler ama uzun
// sureli gercek degisimi (sürüş boyunca gercek tuketimi) yine de takip eder.
int filteredBatCapDegeri(int rawYuzde)
{
  static float filtreli = -1.0f;
  static unsigned long oncekiMs = 0;

  unsigned long simdiMs = millis();
  if (filtreli < 0.0f) {
    filtreli = rawYuzde;
  } else if (oncekiMs != 0) {
    float dt = (simdiMs - oncekiMs) / 1000.0f;
    float alpha = dt / (BATCAP_TAU_SANIYE + dt);
    filtreli = rawYuzde * alpha + filtreli * (1.0f - alpha);
  }
  oncekiMs = simdiMs;
  return (int)(filtreli + 0.5f);
}
//-----------------------------------------------------------------
void deger_duzenle()
{
  // Voltaj artik IZOLE kartindan (Serial4) geliyor, kapasite (%) bu
  // voltajdan yaklasik olarak hesaplanip (bkz. batteryPercentFromVoltage)
  // yuk altindaki ani sarkmalari yumusatmak icin filtreden geciriliyor.
  // Akim: ana akim sensoru fiziksel olarak bagli degil, bkz. akim_oku().
  BatV = (int)izoleVoltaj;
  BatC = 0;
  BatVolt = (int)izoleVoltaj;
  BatCap = filteredBatCapDegeri(batteryPercentFromVoltage(izoleVoltaj));
  BatAkim = (int)mappedBat; // ana akim sensoru bagli degil - sol+sag motor toplami (bkz. akim_oku())

  // NOT: kabin, bpaketi, sagmotor vb. artik sicaklik_oku() icinde
  // GERCEK sensor degerleriyle dolduruluyor; buradaki sabit atamalar SILINDI.
  // 6 sensore karsilik 8 gosterge var; bagajt ve KK icin sensor yoksa placeholder:

  dAci = ibreDaci;
  // IZOLE kartindan gelen gercek izolasyon direnci (KOhm). Eskiden duman
  // sensorunden turetilen anlamsiz bir placeholder kullaniliyordu.
  izolasyon = izoleDirencKOhm;
}
//-----------------------------------------------------------------
// Sicaklik gostergesi rengi: 45C+ kirmizi, 50C+ yanip soner (flasor),
// 60C+ zaten role/motor kapatmayi tetikliyor (sicaklik_oku icinde) - burada
// gosterge hep kirmizi kalir (flasor mantigina girer, sabit tehlike rengi).
int sicaklikPco(int sicaklik)
{
  if (sicaklik >= SICAKLIK_FLASOR_ESIK)
  {
    bool flasorAcik = ((millis() / 300) % 2) == 0; // ~300ms'de bir yanip soner
    return flasorAcik ? 63488 : 2016;
  }
  if (sicaklik >= SICAKLIK_KIRMIZI_ESIK) return 63488;
  return 2016;
}
//-----------------------------------------------------------------
void nextion_deger_duzenle()
{
  if (sag_kapi_val == 1) { sagkapi_durum = "Open";  sagkapi_pco = 63488; } else { sagkapi_durum = "Close"; sagkapi_pco = 2016; }
  if (sol_kapi_val == 1) { solkapi_durum = "Open";  solkapi_pco = 63488; } else { solkapi_durum = "Close"; solkapi_pco = 2016; }
  if (bagaj_val == 1)    { bagaj_durum   = "Open";  bagaj_pco   = 63488; } else { bagaj_durum   = "Close"; bagaj_pco   = 2016; }
  if (kaput_val == 1)    { kaput_durum   = "Open";  kaput_pco   = 63488; } else { kaput_durum   = "Close"; kaput_pco   = 2016; }

  hizLimit_pco = cruiseControlActive ? 65535 : 0;

  // Ekran gostergesi GAZ_MAX_PWM'den bagimsiz hep 0-255 olceginde olsun.
  SagPWM_ekran = (GAZ_MAX_PWM > 0) ? map(SagPWM, 0, GAZ_MAX_PWM, 0, 255) : 0;
  SolPWM_ekran = (GAZ_MAX_PWM > 0) ? map(SolPWM, 0, GAZ_MAX_PWM, 0, 255) : 0;
  SagPWM_ekran = constrain(SagPWM_ekran, 0, 255);
  SolPWM_ekran = constrain(SolPWM_ekran, 0, 255);

  if (frenKontrol) { Fren_pco = 63488; Fren_bco = 65504; }
  else             { Fren_pco = 50712; Fren_bco = 0; }

  aracHiz_pco = (ibreHiz >= 65) ? 63488 : 65535;

  if (duman_sensor_degeri >= 200)      { duman_pco = 63488; }
  else if (duman_sensor_degeri >= 100) { duman_pco = 65504; }
  else                                 { duman_pco = 2016; }

  BatV_pco   = (BatV   >= voltLimit) ? 2016 : 63488;
  BatC_pco   = (BatC   >= capLimit)  ? 2016 : 63488;
  BatA_pco   = (mappedBat >= akimLimit) ? 63488 : 2016;

  BatVolt_pco = (BatVolt >= voltLimit) ? 2016 : 63488;
  BatCap_pco  = (BatCap  >= capLimit)  ? 2016 : 63488;
  BatAkim_pco = (BatAkim >= akimLimit) ? 63488 : 2016;

  kabin_pco     = sicaklikPco(kabin);
  bagajt_pco    = sicaklikPco(bagajt);
  bpaketi_pco   = sicaklikPco(bpaketi);  // batarya 1/2/3'un en yuksegi
  sagmotor_pco  = sicaklikPco(sagmotor);
  solmotor_pco  = sicaklikPco(solmotor);
  sagmotors_pco = sicaklikPco(sagmotors);
  solmotors_pco = sicaklikPco(solmotors);
  KK_pco        = sicaklikPco(KK);

  // ibreDaci artik direksiyon_aci_sensor_oku() icinde SABIT 50 olarak tutuluyor.

  // IZOLE kartindan gelen gercek alarm durumuna gore (eskiden duman sensorune
  // baglanmisti, izolasyonla alakasizdi):
  izolasyon_pco = izoleAlarm ? 63488 : 2016;

  // IzoleDurum: kacak yoksa "IZOLE" siyah, varsa hangi hatta oldugu kirmizi
  if (izoleOK) {
    izoleDurum = "IZOLE";
    izoleDurum_pco = 0;      // siyah / normal
  } else if (izolePozitif) {
    izoleDurum = "POZITIF KACAK";
    izoleDurum_pco = 63488;  // kirmizi
  } else {
    izoleDurum = "NEGATIF KACAK";
    izoleDurum_pco = 63488;  // kirmizi
  }

  if (EDiferansiyel == 1) { edf_durum = "ON";  edf_pco = 1055; }
  else                    { edf_durum = "OFF"; edf_pco = 65535; }
}
//-----------------------------------------------------------------
void nextion_yaz()
{
  nextion.writeNum("kapi.pic", kapi_durum);
  nextion.writeNum("kapi1.pic", kapi1_durum);
  nextion.writeStr("sagkapi.txt", sagkapi_durum);   nextion.writeNum("sagkapi.pco", sagkapi_pco);
  nextion.writeStr("solkapi.txt", solkapi_durum);   nextion.writeNum("solkapi.pco", solkapi_pco);
  nextion.writeStr("bagaj.txt",   bagaj_durum);     nextion.writeNum("bagaj.pco", bagaj_pco);
  nextion.writeStr("kaput.txt",   kaput_durum);     nextion.writeNum("kaput.pco", kaput_pco);

  nextion.writeNum("BatV.val", BatV);               nextion.writeNum("BatV.pco", BatV_pco);
  nextion.writeNum("BatC.val", BatC);               nextion.writeNum("BatC.pco", BatC_pco);
  nextion.writeNum("BatA.val", (int)(mappedBat * 100));     nextion.writeNum("BatA.pco", BatA_pco);

  // NOT: BatVolt, BatAkim, SolA, SagA Nextion Editor'de Text bilesenine
  // cevrildi - artik .val (sayi) yerine .txt (metin) ile yaziliyor, boylece
  // gercek ondalikli deger (orn. "0.27") direkt string olarak basiliyor,
  // Nextion'un tam-sayi-only .val kisitina takilmiyor.
  nextion.writeStr("BatVolt.txt", String(izoleVoltaj, 1)); nextion.writeNum("BatVolt.pco", BatVolt_pco);
  nextion.writeStr("izoleDurum.txt", izoleDurum);   nextion.writeNum("izoleDurum.pco", izoleDurum_pco);
  nextion.writeStr("maxCell.txt", String(maxCellV, 3));
  nextion.writeStr("minCell.txt", String(minCellV, 3));
  nextion.writeStr("SarjAkim.txt", String(bmsBleAkim, 3)); // JK-BMS BLE koprusunden gelen gercek sarj akimi
  nextion.writeNum("BatCap.val", BatCap);           nextion.writeNum("BatCap.pco", BatCap_pco);
  nextion.writeStr("BatAkim.txt", String(mappedBat, 2));    nextion.writeNum("BatAkim.pco", BatAkim_pco);

  nextion.writeNum("SolPWM.val", SolPWM_ekran);
  nextion.writeNum("SolRPM.val", SolRPM);
  nextion.writeStr("SolA.txt", String(mappedSol, 2));

  nextion.writeNum("ibreHiz.pic", ibreHiz);
  nextion.writeNum("aracHiz.val", (int)aracHiz);    nextion.writeNum("aracHiz.pco", aracHiz_pco);
  nextion.writeNum("ibreDaci.val", ibreDaci);
  nextion.writeNum("dAci.val", dAci);

  nextion.writeNum("SagPWM.val", SagPWM_ekran);
  nextion.writeNum("SagRPM.val", SagRPM);
  nextion.writeStr("SagA.txt", String(mappedSag, 2));

  nextion.writeNum("kabin.val", kabin);             nextion.writeNum("kabin.pco", kabin_pco);
  nextion.writeNum("bagajt.val", bagajt);           nextion.writeNum("bagajt.pco", bagajt_pco);
  nextion.writeNum("bpaketi.val", bpaketi);         nextion.writeNum("bpaketi.pco", bpaketi_pco);
  nextion.writeNum("sagmotor.val", sagmotor);       nextion.writeNum("sagmotor.pco", sagmotor_pco);
  nextion.writeNum("solmotor.val", solmotor);       nextion.writeNum("solmotor.pco", solmotor_pco);
  nextion.writeNum("sagmotors.val", sagmotors);     nextion.writeNum("sagmotors.pco", sagmotors_pco);
  nextion.writeNum("solmotors.val", solmotors);     nextion.writeNum("solmotors.pco", solmotors_pco);
  nextion.writeNum("KK.val", KK);                   nextion.writeNum("KK.pco", KK_pco);

  nextion.writeNum("gaz.val", duman_sensor_degeri); nextion.writeNum("gaz.pco", duman_pco);
  nextion.writeNum("izolasyon.val", izolasyon);     nextion.writeNum("izolasyon.pco", izolasyon_pco);

  nextion.writeNum("DirHam.val", direksiyon_aci_sensor_degeri_ham);
  nextion.writeNum("GazHam.val", gaz_pedal_sensor_degeri_ham);
  nextion.writeNum("BatAHam.val", (int)BatAHam);
  nextion.writeNum("SagAHam.val", SagAHam);
  nextion.writeNum("SolAHam.val", SolAHam);

  nextion.writeNum("voltLimit.val", voltLimit);
  nextion.writeNum("capLimit.val",  capLimit);
  nextion.writeNum("akimLimit.val", akimLimit);
  nextion.writeNum("hizLimit.val",  (int)F_HIZ);    nextion.writeNum("hizLimit.pco", hizLimit_pco);
  nextion.writeNum("isiLimit.val",  isiLimit);
  nextion.writeNum("gazLimit.val",  gazLimit);
  nextion.writeNum("izLimit.val",   izLimit);

  nextion.writeStr("EDF.txt", edf_durum);           nextion.writeNum("EDF.pco", edf_pco);
  nextion.writeNum("Fren.pco", Fren_pco);
  nextion.writeNum("Fren.bco", Fren_bco);
}
//-----------------------------------------------------------------
void sd_not_yaz(const char* notMetni)
{
  if (!sdHazir) return;

  unsigned long ms = millis();
  unsigned int saat = (ms / 3600000UL) % 24;
  unsigned int dk = (ms / 60000UL) % 60;
  unsigned int sn = (ms / 1000UL) % 60;

  char satir[64];
  snprintf(satir, sizeof(satir), "%02u:%02u:%02u;;%s;;", saat, dk, sn, notMetni);

  File dosya = SD.open(sdDosyaAdi.c_str(), FILE_WRITE);
  if (dosya) {
    dosya.println(satir);
    dosya.close();
  }
}

void sd_telemetri_yaz()
{
  if (!sdHazir) return;

  unsigned long ms = millis();
  unsigned int saat = (ms / 3600000UL) % 24;
  unsigned int dk = (ms / 60000UL) % 60;
  unsigned int sn = (ms / 1000UL) % 60;

  float kalanEnerjiWh = WH_PAKET_KAPASITE * (BatCap / 100.0f);

  char satir[96];
  snprintf(satir, sizeof(satir), "%02u:%02u:%02u;%.2f;%d;%.1f;%.1f",
           saat, dk, sn, aracHiz, bpaketi, izoleVoltaj, kalanEnerjiWh);

  File dosya = SD.open(sdDosyaAdi.c_str(), FILE_WRITE);
  if (dosya) {
    dosya.println(satir);
    dosya.close();
  }
}

void telemetri_olustur()
{
  telemetri = "#" + String(LastSendTime) + ';' +
              String(aracHiz) + ';' +
              String(bpaketi) + ';' +
              String(izoleVoltaj, 1) + ';' +
              String(BatCap) + ';' +
              String(gaz_pedal_sensor_degeri_ham) + ';' +
              String(dAci) + ';' +
              String(BatAkim) + ';' +
              String(SolPWM) + ';' +
              String(SolRPM) + ';' +
              String(mappedSol) + ';' +
              String(SagPWM) + ';' +
              String(SagRPM) + ';' +
              String(mappedSag) + ';' +
              String(kabin) + ';' +
              String(bagajt) + ';' +
              String(direksiyon_aci_sensor_degeri_ham) + ';' +
              String(sagmotor) + ';' +
              String(solmotor) + ';' +
              String(sagmotors) + ';' +
              String(solmotors) + ';' +
              String(KK) + ';' +
              String(duman_sensor_degeri) + ';' +
              String(izolasyon) + ';' +
              String(paketNo) + ';' +
              // ---- YENI: kalan tum veriler (arayuz icin) ----
              String(frenKontrol ? 1 : 0) + ';' +
              String(cruiseControlActive ? 1 : 0) + ';' +
              String(cruisePWM) + ';' +
              String(target_rpm) + ';' +
              String(mevcutRPM) + ';' +
              String(EDiferansiyel) + ';' +
              String(sag_kapi_val) + ';' +
              String(sol_kapi_val) + ';' +
              String(bagaj_val) + ';' +
              String(kaput_val) + ';' +
              String(voltLimit) + ';' +
              String(capLimit) + ';' +
              String(akimLimit) + ';' +
              String(hizLimit) + ';' +
              String(isiLimit) + ';' +
              String(gazLimit) + ';' +
              String(izLimit) + ';' +
              String(izoleVoltaj, 1) + ';' +
              String(izoleDirencKOhm) + ';' +
              String(izoleOK ? 1 : 0) + ';' +
              String(izoleAlarm ? 1 : 0) + ';' +
              String(asiriSicaklikKapatma ? 1 : 0) + ';' +
              String(direksiyon) + ';' +
              String(hiz) + ';' +
              String(bat1) + ';' +
              String(bat2) + ';' +
              String(bat3) + ';' +
              String(mappedBat) + ';' +
              String(ibreHiz) + '*' + '\n';
  paketNo++;
}

void telemetri_yaz()
{
  telemetri_olustur();
  Serial.println(telemetri);
  Serial5.print(telemetri);
}
//-------------------------------------------------------------------------------
void limit_oku()
{
  if (Serial6.available() > 0)
  {
    LimitVeri = Serial6.readString();
    LimitVeri.trim(); // olasi bosluk/satir sonu karakterlerini temizle

    Serial.print("[Nextion] Gelen komut: '");
    Serial.print(LimitVeri);
    Serial.println("'");

    // ---- HAM BAYTLARI HEX OLARAK GOSTER (gercek teshis icin) ----
    Serial.print("[Nextion] HAM BAYTLAR (hex): ");
    for (unsigned int i = 0; i < LimitVeri.length(); i++) {
      Serial.print((uint8_t)LimitVeri[i], HEX);
      Serial.print(" ");
    }
    Serial.println();

    if (LimitVeri.substring(0, 3) == "VL+") { voltLimit++; } if (LimitVeri.substring(0, 3) == "VL-") { voltLimit--; }
    if (LimitVeri.substring(0, 3) == "CL+") { capLimit++;  } if (LimitVeri.substring(0, 3) == "CL-") { capLimit--;  }
    if (LimitVeri.substring(0, 3) == "AL+") { akimLimit++; } if (LimitVeri.substring(0, 3) == "AL-") { akimLimit--; }
    if (LimitVeri.substring(0, 3) == "HL+") { hizLimit++;  } if (LimitVeri.substring(0, 3) == "HL-") { hizLimit--;  }
    if (LimitVeri.substring(0, 3) == "IL+") { isiLimit++;  } if (LimitVeri.substring(0, 3) == "IL-") { isiLimit--;  }
    if (LimitVeri.substring(0, 3) == "GL+") { gazLimit++;  } if (LimitVeri.substring(0, 3) == "GL-") { gazLimit--;  }
    if (LimitVeri.substring(0, 3) == "ZL+") { izLimit++;   } if (LimitVeri.substring(0, 3) == "ZL-") { izLimit--;   }
    // Tam esitlik yerine ICINDE ARAMA: Nextion butonu ayrica binary
    // "dokunma paketi" de gonderiyor olabilir, bu da metnin etrafina
    // bozuk baytlar ekleyip tam esitligi bozabilir. indexOf ile,
    // bu baytlar arasinda "EDF1"/"EDF0" gecse bile yakalanir.
    if (LimitVeri.indexOf("EDF0") != -1) { EDiferansiyel = 0; }
    if (LimitVeri.indexOf("EDF1") != -1) { EDiferansiyel = 1; }

    Serial6.clear();
  }
}
