// ESP32 - JK-BMS (JIKONG) BLE OKUYUCU -> Teensy UART koprusu
//
// Amac: JK-BMS'e (JK-BD6A20S15P, JK02/24S protokol ailesi) telefon
// uygulamasi olmadan, dogrudan BLE (Bluetooth Low Energy) uzerinden
// baglanip veri okumak, ve sonucu Teensy'ye (AnaBeyinTEENSY) duz bir
// UART hattindan bu projedeki diger uydu kartlarla (bkz. IZOLE.ino,
// SicaklikRaspberryPiPicoH.ino) AYNI paket desende iletmek:
//   "#toplamVoltaj,akim,soc,minCell,maxCell,ortCell,temp1,temp2,mosTemp,uyariBitmask*\n"
//
// PROTOKOL KAYNAGI: JK-BMS BLE (JK02) protokolu tahmine dayali YAZILMADI -
// syssi/esphome-jk-bms (acik kaynak, binlerce kullanicida dogrulanmis)
// projesindeki components/jk_bms_ble/jk_bms_ble.cpp dosyasindan birebir
// alindi: BLE servis/characteristic UUID'leri, istek cercevesi (AA 55 90 EB...),
// cevap cercevesi (55 AA EB 90..., 300 bayt, basit 8-bit toplam checksum) ve
// alan (field) ofsetleri.
//
// DONANIM BAGLANTISI (ESP32 <-> Teensy, duz UART - RS485 DEGIL):
//   ESP32 TX2 (varsayilan GPIO17) -> Teensy pin 21 (Serial5 RX)
//   ESP32 RX2 (varsayilan GPIO16) -> Teensy pin 20 (Serial5 TX)
//   ESP32 GND                     -> Teensy GND (ORTAK TOPRAK SART)
// Bu, telemetrinin de kullandigi AYNI fiziksel port (Serial5) - Teensy'de
// TelemBms degiskeni 2 yapilinca bu port telemetriden BMS'e gecer, 1
// yapilinca telemetriye geri doner (bkz. AnaBeyinTEENSY.ino loop()).
// NOT: ESP32 3.3V lojik, Teensy 4.1 de 3.3V lojik - dogrudan baglanabilir,
// seviye cevirici gerekmiyor.
//
// ONEMLI - ILK TEST ONCESI:
//   1) JK BMS telefon uygulamasindan (varsa) TAMAMEN CIKIS yapin / Bluetooth
//      baglantisini kapatin - JK-BMS ayni anda sadece TEK BLE istemciye izin
//      verir, uygulama bagliyken ESP32 baglanamaz.
//   2) BLE_HEDEF_AD_PARCASI degiskenini kendi cihazinizin reklam adina gore
//      kontrol edin (Serial monitorde "Bulunan BLE cihazi" satirlarini izleyin,
//      gercek adi gorup gerekirse buraya yazin).
//   3) frame_version: JK-BD6A20S15P 8S-20S araligini destekler, bu da JK02
//      "24S" cerceve ailesine girer (offset=0). 32S bir BMS'iniz varsa
//      FRAME_OFFSET'i 16 yapmaniz gerekir (asagida aciklamali).

#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

// ---- Teensy'ye giden UART (ESP32 UART2) ----
#define TEENSY_TX_PIN 17
#define TEENSY_RX_PIN 16
#define TEENSY_BAUD   115200

// ---- Durum LED'i (ESP32 karti uzerindeki gomulu LED) ----
// Coğu ESP32-WROOM gelistirme kartinda gomulu LED GPIO2'dedir. Kartinizda
// baska bir pinde ise (ya da hic yoksa) burayi degistirin.
// Tarama sirasinda yanip soner, baglanti kurulunca SABIT yanar, kopunca
// tekrar yanip sonmeye doner.
#define LED_PIN 2

// ---- BLE hedef filtresi ----
// DOGRULANDI: c8:47:80:11:0e:dd gercek BMS - baglanildi ve mantikli JK02
// "settings" degerleri (Cell UVP 2.60V, Cell OVP 3.60V, LiFePO4 icin dogru
// araliklar) alindi. "Quarter" (4a:f9) alakasiz baska bir cihazdi - servis
// UUID 0xFFE0 JK-BMS'e ozel degil, jenerik BLE-UART modullerinde de var.
String BLE_HEDEF_MAC = "c8:47:80:11:0e:dd";
String BLE_HEDEF_AD_PARCASI = "";

// ---- JK-BMS BLE servis/characteristic (esphome-jk-bms kaynagindan) ----
static BLEUUID SERVICE_UUID((uint16_t)0xFFE0);
static BLEUUID CHAR_UUID((uint16_t)0xFFE1);

// ---- JK02 cerceve ailesi ----
// DOGRULANDI (tam 300 bayt dump elle cozuldu): bu JK-BD6A20S15P fiziksel
// olarak 20S olmasina ragmen, firmware'i HER ZAMAN 32-hucreli "JK02_32S"
// cerceve formatini kullaniyor (20 gercek + 12 bos slot) - FRAME_OFFSET=0
// (24S) ile toplamVoltaj/akim/SOC hep sacma cikiyordu (idx150'deki gercek
// 32S offsetiyle toplamVoltaj=67.135V, akim=9.230A dogru okundu, hücre
// sayisindan bagimsiz - S-sayisi degil, firmware surumu belirliyor).
#define FRAME_OFFSET 16
#define BMS_HUCRE_SAYISI (24 + (FRAME_OFFSET / 2))

#define BMS_MIN_FRAME 300
#define BMS_BUF_MAX   400 // esphome kaynagindaki MAX_RESPONSE_SIZE (384+16) ile ayni
uint8_t bleBuf[BMS_BUF_MAX];
int bleBufLen = 0;

BLEClient  *pClient = nullptr;
BLERemoteCharacteristic *pChar = nullptr;
BLEAdvertisedDevice *hedefCihaz = nullptr;

volatile bool baglandi = false;
volatile bool taraOldu = false;
unsigned long sonIstekMs = 0;
#define ISTEK_ARALIK_MS 2000

// ---- Ayristirilan BMS degerleri ----
float bmsToplamVoltaj = 0, bmsAkim = 0;
int bmsSOC = 0;
float bmsMinCell = 0, bmsMaxCell = 0, bmsOrtCell = 0;
float bmsTemp1 = 0, bmsTemp2 = 0, bmsMosTemp = 0;
uint32_t bmsUyariBitmask = 0;

//-----------------------------------------------------------------
uint8_t jkCrc(const uint8_t *data, uint16_t len)
{
  uint8_t toplam = 0;
  for (uint16_t i = 0; i < len; i++) toplam += data[i];
  return toplam;
}
//-----------------------------------------------------------------
#define COMMAND_CELL_INFO   0x96
#define COMMAND_DEVICE_INFO 0x97

// esphome build_frame(komut,0,0) ile ayni cerceve - komut parametreli, hem
// CELL_INFO (0x96) hem DEVICE_INFO (0x97) icin kullanilir.
void jkKomutGonder(uint8_t komut)
{
  if (pChar == nullptr || !baglandi) return;

  uint8_t frame[20] = {0};
  frame[0] = 0xAA;
  frame[1] = 0x55;
  frame[2] = 0x90;
  frame[3] = 0xEB;
  frame[4] = komut;
  frame[5] = 0x00; // deger uzunlugu
  // frame[6..18] = 0
  frame[19] = jkCrc(frame, 19);

  pChar->writeValue(frame, 20, false); // write-without-response (esphome ile ayni)
}

void jkIstekGonder()
{
  jkKomutGonder(COMMAND_CELL_INFO);
}
//-----------------------------------------------------------------
uint16_t jk16(const uint8_t *d, size_t i) { return ((uint16_t)d[i + 1] << 8) | (uint16_t)d[i + 0]; }
uint32_t jk32(const uint8_t *d, size_t i) { return ((uint32_t)jk16(d, i + 2) << 16) | (uint32_t)jk16(d, i + 0); }

// Bu BMS'te bagli olmayan sicaklik sensorleri icin 0xF830 (ham int16 -2000)
// "sensor yok" sentineli gonderiyor - gercek sicaklik hicbir zaman -190C
// altina inemeyecegi icin bunu 0 olarak isaretliyoruz.
float bmsSicaklikCoz(int16_t ham)
{
  if (ham <= -1900) return 0.0f;
  return (float)ham * 0.1f;
}
//-----------------------------------------------------------------
void jkCerceveIsle(const uint8_t *data, size_t len)
{
  if (len < (size_t)(150 + FRAME_OFFSET * 2)) {
    Serial.println("[BMS-BLE] Cerceve cok kisa, atlandi");
    return;
  }

  // Cerceve tipi (data[4]): 0x01=ayarlar, 0x02=hucre bilgisi (bizim
  // istedigimiz), 0x03=cihaz bilgisi, 0x05=logbook. Baglanti sonrasi BMS
  // kendiliginden 0x01/0x03 da gonderiyor - SADECE 0x02'yi isle.
  if (data[4] != 0x02) return;

  int offset = FRAME_OFFSET; // hucre/direnc bloklari icin (2 baytlik adim)

  float minV = 100.0f, maxV = -100.0f, toplamV = 0;
  int etkinHucre = 0;
  for (int i = 0; i < BMS_HUCRE_SAYISI; i++) {
    float v = (float)jk16(data, i * 2 + 6) * 0.001f;
    if (v > 0) {
      toplamV += v;
      etkinHucre++;
      if (v < minV) minV = v;
    }
    if (v > maxV) maxV = v;
  }
  bmsMinCell = (etkinHucre > 0) ? minV : 0;
  bmsMaxCell = maxV;
  bmsOrtCell = (etkinHucre > 0) ? (toplamV / etkinHucre) : 0;

  int offset2 = offset * 2; // 118+ alanlar icin (esphome'daki "offset = offset*2" adimi)

  bmsToplamVoltaj = (float)jk32(data, 118 + offset2) * 0.001f;               // Battery voltage
  bmsAkim         = (float)(int32_t)jk32(data, 126 + offset2) * 0.001f;      // Charge current (+sarj/-desarj)
  if (bmsAkim < 0) bmsAkim = 0; // eksi (desarj) degerler yerine 0 gosterilsin
  bmsSOC          = data[141 + offset2];                                     // State of charge %

  // Bu BMS'te sicaklik sensorleri fiziksel olarak bagli/kalibre degil -
  // BMS bos sensor icin sentinel deger 0xF830 (int16 -2000 -> *0.1 = -200.0C)
  // gonderiyor. Bunu 0 olarak isaretliyoruz (gercek -200C olamayacagi icin).
  bmsTemp1   = bmsSicaklikCoz((int16_t)jk16(data, 130 + offset2));
  bmsTemp2   = bmsSicaklikCoz((int16_t)jk16(data, 132 + offset2));

  if (FRAME_OFFSET != 0) {
    // JK02_32S: MOS sicakligi 112'de, hata bitmaski 134'te 32 bit
    bmsMosTemp = bmsSicaklikCoz((int16_t)jk16(data, 112 + offset2));
    bmsUyariBitmask = jk32(data, 134 + offset2);
  } else {
    // JK02_24S: MOS sicakligi 134'te, hata bitmaski 136'da 16 bit
    bmsMosTemp = bmsSicaklikCoz((int16_t)jk16(data, 134 + offset2));
    bmsUyariBitmask = jk16(data, 136 + offset2);
  }

  Serial.print("[BMS-BLE] Sarj akimi: ");
  Serial.print(bmsAkim, 3);
  Serial.println(" A");

  Serial.print("[BMS-BLE] En yuksek hucre: ");
  Serial.print(bmsMaxCell, 3);
  Serial.print(" V   En dusuk hucre: ");
  Serial.print(bmsMinCell, 3);
  Serial.println(" V");

  // ---- Teensy'ye paket gonder (izole_oku() ile ayni desen) ----
  Serial2.print('#');
  Serial2.print(bmsToplamVoltaj, 3); Serial2.print(',');
  Serial2.print(bmsAkim, 3);         Serial2.print(',');
  Serial2.print(bmsSOC);             Serial2.print(',');
  Serial2.print(bmsMinCell, 3);      Serial2.print(',');
  Serial2.print(bmsMaxCell, 3);      Serial2.print(',');
  Serial2.print(bmsOrtCell, 3);      Serial2.print(',');
  Serial2.print(bmsTemp1, 1);        Serial2.print(',');
  Serial2.print(bmsTemp2, 1);        Serial2.print(',');
  Serial2.print(bmsMosTemp, 1);      Serial2.print(',');
  Serial2.print(bmsUyariBitmask);
  Serial2.print("*\n");
}
//-----------------------------------------------------------------
// BLE notify paketleri MTU'ya (genelde ~20 bayt) bolunmus gelir - tam
// cerceve (300 bayt) birikene kadar arabellekte toplanir (esphome assemble()
// ile ayni mantik).
void bleNotifyIsle(uint8_t *pData, size_t length)
{
  if (bleBufLen > BMS_BUF_MAX) {
    Serial.println("[BMS-BLE] Cerceve gecersiz uzunlukta, atlandi");
    bleBufLen = 0;
  }
  if (bleBufLen + (int)length > (int)sizeof(bleBuf)) {
    bleBufLen = 0; // tasma - resetle
  }

  // Her yeni preambulde (0x55 0xAA 0xEB 0x90) arabellek sifirlanir.
  if (length >= 4 && pData[0] == 0x55 && pData[1] == 0xAA && pData[2] == 0xEB && pData[3] == 0x90) {
    bleBufLen = 0;
  }

  memcpy(bleBuf + bleBufLen, pData, length);
  bleBufLen += length;

  if (bleBufLen >= BMS_MIN_FRAME) {
    const uint16_t frameSize = 300; // esphome kaynagindaki gibi sabit 300
    uint8_t hesaplanan = jkCrc(bleBuf, frameSize - 1);
    uint8_t gelen = bleBuf[frameSize - 1];
    if (hesaplanan != gelen) {
      Serial.print("[BMS-BLE] Checksum hatasi: 0x");
      Serial.print(hesaplanan, HEX); Serial.print(" != 0x"); Serial.println(gelen, HEX);
    } else {
      jkCerceveIsle(bleBuf, frameSize);
    }
    bleBufLen = 0;
  }
}
//-----------------------------------------------------------------
static void notifyCallback(BLERemoteCharacteristic *pBLERemoteCharacteristic, uint8_t *pData, size_t length,
                            bool isNotify)
{
  bleNotifyIsle(pData, length);
}
//-----------------------------------------------------------------
class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient *pclient) override {}
  void onDisconnect(BLEClient *pclient) override
  {
    baglandi = false;
    digitalWrite(LED_PIN, LOW); // baglanti koptu - LED tekrar yanip sonmeye donecek
    Serial.println("[BMS-BLE] Baglanti koptu, yeniden taranacak");
  }
};
MyClientCallback clientCallback; // tek nesne, her denemede yeniden olusturulmuyor
//-----------------------------------------------------------------
bool jkBaglan()
{
  Serial.print("[BMS-BLE] Baglaniliyor: ");
  Serial.println(hedefCihaz->getAddress().toString().c_str());

  if (pClient == nullptr) {
    pClient = BLEDevice::createClient();
    pClient->setClientCallbacks(&clientCallback);
  } else if (pClient->isConnected()) {
    pClient->disconnect();
  }

  if (!pClient->connect(hedefCihaz)) {
    Serial.println("[BMS-BLE] Baglanti basarisiz");
    return false;
  }

  BLERemoteService *pService = pClient->getService(SERVICE_UUID);
  if (pService == nullptr) {
    Serial.println("[BMS-BLE] 0xFFE0 servisi bulunamadi - bu bir JK-BMS mi?");
    pClient->disconnect();
    return false;
  }

  pChar = pService->getCharacteristic(CHAR_UUID);
  if (pChar == nullptr) {
    Serial.println("[BMS-BLE] 0xFFE1 characteristic bulunamadi");
    pClient->disconnect();
    return false;
  }

  if (pChar->canNotify()) {
    pChar->registerForNotify(notifyCallback);
  }

  Serial.println("[BMS-BLE] Baglandi, notify kayitli");
  digitalWrite(LED_PIN, HIGH); // baglandi - LED sabit yansin
  baglandi = true;
  bleBufLen = 0;

  // ONEMLI: notify kaydindan sonra ilk istek HEMEN gonderiliyor (esphome de
  // REG_FOR_NOTIFY_EVT aninda ayni sekilde yapiyor). Ayrica esphome ILK
  // once DEVICE_INFO (0x97) istiyor, CELL_INFO (0x96) degil - BMS bu
  // "el sikisma" komutunu bekliyor olabilir, onsuz surekli kendiliginden
  // settings/device-info cercevesi gonderip CELL_INFO'ya hic yanit vermedi.
  delay(200); // notify aboneligi karsi tarafta islensin diye kisa bekleme
  jkKomutGonder(COMMAND_DEVICE_INFO);
  delay(150);
  jkIstekGonder(); // CELL_INFO
  sonIstekMs = millis();

  return true;
}
//-----------------------------------------------------------------
class AdvertisedDeviceCallback : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override
  {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // her cihaz bulundugunda LED'i ters cevir -> arama sirasinda yanip soner

    Serial.print("[BMS-BLE] Bulunan BLE cihazi: ");
    Serial.println(advertisedDevice.toString().c_str());

    if (BLE_HEDEF_MAC.length() > 0) {
      // MAC adresi sabitlenmisse SADECE o cihaza baglan, baska hicbir
      // filtreye bakma - yanlis cihaza baglanma riskini tamamen kaldirir.
      String bulunanMac = String(advertisedDevice.getAddress().toString().c_str());
      bulunanMac.toLowerCase();
      String hedefMacKucuk = BLE_HEDEF_MAC;
      hedefMacKucuk.toLowerCase();
      if (bulunanMac != hedefMacKucuk) return;

      Serial.println("[BMS-BLE] -> Hedef MAC ile eslesti, tarama durduruluyor");
      BLEDevice::getScan()->stop();
      if (hedefCihaz != nullptr) delete hedefCihaz;
      hedefCihaz = new BLEAdvertisedDevice(advertisedDevice);
      taraOldu = true;
      return;
    }

    // ONEMLI: 0xFFE0 servis UUID'si TEK BASINA guvenilir degil (jenerik
    // BLE-UART modullerinde de var) - isim filtresi verilmisse SADECE isme
    // gore eslestir, servis UUID'sine bakma (yanlis cihaza baglanmayi onler).
    bool adEslesti = BLE_HEDEF_AD_PARCASI.length() > 0 && advertisedDevice.haveName() &&
                     String(advertisedDevice.getName().c_str()).indexOf(BLE_HEDEF_AD_PARCASI) != -1;
    bool servisEslesti = BLE_HEDEF_AD_PARCASI.length() == 0 && advertisedDevice.haveServiceUUID() &&
                          advertisedDevice.isAdvertisingService(SERVICE_UUID);

    if (servisEslesti || adEslesti) {
      Serial.println("[BMS-BLE] -> JK-BMS olarak eslesti, tarama durduruluyor");
      BLEDevice::getScan()->stop();
      if (hedefCihaz != nullptr) delete hedefCihaz;
      hedefCihaz = new BLEAdvertisedDevice(advertisedDevice);
      taraOldu = true;
    }
  }
};
AdvertisedDeviceCallback advCallback; // tek nesne, her taramada yeniden olusturulmuyor
//-----------------------------------------------------------------
void bleTaramaBaslat()
{
  Serial.println("[BMS-BLE] BLE taraniyor...");
  taraOldu = false;
  BLEScan *pScan = BLEDevice::getScan();
  pScan->setActiveScan(true);
  pScan->start(5, false); // 5 saniye tara
}
//-----------------------------------------------------------------
void setup()
{
  Serial.begin(115200);   // USB debug
  Serial2.begin(TEENSY_BAUD, SERIAL_8N1, TEENSY_RX_PIN, TEENSY_TX_PIN); // Teensy hatti

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.println("[BMS-BLE] Baslatiliyor...");
  BLEDevice::init("");
  BLEDevice::getScan()->setAdvertisedDeviceCallbacks(&advCallback);

  bleTaramaBaslat();
}
//-----------------------------------------------------------------
void loop()
{
  if (taraOldu && !baglandi) {
    if (!jkBaglan()) {
      delay(2000);
      bleTaramaBaslat();
    }
  }

  if (!baglandi && !taraOldu) {
    bleTaramaBaslat();
  }

  if (baglandi && (millis() - sonIstekMs >= ISTEK_ARALIK_MS)) {
    sonIstekMs = millis();
    jkIstekGonder();
  }
}
