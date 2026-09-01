//redensy

//Serial5 Telemetri
//Serial6 Nextion

#include <SD.h>
#include <SPI.h>

const int chipSelect = BUILTIN_SDCARD;
//#define LED_BUILTIN 13

#include <Wire.h>

String str;
int temp1, temp2, temp3, temp4, temp5;

#define pedal A14 //gaz 265-1023
#define sag_motor 14
#define sol_motor 15

#define telemetry Serial5

int ENCODER_REV_COUNT = 1460;

#include <Encoder.h>
#include "EasyNextionLibrary.h"

EasyNex nextion(Serial6);

#define ENCODER_USE_INTERRUPTS
Encoder leftEnc(2, 3);
Encoder rightEnc(4, 5);

float saghiz, solhiz, rightRPM, leftRPM, hiz = 0;
int teleCounter, previousTeleCounter = 0;
int previousMillis, currentMillis = 0;
long rightNew, rightChange;
long leftNew, leftChange;
int packCount;
String telemetryData;

long rightOld, leftOld  = 0;

void setup() {
  Serial.begin(115200);
  telemetry.begin(115200);
  nextion.begin(9600);
  Wire.begin(9);
  Wire.onReceive(receiveEvent);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.print("Initializing SD card...");
  if (!SD.begin(chipSelect)) {
    Serial.println("Card failed, or not present");
    digitalWrite(LED_BUILTIN, HIGH);
  }
  Serial.println("card initialized.");
}

int debug;

void loop() {
  gaz_kontrol();
  speed_calc();
  telemetryWrite();
  nexWrite();
  log();
}

void log(){
  File dataFile = SD.open("datalog.txt", FILE_WRITE);

  if(temp1 > 50){
    dataFile.print("Temp1 TOO HIGH!: ");
    dataFile.print(temp1);
    dataFile.println("C");
  }
  if(temp2 > 50){
    dataFile.print("Temp2 TOO HIGH!: ");
    dataFile.print(temp2);
    dataFile.println("C");
  }
  if(temp3 > 50){
    dataFile.print("Temp3 TOO HIGH!: ");
    dataFile.print(temp3);
    dataFile.println("C");
  }
  if(temp4 > 50){
    dataFile.print("Temp4 TOO HIGH!: ");
    dataFile.print(temp4);
    dataFile.println("C");
  }
  if(temp5 > 50){
    dataFile.print("Temp5 TOO HIGH!: ");
    dataFile.print(temp5);
    dataFile.println("°");
  }
}

void gaz_kontrol(){
  int pedal_val = analogRead(pedal);
  int pwm = map(pedal_val, 265, 1023, 85, 255);
  pwm = constrain(pwm, 85, 255);
  analogWrite(sag_motor, pwm);
  analogWrite(sol_motor, pwm);
}

void telemetryWrite(){
  if(teleCounter - previousTeleCounter >= 100){
    previousTeleCounter = millis();
    packCount++;
    telemetryData = "#," + String(1) + ',' + String(solhiz) + ',' + String(temp1) + ',' + String(saghiz) + ',' + String(temp2) + ',' + String(hiz)
                           + ',' + String(temp3) + ',' + String(8) + ',' + String(temp4) + ',' + String(10) + ',' + String(temp5) + ',' + String(12)
                           + ',' + String(13) + ',' + String(14) + ',' + String(15) + ',' + String(16) + ',' + String(packCount);
    telemetry.println(telemetryData);
    //Serial.println(telemetryData);
  }
  teleCounter = millis();
}

void speed_calc(){
  long rightNew = rightEnc.read();
  long leftNew = leftEnc.read();
  if(currentMillis - previousMillis >= 100){
    previousMillis = millis();

    if (rightNew != rightOld) {
      rightChange = abs(rightNew - rightOld);
      rightOld = rightNew;
    }
    if (leftNew != leftOld) {
      leftChange = abs(leftNew - leftOld);
      leftOld = leftNew;
    }
    
    leftRPM = leftChange*10*60/ENCODER_REV_COUNT/2.9;
    solhiz = abs((((leftRPM/60*1.8)*60)*60)/1000);
    rightRPM = rightChange*600/ENCODER_REV_COUNT/2.9;
    saghiz = abs((((rightRPM/60*1.8)*60)*60)/1000);
    hiz = abs(solhiz + saghiz)/2;
    if(saghiz < 1){saghiz = 0;}
    if(solhiz < 1){solhiz = 0;}
    hiz = constrain(hiz, 0, 999);
    /*Serial.print("Sağ hız: ");
    Serial.println(saghiz);
    Serial.print("Sol hız: ");
    Serial.println(solhiz);
    Serial.print("Sağ RPM: ");
    Serial.println(rightRPM);
    Serial.print("Sol RPM: ");
    Serial.println(leftRPM);
    Serial.print("Hız: ");
    Serial.println(hiz);*/
  }
  currentMillis = millis();
}

void nexWrite(){
  nextion.writeNum("arachizi.val", int(hiz));
  nextion.writeNum("sagteker.val", int(saghiz));
  nextion.writeNum("solteker.val", int(solhiz));
  nextion.writeNum("kabin.val", int(temp1));
  nextion.writeNum("bagaj.val", int(temp2));
  nextion.writeNum("sagmotor.val", int(temp3));
  nextion.writeNum("solmotor.val", int(temp4));
  nextion.writeNum("sagmotors.val", int(temp5));
}

void receiveEvent(int howMany){
  str = "";
  while(Wire.available()) {
    char c = Wire.read();
    if(c == '#'){
      do{
        str += c;
        c = Wire.read();
      }while(c != '*');
      
    }
    
    if(c == '*') {
      str += '*';
      //Serial.println(str);
    }
  }

  int i1 = str.indexOf('<');
  int i2 = str.indexOf('>');
  int i3 = str.indexOf(',');
  int i4 = str.indexOf('-');
  int i5 = str.indexOf('*');

  String temp1Read = str.substring(1, i1);
  String temp2Read = str.substring(i1 + 1, i2);
  String temp3Read = str.substring(i2 + 1, i3);
  String temp4Read = str.substring(i3 + 1, i4);
  String temp5Read = str.substring(i4 + 1, i5);

  temp1 = temp1Read.toInt();
  temp2 = temp2Read.toInt();
  temp3 = temp3Read.toInt();
  temp4 = temp4Read.toInt();
  temp5 = temp5Read.toInt();

  Serial.println(temp1);
  Serial.println(temp2);
  Serial.println(temp3);
  Serial.println(temp4);
  Serial.println(temp5);
  Serial.println();
}

//redensy