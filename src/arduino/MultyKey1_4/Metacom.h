#include "user_interface.h"
class Metacom {
public:
  int thresholdValue = 1000;
#define CyfralPort A0
#define EmulatePort 3 
#define LiftingPort 0 
  


  void SendBitMetacom(bool Bit) {

    //берем период за 100 мкс
    digitalWrite(EmulatePort, 1);  //низкий уровень тока

    if (Bit) delayMicroseconds(70);  //1 это удержание 2/3 периода
    else delayMicroseconds(30);

    digitalWrite(EmulatePort, 0);
    if (Bit) delayMicroseconds(30);
    else delayMicroseconds(70);
  }

  void StopEmulate()
  {
    pinMode(LiftingPort, INPUT);
    pinMode(EmulatePort, INPUT);
  }

  void Emulate(byte Key[8]) { //оказывается если ключ не будет подаваться непрерывно, домофон что-то заподозрит
    //все подтяжки
    pinMode(EmulatePort, OUTPUT);
    pinMode(LiftingPort, OUTPUT);
    for(int i=0;i<10;i++)
    {
      SendKey(Key);
    }
  }

  void SendKey(byte Key[8]) {
    
    digitalWrite(LiftingPort, 0);

    //Бит синхронизации и стартовое слово
    digitalWrite(EmulatePort, 0);
    delayMicroseconds(90); // с учетом выключения надо меньше
    //delayMicroseconds(30); // с учетом выключения надо меньше
    SendBitMetacom(0);
    SendBitMetacom(1);
    SendBitMetacom(0);

    byte bInd = 0;
    for (int i = 1; i < 5; i++) {
     // Serial.print(Key[i], HEX);

      for (int bInd = 0; bInd < 8; bInd++) {
        bool bit = (((Key[i]) & (0x1 << (7 - bInd))) != 0);  //получаем бит
        SendBitMetacom(bit);
       // Serial.print(bit);
      }
     // Serial.println(" ");
    }
    //pinMode(0, INPUT);
  }
uint16_t analogReadFast(byte pin) //pin просто для совместимости
{
  uint16_t res; // значения которые считываются ацп, может быть [1, 65535]
  system_adc_read_fast(&res,1,10); //костыльное решение проблемы со временем, но работает за 17мкс, а не 80 (значения, колво, adc_clk_div)
  return res;
}


unsigned long  GetLowPulseDuration(int Average = 510, unsigned long timeOut = 1500)  
  {
    bool AcompState;
    unsigned long tEnd = micros() + timeOut;
    do {
      if (analogReadFast(A0) < Average) { //Если напряжение выше среднего, значит это начало низкого уровня потребления тока
        tEnd = micros() + timeOut;
        do {
          //Если напряжение ниже среднего, значит это конец возвращаем время
          if (analogReadFast(A0) > Average) return (unsigned long)(micros() + timeOut - tEnd);  
        } while (micros() < tEnd);
        return 0;  //таймаут, импульс не вернуся обратно
      }            
    } while (micros() < tEnd);
    return 0;
  }


  int calcAverageU() {
    unsigned long sum = 512;
    for (byte i = 0; i < 255; i++) {
      delayMicroseconds(10);
      sum += analogRead(CyfralPort);
    }
    sum = sum >> 8;
   
   /* Serial.print("Aver=");
  Serial.print(sum);
  Serial.print("  Half=");
  Serial.println(halfT);*/
    return sum;
  }
  int calcAverageP(int aver = 510) { // полупериод для метаком
   
    unsigned long tSt = 0;
    for (int i = 0; i < 20; i++) {
      tSt += GetLowPulseDuration(aver);
    }
    return tSt / 20;
  }


  byte readBit(int aver, int halfT) {

    int ti = GetLowPulseDuration(aver);

    /* Serial.print("Time =");
    Serial.println(ti);*/
    if ((ti == 0) || (ti > 400)) return 2;
    if (ti >= halfT * 2)

    {
      // Serial.print("METAKOM");
      return 3;  // Сигнал синхронизации метаком
    }

    if (ti < halfT) return 1;
    else return 0;
  }
  //20:A5:24:AC:14:0:0:0  20:B2:96:81:21:0:0:0: 20:53:14:D2:A0:0:0:0:
  bool read_metacom2(byte* buf) {
    int aver = calcAverageU();
    int halfT = calcAverageP(aver);
    unsigned long tEnd = millis() + 30;

    byte b1 = 1; //4 бита стартового слова
    byte b2 = 1;
    byte b3 = 1;
    byte b4 = 1;

    do {

      b1 = b2;
      b2 = b3;
      b3 = b4;
      b4 = readBit(aver,halfT);
      if (b4 == 2) continue;
      
      if (b1 == 3 && b2 == 0 && b3 == 1 && b4 == 0) { //Ожидаем стартовое слово
        buf[0] = 0b00100000;  //добавляем кодовое слово
      } else  continue;

      for (int byteInd = 1; byteInd < 5; byteInd++) {  //читаем 4 байта по 8 бит
        int k = 0;                                     //для подсчета четности
        for (int bitInd = 0; bitInd < 8; bitInd++) {
          byte bit = readBit(aver,halfT);
          if (bit == 2) return false;

          if (bit == 1) {
            bitSet(buf[byteInd], 7 - bitInd);
            k++;
          }
        }
        if (k % 2 == 1)  //Проверка четность
        {
          //Serial.print("Fiasko");
          if (byteInd == 4) buf[byteInd]++;  //Последний бит хрен считаешь, поэтому костылим
          else return false;
        }
      }
      return true;
    } while ((millis() < tEnd));
    return false;
  }

    bool Search(byte Key[8]) {
    byte addr[8];
    byte buf[8];
    for (byte i = 0; i < 8; i++) {
      addr[i] = 0;
      buf[i] = 0;
    }

   // pinMode(LiftingPort, OUTPUT);
 //   digitalWrite(LiftingPort, 0); //Подтягиваем к 0 чтоб легче читалось

    if (!read_metacom2(addr)) 
    {
     // pinMode(LiftingPort, INPUT); //отпускаем порт
      return false; //Пытаемся прочитать
    }
    unsigned long tEnd = millis() + 100;
    while ((millis() < tEnd) && !read_metacom2(buf));
    //pinMode(LiftingPort, INPUT); //отпускаем порт

    for (byte i = 0; i < 8; i++)
      if (addr[i] != buf[i]) return false;
    for (byte i = 0; i < 8; i++) {
      Serial.print(addr[i], HEX);
      Serial.print(":");
      Key[i] = addr[i];  // копируем прочтенный код в ReadID
    }
    Serial.println(F(" Type: Metacom "));
    return true;
  }
};