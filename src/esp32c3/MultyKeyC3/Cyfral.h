//#include "esp32-hal-adc.h"
//#include "user_interface.h"
//#include <driver/adc.h>
#include "AnalogReadFast.h"
#include "Config.h"
class Cyfral {
public:
  int thresholdValue = 1000;
#define CyfralPort PIN_CYFRAL_ADC
#define EmulatePort PIN_EMULATE
#define LiftingPort PIN_IBUTTON_LIFT
  int halfT = 70;  // полупериод


  void SendBitCyfral(bool Bit) {
    digitalWrite(EmulatePort, 1);  //0 на выходе транзисторного ключа

    if (Bit) delayMicroseconds(79);  //Иначе, если 1 - задержка 79,2мкс (>0,6Tп=113us)
    else delayMicroseconds(39);      //Если передаётся 0 задержка 39,6мкс (<0,4Tп=107us)

    digitalWrite(EmulatePort, 0);    //1 на выходе транзисторного ключа
    if (Bit) delayMicroseconds(33);  //Иначе, если 1 - задержка 33,2мкс (<0,4Tп=113us)
    else delayMicroseconds(67);      //Если передаётся 0 задержка 67,2мкс (>0,6Tп=107us)
  }
  void SendKey(byte Key[8]) {

#if MULTYKEY_USE_LIFT
    digitalWrite(LiftingPort, 0);
#endif
    //стартовое слово
    SendBitCyfral(0);
    SendBitCyfral(0);
    SendBitCyfral(0);
    SendBitCyfral(1);

    byte bInd = 0;
    for (int i = 1; i < 5; i++) {
      for (int bInd = 0; bInd < 8; bInd++) {
        bool bit = (((Key[i]) & (0x1 << (7 - bInd))) != 0);  //получаем бит
        SendBitCyfral(bit);
      }
    }
  }

  void Emulate(byte Key[8]) {
#if MULTYKEY_USE_LIFT
    pinMode(LiftingPort, OUTPUT);
#endif
    pinMode(EmulatePort, OUTPUT);
    for (int i = 0; i < 10; i++) {
      SendKey(Key);
    }
  }
  void StopEmulate() {
#if MULTYKEY_USE_LIFT
    pinMode(LiftingPort, INPUT);
#endif
    pinMode(EmulatePort, INPUT);
  }


/*uint16_t analogReadFast(byte pin) //pin просто для совместимости
{
 return  0;//analogRead(6); //4 пин

  //return  adc1_get_raw(ADC1_CHANNEL_4); //4 пин
}*/


  unsigned long pulseACompA1(int Average = 510, unsigned long timeOut = 1500)  //пол цифрал
  {
    bool AcompState;
    unsigned long tEnd = micros() + timeOut;
    do {
      int R = analogReadFast(CyfralPort);  //(CyfralPort);
                                           // Serial.println(R);
                                           // if (R > thresholdValue) return 0;
      if (R > Average) {
        tEnd = micros() + timeOut;
        do {
          // R = analogRead(CyfralPort);
          if (analogReadFast(CyfralPort) < Average) return (unsigned long)(micros() + timeOut - tEnd);  // читаем флаг компаратора
        } while (micros() < tEnd);
        return 0;  //таймаут, импульс не вернуся оратно
      }            // end if
    } while (micros() < tEnd);
    return 0;
  }

  int calcAverage() {
    unsigned long sum = 800;
    unsigned int preADCH = 0, j = 0;
    for (byte i = 0; i < 255; i++) {
      delayMicroseconds(10);
      sum += analogReadFast(CyfralPort);
    }
    sum = sum >> 8;

    unsigned long tSt = 0;
    for (int i = 0; i < 20; i++) {
      tSt += pulseACompA1(sum);
    }
    halfT = tSt / 20;
    /* Serial.print("Aver=");
  Serial.print(sum);
  Serial.print("  Half=");
  Serial.println(halfT);*/
    return sum;
  }


  byte readBit(int aver) {

    int ti = pulseACompA1(aver);
    /*Serial.print("Time =");
    Serial.println(ti);*/
    if ((ti == 0) || (ti > 260)) return 2;
    if (ti > halfT) return 1;
    else return 0;
  }
  //20:A5:24:AC:14:0:0:0  20:B2:96:81:21:0:0:0: 20:53:14:D2:A0:0:0:0:
  bool read_cyfral2(byte* buf) {



    int aver = calcAverage();
    unsigned long tEnd = millis() + 30;

    byte b1 = 1;  //4 бита стартового слова
    byte b2 = 1;
    byte b3 = 1;
    byte b4 = 1;

    do {

      b1 = b2;
      b2 = b3;
      b3 = b4;
      b4 = readBit(aver);
      if (b4 == 2) continue;

      if (b1 == 0 && b2 == 0 && b3 == 0 && b4 == 1) {  //Ожидаем стартовое слово
                                                       // Serial.println("Start");
        buf[0] = 0b00010000;                           //добавляем кодовое слово
      } else continue;

      for (int byteInd = 1; byteInd < 5; byteInd++) {  //читаем 4 байта по 8 бит
        int k = 0;                                     //для подсчета четности
        for (int bitInd = 0; bitInd < 8; bitInd++) {
          byte bit = readBit(aver);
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
    // pinMode(EmulatePort, OUTPUT);
    // digitalWrite(EmulatePort, 0); //Подтягиваем к 0 чтоб легче читалось

    if (!read_cyfral2(addr)) {
      //pinMode(EmulatePort, INPUT); //отпускаем порт
      return false;
    }
    unsigned long tEnd = millis() + 100;
    while ((millis() < tEnd) && !read_cyfral2(buf))
      ;
    // pinMode(EmulatePort, INPUT); //отпускаем порт

    yield();
    for (byte i = 0; i < 8; i++)
      if (addr[i] != buf[i]) return false;
    for (byte i = 0; i < 8; i++) {
      Serial.print(addr[i], HEX);
      Serial.print(":");
      Key[i] = addr[i];  // копируем прочтенный код в ReadID
    }
    Serial.println(F(" Type: Cyfral "));

    return true;
  }
};