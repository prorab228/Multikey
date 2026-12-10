#include "HardwareSerial.h"
#include "WString.h"
#include "OneWireLite.h"
#include "Key.h"
#include "Config.h"

#if MULTYKEY_ONEWIRE_EMU
#include <Arduino.h>
// На ESP32 clockCyclesPerMicrosecond() — runtime-функция, поэтому
// constexpr-литералы OneWireHub не собираются на GCC 13. Фиксируем 160 МГц.
#undef microsecondsToClockCycles
#define microsecondsToClockCycles(a) ((a) * 160L)
// Локальная минимальная копия OneWireHub (GPLv3) с этим же фиксом.
#include "src/OneWireHub/OneWireHub.h"
#include "src/OneWireHub/DS2401.h"  // Serial Number
#endif

#define iButtonPort PIN_IBUTTON

#if MULTYKEY_ONEWIRE_EMU
auto hub = OneWireHub(iButtonPort);
#endif

OneWireLite ibutton(iButtonPort);

class iButton {
public:
  String message;
  void ClearMessage() {
    message = "";
  }
  String GetMessage() {
    return message;
  }

  enum emRWType { rwUnknown,
                  TM01,
                  RW1990_1,
                  RW1990_2,
                  TM2004,
                  T5557,
                  EM4305 };  // тип болванки

  emRWType keyRWType;


  void Emulate(byte Key[8]) {
#if MULTYKEY_ONEWIRE_EMU
    auto ds1990A = DS2401(Key[0], Key[1], Key[2], Key[3], Key[4], Key[5], Key[6]);
    hub.attach(ds1990A);  // always online
    hub.poll();
#else
    (void)Key;
    message = "Dallas emu off";
#endif
  }
  void StopEmulate() {
#if MULTYKEY_ONEWIRE_EMU
    hub.detach(0);  //Работаем с 1 ключем
#endif
  }


  /// ЧТЕНИЕ И ЗАПИСЬ ///

  // Отправка команды iButton
  void ibuttonCommand(uint8_t command, boolean sk, boolean rs) {
    if (sk) ibutton.skip();
    if (rs) ibutton.reset();
    ibutton.write(command);
  }


  // Побайтовая запись нового ID
  void writeByte(byte data) {
    for (int data_bit = 0; data_bit < 8; data_bit++) {
      digitalWrite(iButtonPort, LOW);
      pinMode(iButtonPort, OUTPUT);
      if (data & 1) delayMicroseconds(60);
      pinMode(iButtonPort, INPUT);
      digitalWrite(iButtonPort, HIGH);
      delay(10);
      data = data >> 1;
    }
  }

  bool WriteKeyHard(byte newKey[8]) {
    /*ibuttonCommand(0x33, 1, 1);
    Serial.print("Old ID: ");
    for (byte x = 0; x < 8; x++) {
      Serial.print(ibutton.read(), HEX);
      Serial.print(' ');
    }
    ibuttonCommand(0xD1, 1, 1);*/
    // устанавливаем на линии логический 0
    digitalWrite(iButtonPort, LOW);
    pinMode(iButtonPort, OUTPUT);
    delayMicroseconds(60);
    pinMode(iButtonPort, INPUT);
    digitalWrite(iButtonPort, HIGH);
    delay(10);
    /*Serial.print("  New ID: ");
    for (byte x = 0; x < 8; x++) {
      Serial.print(newKey[x], HEX);
      Serial.print(' ');
    }*/
    ibuttonCommand(0xD5, 1, 1);
    Serial.print("Writing... ");
    for (byte x = 0; x < 8; x++) {
      writeByte(newKey[x]);
      Serial.print('*');
    }
    //Serial.println(F(" OK!"));
    ibuttonCommand(0xD1, 0, 1);
    // устанавливаем на линии логическую 1
    digitalWrite(iButtonPort, LOW);
    pinMode(iButtonPort, OUTPUT);
    delayMicroseconds(10);
    pinMode(iButtonPort, INPUT);
    digitalWrite(iButtonPort, HIGH);
    message += " Hard";
    return true;
  }

  /*int writeByte(byte data) {
    int data_bit;
    for (data_bit = 0; data_bit < 8; data_bit++) {
      if (data & 1) {
        digitalWrite(iButtonPort, LOW);
        pinMode(iButtonPort, OUTPUT);
        delayMicroseconds(60);
        pinMode(iButtonPort, INPUT);
        digitalWrite(iButtonPort, HIGH);
        delay(10);
      } else {
        digitalWrite(iButtonPort, LOW);
        pinMode(iButtonPort, OUTPUT);
        pinMode(iButtonPort, INPUT);
        digitalWrite(iButtonPort, HIGH);
        delay(10);
      }
      data = data >> 1;
    }
    return 0;
  }
*/
  /* bool readKey(byte key[8]) {
    if (ibutton.search(key)) {  // Если устройство подключено - считываем
   
      ibutton.reset_search();   // Сбрасываем устройство
      return true;
    }
    return false;
  }*/

  void BurnByte(byte data) {
    for (byte n_bit = 0; n_bit < 8; n_bit++) {
      ibutton.write_bit(data & 1);
      delay(5);          // даем время на прошивку каждого бита до 10 мс
      data = data >> 1;  // переходим к следующему bit
    }
    pinMode(iButtonPort, INPUT);
  }

  void BurnByteMC(byte buf[8]) {
    //шъем первые 4 а потом остальные

    for (byte n_bit = 0; n_bit < 4; n_bit++) {
      ibutton.write_bit(((~buf[0]) >> (7 - n_bit)) & 1);
      delay(5);  // даем время на прошивку каждого бита 5 мс 
    }
    //теперь оставшиеся 4 байта
    for(byte n_byte = 1; n_byte<5; n_byte++) //c 1  по 4
    {
      for (byte n_bit = 0; n_bit < 8; n_bit++) //по 8 бит в каждом
      {
        ibutton.write_bit(((~buf[n_byte]) >> (7 - n_bit)) & 1);
        delay(5);  // даем время на прошивку каждого бита 5 мс
      }
    }
    pinMode(iButtonPort, INPUT);
  }

  void convetr2MC(byte buff[8]) {
    byte data;
    for (byte i = 0; i < 5; i++) {
      data = ~buff[i];
      buff[i] = 0;
      for (byte j = 0; j < 8; j++)
        if ((data >> j) & 1) bitSet(buff[i], 7 - j);
    }
    buff[4] &= 0xf0;
    buff[5] = 0;
    buff[6] = 0;
    buff[7] = 0;
  }


  emRWType getRWtype() {
    byte answer;
    // TM01 это неизвестный тип болванки, делается попытка записи TM-01 без финализации для dallas или c финализацией под cyfral или metacom
    // RW1990_1 - dallas-совместимые RW-1990, RW-1990.1, ТМ-08, ТМ-08v2
    // RW1990_2 - dallas-совместимая RW-1990.2
    // TM2004 - dallas-совместимая TM2004 в доп. памятью 1кб
    // пробуем определить RW-1990.1
    ibutton.reset();
    ibutton.write(0xD1);   // проуем снять флаг записи для RW-1990.1
    ibutton.write_bit(1);  // записываем значение флага записи = 1 - отключаем запись
    delay(10);
    pinMode(iButtonPort, INPUT);
    ibutton.reset();
    ibutton.write(0xB5);  // send 0xB5 - запрос на чтение флага записи
    answer = ibutton.read();
    //Serial.print(F("\n Answer RW-1990.1: ")); Serial.println(answer, HEX);
    if (answer == 0xFE) {
      //Serial.println(F(" Type: dallas RW-1990.1 "));
      return RW1990_1;  // это RW-1990.1
    }
    // пробуем определить RW-1990.2
    ibutton.reset();
    ibutton.write(0x1D);   // пробуем установить флаг записи для RW-1990.2
    ibutton.write_bit(1);  // записываем значение флага записи = 1 - включаем запись
    delay(10);
    pinMode(iButtonPort, INPUT);
    ibutton.reset();
    ibutton.write(0x1E);  // send 0x1E - запрос на чтение флага записи
    answer = ibutton.read();
    if (answer == 0xFE) {
      ibutton.reset();
      ibutton.write(0x1D);   // возвращаем оратно запрет записи для RW-1990.2
      ibutton.write_bit(0);  // записываем значение флага записи = 0 - выключаем запись
      delay(10);
      pinMode(iButtonPort, INPUT);
     // Serial.println(F(" Type: dallas RW-1990.2 "));
      return RW1990_2;  // это RW-1990.2
    }
    // пробуем определить TM-2004
    ibutton.reset();
    ibutton.write(0x33);                          // посылаем команду чтения ROM для перевода в расширенный 3-х байтовый режим
    for (byte i = 0; i < 8; i++) ibutton.read();  // читаем данные ключа
    ibutton.write(0xAA);                          // пробуем прочитать регистр статуса для TM-2004
    ibutton.write(0x00);
    ibutton.write(0x00);          // передаем адрес для считывания
    answer = ibutton.read();      // читаем CRC комманды и адреса
    byte m1[3] = { 0xAA, 0, 0 };  // вычисляем CRC комманды
    if (OneWireLite::crc8(m1, 3) == answer) {
      answer = ibutton.read();  // читаем регистр статуса
      //Serial.print(" status: "); Serial.println(answer, HEX);
     // Serial.println(F(" Type: dallas TM2004"));
      ibutton.reset();
      return TM2004;  // это Type: TM2004
    }
    ibutton.reset();
   // Serial.println(F(" Type: dallas unknown, trying TM-01! "));
    return TM01;  // это неизвестный тип DS1990, нужно перебирать алгоритмы записи (TM-01)
  }

  bool dataIsBurningOK(byte Key[8], byte bitCnt) {
    byte buff[8];
    if (!ibutton.reset()) return false;
    ibutton.write(0x33);
    ibutton.read_bytes(buff, 8);
    if (bitCnt == 36) convetr2MC(buff);
    byte Check = 0;
    for (byte i = 0; i < 8; i++) {
      if (Key[i] == buff[i]) Check++;  // сравниваем код для записи с тем, что уже записано в ключе.
      //Serial.print(buff[i], HEX);
      //Serial.print(":");
    }
    if (Check != 8) return false;  // если коды совпадают, ключ успешно скопирован
    return true;
  }
  bool write2iBtnTM2004(byte Key[8]) {  // функция записи на TM2004
    byte answer;
    bool result = true;
    ibutton.reset();
    ibutton.write(0x3C);  // команда записи ROM для TM-2004
    ibutton.write(0x00);
    ibutton.write(0x00);  // передаем адрес с которого начинается запись
    for (byte i = 0; i < 8; i++) {
      ibutton.write(Key[i]);
      answer = ibutton.read();
      //if (OneWireLite::crc8(m1, 3) != answer){result = false; break;}     // crc не верный
      delayMicroseconds(600);
      ibutton.write_bit(1);
      delay(50);  // испульс записи
      pinMode(iButtonPort, INPUT);
      if (Key[i] != ibutton.read()) {
        result = false;
        break;
      }  //читаем записанный байт и сравниваем, с тем что должно записаться
    }
    if (!result) {
      ibutton.reset();
      message = "The key copy faild";
      return false;
    }
    ibutton.reset();
    message = "The key has copied";
    return true;
  }

  bool write2iBtnRW1990_1_2_TM01(KeyID key, emRWType rwType) {  // функция записи на RW1990.1, RW1990.2, TM-01C(F)
    byte rwCmd, bitCnt = 64, rwFlag = 1;
    switch (rwType) {
      case TM01:
        rwCmd = 0xC1;
        if ((key.getKeyType() == key.keyMetacom) || (key.getKeyType() == key.keyCyfral)) bitCnt = 36;
        break;  //TM-01C(F)
      case RW1990_1:
        rwCmd = 0xD1;
        rwFlag = 0;
        break;                             // RW1990.1  флаг записи инвертирован
      case RW1990_2: rwCmd = 0x1D; break;  // RW1990.2
    }
    ibutton.reset();
    ibutton.write(rwCmd);       // send 0xD1 - флаг записи
    ibutton.write_bit(rwFlag);  // записываем значение флага записи = 1 - разрешить запись
    delay(5);
    pinMode(iButtonPort, INPUT);
    ibutton.reset();
    if (rwType == TM01) ibutton.write(0xC5);
    else ibutton.write(0xD5);  // команда на запись
    if (bitCnt == 36) BurnByteMC(key.ID);
    else
      for (byte i = 0; i < (bitCnt >> 3); i++) {
        if (rwType == RW1990_1) BurnByte(~key.ID[i]);  // запись происходит инверсно для RW1990.1
        else BurnByte(key.ID[i]);
      }
    if (bitCnt == 64) {
      ibutton.write(rwCmd);        // send 0xD1 - флаг записи
      ibutton.write_bit(!rwFlag);  // записываем значение флага записи = 1 - отключаем запись
      delay(5);
      pinMode(iButtonPort, INPUT);
    }

    if (!dataIsBurningOK(key.ID, bitCnt)) {  // проверяем корректность записи
      message = "The key copy faild";
      return false;
    }

    if ((key.getKeyType() == key.keyMetacom) || (key.getKeyType() == key.keyCyfral)) {  //переводим ключ из формата dallas
      ibutton.reset();
      if ((key.getKeyType() == key.keyCyfral)) ibutton.write(0xCA);  // send 0xCA - флаг финализации Cyfral
      else ibutton.write(0xCB);                                      // send 0xCB - флаг финализации metacom
      ibutton.write_bit(1);                                          // записываем значение флага финализации = 1 - перевезти формат
      delay(10);
      pinMode(iButtonPort, INPUT);
    }
    message = "The key has copied";
    return true;
  }




  bool WriteKey(KeyID key) {
    int Check = 0;
    byte addr[8];
    if (!ibutton.search(addr)) {
      ibutton.reset_search();
      return false;
    }

   // Serial.print(F("The new key code is: "));
    for (byte i = 0; i < 8; i++) {
    //  Serial.print(addr[i], HEX);
    //  Serial.print(":");
      if (key.ID[i] == addr[i]) Check++;  // сравниваем код для записи с тем, что уже записано в ключе.
    }

    if (Check == 8) {  // если коды совпадают, ничего писать не нужно
      message = "It is the same key";
      return false;
    }

    //keyType = getKeyType();
    emRWType rwType = getRWtype();  // определяем тип RW-1990.1 или 1990.2 или TM-01
    //Serial.print(F("\n Burning iButton ID: "));
    if (rwType == TM2004) return write2iBtnTM2004(key.ID);  //шьем TM2004
    else {
      if (rwType == RW1990_1 || rwType == RW1990_2) return write2iBtnRW1990_1_2_TM01(key.GetDallasKey(), rwType);  //Если пишем на далаас то перекодируем в даллас
      else return write2iBtnRW1990_1_2_TM01(key, rwType);                                                          //пробуем прошить другие форматы
    }

  }



    // Для диагностики: presence + сырой ROM без проверки CRC.
  bool readRomRaw(byte *addr) {
    if (!ibutton.reset()) return false;
    ibutton.write(0x33);
    ibutton.read_bytes(addr, 8);
    return true;
  }

bool Search(byte Key[8]) {
    byte addr[8];
    if (!ibutton.search(addr)) {
      ibutton.reset_search();
      return false;
    }

    // Ноль/FF — это не ключ, а висящая линия или ложное чтение.
    if (addr[0] == 0x00 || addr[0] == 0xFF) {
      Serial.println(F("iButton: invalid ROM"));
      message = "invalid ROM";
      return false;
    }
    if (OneWireLite::crc8(addr, 7) != addr[7]) {
      Serial.println(F("CRC is not valid!"));
      message = "CRC is not valid!";
      return false;
    }

    for (byte i = 0; i < 8; i++) {
      Serial.print(addr[i], HEX);
      Serial.print(":");
      Key[i] = addr[i];  // копируем прочтенный код в ReadID
    }
    if (addr[0] == 0x01) {  // это ключ формата dallas
      Serial.println(F(" Type: Dallas"));
      message = "Dallas";
      return true;
    }
    switch (addr[0] >> 4) {
      case 1:
        Serial.println(F(" Type: May be cyfral in dallas key"));
        message = "cyfral in dallas key";
        return true;
      case 2:
        Serial.println(F(" Type: May be metacom in dallas key"));
        message = "metacom in dallas key";
        return true;
      default:
        Serial.println(F(" Type: unknown family dallas"));
        message = "unknown family dallas";
        return false;
    }
  }
};
