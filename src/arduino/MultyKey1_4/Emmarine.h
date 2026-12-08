
#define FreqGen 0

//settings
#define rfidUsePWD 0    // ключ использует пароль для изменения
#define rfidPWD 123456  // пароль для ключа
#define rfidBitRate 2   // Скорость обмена с rfid в kbps
class EM_Marine {
public:
  enum emkeyTypes { keyUnknown,
                    keyDallas,
                    keyTM2004,
                    keyCyfral,
                    keyMetacom,
                    keyEM_Marine };  // тип оригинального ключа

  emkeyTypes keyType;


  enum emRWType { rwUnknown,
                  TM01,
                  RW1990_1,
                  RW1990_2,
                  TM2004,
                  T5557,
                  EM4305 };  // тип болванки

  emRWType keyRWType;

  uint16_t analogReadFast()  //pin просто для совместимости
  {
    uint16_t res;                       // значения которые считываются ацп, может быть [1, 65535]
    system_adc_read_fast(&res, 1, 10);  //костыльное решение проблемы со временем, но работает за 17мкс, а не 80 (значения, колво, adc_clk_div)
    return res;
  }

  int calcAverageU() {
    unsigned long sum = 60;
    for (byte i = 0; i < 255; i++) {
      delayMicroseconds(50);
      sum += analogReadFast();
    }
    sum = sum >> 8;
    return sum;
  }

 /* int calcAverageP(int aver = 510) { // полупериод для метаком
   
    unsigned long tSt = 0;
    for (int i = 0; i < 20; i++) {
      tSt += GetLowPulseDuration(aver);
    }
    return tSt / 20;
  }*/

  bool ReadComp(int aver = 500)
  {
    return analogReadFast() > aver;
  }

  byte ttAComp(int aver = 500, unsigned long timeOut = 7000) {  // pulse 0 or 1 or -1 if timeout
    byte AcompState, AcompInitState;
    //  aver = 5;
    unsigned long tEnd = micros() + timeOut;
    //Serial.println(analogReadFast());
    AcompInitState = ReadComp(aver);  // читаем флаг компаратора
    do {
      //AcompState = ReadComp(aver);  // читаем флаг компаратора
      if (ReadComp(aver) != AcompInitState) {
        //delayMicroseconds(1000 / (rfidBitRate * 4));    // 1/4 Period on 2 kBps = 125 mks

        delayMicroseconds(10);                   // 1/4 Period on 2 kBps = 125 mks
        AcompState  = ReadComp(aver);  // читаем флаг компаратора
        //delayMicroseconds(1000 / (rfidBitRate * 2));  // 1/2 Period on 2 kBps = 250 mks

        delayMicroseconds(100);  // 1/2 Period on 2 kBps = 250 mks
        return AcompState;
      }
    } while (micros() < tEnd);
    return 2;  //таймаут, компаратор не сменил состояние
  }
  byte rfidData[5];
  bool vertEvenCheck(byte* buf) {  // проверка четности столбцов с данными
    byte k;
    k = 1 & buf[1] >> 6 + 1 & buf[1] >> 1 + 1 & buf[2] >> 4 + 1 & buf[3] >> 7 + 1 & buf[3] >> 2 + 1 & buf[4] >> 5 + 1 & buf[4] + 1 & buf[5] >> 3 + 1 & buf[6] >> 6 + 1 & buf[6] >> 1 + 1 & buf[7] >> 4;
    if (k & 1) return false;
    k = 1 & buf[1] >> 5 + 1 & buf[1] + 1 & buf[2] >> 3 + 1 & buf[3] >> 6 + 1 & buf[3] >> 1 + 1 & buf[4] >> 4 + 1 & buf[5] >> 7 + 1 & buf[5] >> 2 + 1 & buf[6] >> 5 + 1 & buf[6] + 1 & buf[7] >> 3;
    if (k & 1) return false;
    k = 1 & buf[1] >> 4 + 1 & buf[2] >> 7 + 1 & buf[2] >> 2 + 1 & buf[3] >> 5 + 1 & buf[3] + 1 & buf[4] >> 3 + 1 & buf[5] >> 6 + 1 & buf[5] >> 1 + 1 & buf[6] >> 4 + 1 & buf[7] >> 7 + 1 & buf[7] >> 2;
    if (k & 1) return false;
    k = 1 & buf[1] >> 3 + 1 & buf[2] >> 6 + 1 & buf[2] >> 1 + 1 & buf[3] >> 4 + 1 & buf[4] >> 7 + 1 & buf[4] >> 2 + 1 & buf[5] >> 5 + 1 & buf[5] + 1 & buf[6] >> 3 + 1 & buf[7] >> 6 + 1 & buf[7] >> 1;
    if (k & 1) return false;
    if (1 & buf[7]) return false;
    //номер ключа, который написан на корпусе
    rfidData[0] = (0b01111000 & buf[1]) << 1 | (0b11 & buf[1]) << 2 | buf[2] >> 6;
    rfidData[1] = (0b00011110 & buf[2]) << 3 | buf[3] >> 4;
    rfidData[2] = buf[3] << 5 | (0b10000000 & buf[4]) >> 3 | (0b00111100 & buf[4]) >> 2;
    rfidData[3] = buf[4] << 7 | (0b11100000 & buf[5]) >> 1 | 0b1111 & buf[5];
    rfidData[4] = (0b01111000 & buf[6]) << 1 | (0b11 & buf[6]) << 2 | buf[7] >> 6;
    return true;
  }

  bool readEM_Marie1(byte* buf) {
    byte ti;
    int aver = calcAverageU();
    /*Serial.print("Aver = ");
    Serial.println(aver);*/
    unsigned long tEnd = millis() + 100;

    byte ones = 0;
    while (ones < 9 && millis() < tEnd) {  // ищем 9 еденичек
      ti = ttAComp(aver);
      //  Serial.print(ti);
      if (ti == 2) return false;  //timeout
      if (ti == 1) ones++;
      else ones = 0;
    }
    // Serial.println("NASHLO");

    for (int i = 0; i < 12; i++)  //12 групп
    {
      byte k = 0;
      int m = micros();
      for (int j = 0; j < 5; j++)  // по 4 байта + бит четности
      {

        ti = ttAComp(aver);

        k += ti;
        if (ti) bitSet(buf[i / 2], 7 - (j + i % 2));
        else bitClear(buf[i / 2], 7 - (j + i % 2));
       // Serial.print(ti);
        /*Serial.print(" ");
          Serial.print(micros() - m);
          Serial.print(" ");
          m = micros();*/
      }
      if (k % 2 != 0) return false;
    }

   /* for (int i = 0; i < 8; i++) {
      Serial.print(buf[i], HEX);
      Serial.print(" ");
    }*/
    Serial.println();
    if (ti == 2) return false;  //timeout
    return vertEvenCheck(buf);
  }


  bool readEM_Marie(byte* buf) {
    int aver = calcAverageU();
   /* Serial.print("Aver = ");
    Serial.println(aver);*/
    unsigned long tEnd = millis() + 500;
    byte ti;
    byte j = 0, k = 0;
   // Serial.print("Ti = ");
    for (int i = 0; i < 64; i++) {  // читаем 64 bit
      ti = ttAComp(aver);
      if (millis() > tEnd) {
          ti = 2;
          break;
      }
     // Serial.print(ti);
      if (ti == 2) break;          //timeout
      if ((ti == 0) && (i < 9)) {  // если не находим 9 стартовых единиц - начинаем сначала
        if (millis() > tEnd) {
          ti = 2;
          break;
        }  //timeout
        i = -1;
        j = 0;
        continue;
      }


      if ((i > 8) && (i < 59)) {  //начиная с 9-го бита проверяем контроль четности каждой строки
        if (ti) k++;              // считаем кол-во единиц
        if ((i - 9) % 5 == 4) {   // конец строки с данными из 5-и бит,
          if (k & 1) {            //если нечетно - начинаем сначала
            i = -1;
            j = 0;
            k = 0;
            continue;
          }
          k = 0;
        }
      }
      if (ti) bitSet(buf[i >> 3], 7 - j);
      else bitClear(buf[i >> 3], 7 - j);
      j++;
      if (j > 7) j = 0;
    }
    /*for (int i = 0; i < 8; i++) {
      Serial.print(buf[i], HEX);
      Serial.print(" ");
    }
    Serial.println();*/
    if (ti == 2) return false;  //timeout
    return vertEvenCheck(buf);
  }


  byte addr[8];
  byte keyID[8];

  void rfidACsetOn() {
    //включаем генератор 125кГц
    // pinMode(FreqGen, OUTPUT);
    pinMode(D2, OUTPUT);  //Инициализируйте pin как выходной
    // analogWriteRange(qap);
    analogWriteResolution(4);
    analogWriteFreq(125000);
    analogWrite(FreqGen, 10);
  }

  bool searchEM_Marine(bool copyKey = true) {
    //Serial.println("searchEM_Marine");
    //  byte gr = digitalRead(G_Led);
    bool rez = false;
    rfidACsetOn();  // включаем генератор 125кГц и компаратор
    delay(6);       //13 мс длятся переходные прцессы детектора
    if (!readEM_Marie(addr)) {
      if (!copyKey) digitalWrite(FreqGen, LOW);  // отключаем шим
                                                 //      digitalWrite(G_Led, gr);
      return rez;
    }
    rez = true;
    keyType = keyEM_Marine;
    for (byte i = 0; i < 8; i++) {
      if (copyKey) keyID[i] = addr[i];
      Serial.print(addr[i], HEX);
      Serial.print(":");
    }
    Serial.print(F(" ( id "));
    Serial.print(rfidData[0]);
    Serial.print(" key ");
    unsigned long keyNum = (unsigned long)rfidData[1] << 24 | (unsigned long)rfidData[2] << 16 | (unsigned long)rfidData[3] << 8 | (unsigned long)rfidData[4];
    Serial.print(keyNum);
    Serial.println(F(") Type: EM-Marie "));
    if (!copyKey) digitalWrite(FreqGen, LOW);  // отключаем шим
                                               // digitalWrite(G_Led, gr);
    return rez;
  }

  bool Search(byte Key[8])
  {
    bool result = searchEM_Marine();
    if(!result) return false;

    for (byte i = 0; i < 8; i++) {
      Key[i] = keyID[i];
    }
    return true;
  }

  void TxBitRfid(byte data) {
    if (data & 1) delayMicroseconds(54 * 8);
    else delayMicroseconds(24 * 8);
    rfidGap(19 * 8);  //write gap
  }

  void TxByteRfid(byte data) {
    for (byte n_bit = 0; n_bit < 8; n_bit++) {
      TxBitRfid(data & 1);
      data = data >> 1;  // переходим к следующему bit
    }
  }

  void rfidGap(unsigned int tm) {
    digitalWrite(FreqGen, LOW);  // отключаем шим
    delayMicroseconds(tm);
    rfidACsetOn();
    // TCCR2A |= _BV(COM2A0);  // Включить ШИМ COM2A (pin 11)
  }

  bool T5557_blockRead(byte* buf) {
    byte ti;
    byte j = 0, k = 0;
    for (int i = 0; i < 33; i++) {  // читаем стартовый 0 и 32 значащих bit
      ti = ttAComp(2000);
      if (ti == 2) break;  //timeout
      if ((ti == 1) && (i == 0)) {
        ti = 2;
        break;
      }             // если не находим стартовый 0 - это ошибка
      if (i > 0) {  //начиная с 1-го бита пишем в буфер
        if (ti) bitSet(buf[(i - 1) >> 3], 7 - j);
        else bitClear(buf[(i - 1) >> 3], 7 - j);
        j++;
        if (j > 7) j = 0;
      }
    }
    if (ti == 2) return false;  //timeout
    return true;
  }

  bool sendOpT5557(byte opCode, unsigned long password = 0, byte lockBit = 0, unsigned long data = 0, byte blokAddr = 1) {
    TxBitRfid(opCode >> 1);
    TxBitRfid(opCode & 1);  // передаем код операции 10
    if (opCode == 0b00) return true;
    // password
    TxBitRfid(lockBit & 1);  // lockbit 0
    if (data != 0) {
      for (byte i = 0; i < 32; i++) {
        TxBitRfid((data >> (31 - i)) & 1);
      }
    }
    TxBitRfid(blokAddr >> 2);
    TxBitRfid(blokAddr >> 1);
    TxBitRfid(blokAddr & 1);  // адрес блока для записи
    delay(4);                 // ждем пока пишутся данные
    return true;
  }

  bool write2rfidT5557(byte* buf) {
    bool result;
    unsigned long data32;
    delay(6);
    for (byte k = 0; k < 2; k++) {  // send key data
      data32 = (unsigned long)buf[0 + (k << 2)] << 24 | (unsigned long)buf[1 + (k << 2)] << 16 | (unsigned long)buf[2 + (k << 2)] << 8 | (unsigned long)buf[3 + (k << 2)];
      rfidGap(30 * 8);                         //start gap
      sendOpT5557(0b10, 0, 0, data32, k + 1);  //передаем 32 бита ключа в blok k
      Serial.print('*');
      delay(6);
    }
    delay(6);
    rfidGap(30 * 8);  //start gap
    sendOpT5557(0b00);
    delay(4);
    result = readEM_Marie(addr);
    digitalWrite(FreqGen, LOW);  // отключаем шим

    for (byte i = 0; i < 8; i++)
      if (addr[i] != keyID[i]) {
        result = false;
        break;
      }
    if (!result) {
      Serial.println(F(" The key copy faild"));
      //OLED_printError(F("The key copy faild"));
      //Sd_ErrorBeep();
    } else {
      Serial.println(F(" The key has copied successesfully"));
      // OLED_printError(F("The key has copied"), false);
      //  Sd_ReadOK();
      delay(2000);
    }
    //digitalWrite(R_Led, HIGH);
    return result;
  }

  emRWType getRfidRWtype() {
    unsigned long data32, data33;
    byte buf[4] = { 0, 0, 0, 0 };
    rfidACsetOn();                  // включаем генератор 125кГц и компаратор
    delay(13);                      //13 мс длятся переходные процессы детектора
    rfidGap(30 * 8);                //start gap
    sendOpT5557(0b11, 0, 0, 0, 1);  //переходим в режим чтения Vendor ID
    if (!T5557_blockRead(buf)) return rwUnknown;
    data32 = (unsigned long)buf[0] << 24 | (unsigned long)buf[1] << 16 | (unsigned long)buf[2] << 8 | (unsigned long)buf[3];
    delay(4);
    rfidGap(20 * 8);                                                  //gap
    data33 = 0b00000000000101001000000001000000 | (rfidUsePWD << 4);  //конфиг регистр 0b00000000000101001000000001000000
    sendOpT5557(0b10, 0, 0, data33, 0);                               //передаем конфиг регистр
    delay(4);
    rfidGap(30 * 8);                //start gap
    sendOpT5557(0b11, 0, 0, 0, 1);  //переходим в режим чтения Vendor ID
    if (!T5557_blockRead(buf)) return rwUnknown;
    data33 = (unsigned long)buf[0] << 24 | (unsigned long)buf[1] << 16 | (unsigned long)buf[2] << 8 | (unsigned long)buf[3];
    sendOpT5557(0b00, 0, 0, 0, 0);  // send Reset
    delay(6);
    if (data32 != data33) return rwUnknown;
    Serial.print(F(" The rfid RW-key is T5557. Vendor ID is "));
    Serial.println(data32, HEX);
    return T5557;
  }


  bool write2rfid() {
    bool Check = true;
    if (searchEM_Marine(false)) {
      for (byte i = 0; i < 8; i++)
        if (addr[i] != keyID[i]) {
          Check = false;
          break;
        }           // сравниваем код для записи с тем, что уже записано в ключе.
      if (Check) {  // если коды совпадают, ничего писать не нужно
                    // digitalWrite(R_Led, LOW);
        Serial.println(F(" it is the same key. Writing in not needed."));
        // OLED_printError(F("It is the same key"));
        // Sd_ErrorBeep();
        //digitalWrite(R_Led, HIGH);
        delay(1000);
        return false;
      }
    }
    emRWType rwType = getRfidRWtype();  // определяем тип T5557 (T5577) или EM4305
    if (rwType != rwUnknown) Serial.print(F("\n Burning rfid ID: "));
    switch (rwType) {
      case T5557:
        return write2rfidT5557(keyID);
        break;  //пишем T5557
      //case EM4305: return write2rfidEM4305(keyID); break;                  //пишем EM4305
      case rwUnknown: break;
    }
    return false;
  }

  void Emulate(byte buf[8]) {
    Serial.println("Emulatig");
    //TCCR2A &=0b00111111; // отключаем шим
    digitalWrite(FreqGen, LOW);  // отключаем шим
    //FF:A9:8A:A4:87:78:98:6A
    delay(20);
    for (byte k = 0; k < 10; k++) {
      for (byte i = 0; i < 8; i++) {
        for (byte j = 0; j < 8; j++) {
          if (1 & (buf[i] >> (7 - j))) {
            pinMode(FreqGen, INPUT);
            delayMicroseconds(250);
            pinMode(FreqGen, OUTPUT);
            digitalWrite(FreqGen, LOW);  // отключаем шим
            delayMicroseconds(250);
          } else {
            pinMode(FreqGen, OUTPUT);
            digitalWrite(FreqGen, LOW);  // отключаем шим
            delayMicroseconds(250);
            pinMode(FreqGen, INPUT);
            delayMicroseconds(250);
          }
        }
      }
      // delay(1);
    }
  }
};