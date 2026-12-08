class KeyID {
public:
  enum emkeyTypes { keyUnknown,
                    keyDallas,
                    keyTM2004,
                    keyCyfral,
                    keyMetacom,
                    keyEM_Marine };  // тип оригинального ключа

  emkeyTypes keyType;

  byte ID[8] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // ключ с которым работает класс
  byte rfidData[5];                                                 // значащие данные frid em-marine

  KeyID(byte key[8]) {
    SetKey(key);
  }
  KeyID() {}


  uint8_t crc8(const uint8_t data[], const uint8_t data_size, const uint8_t crc_init) {
    uint8_t crc = crc_init;

    for (uint8_t index = 0; index < data_size; ++index) {
#if defined(__AVR__)
      crc = _crc_ibutton_update(crc, data[index]);
#else
      uint8_t inByte = data[index];
      for (uint8_t bitPosition = 0; bitPosition < 8; ++bitPosition) {
        const uint8_t mix = (crc ^ inByte) & static_cast<uint8_t>(0x01);
        crc >>= 1;
        if (mix != 0) crc ^= 0x8C;
        inByte >>= 1;
      }
#endif
    }
    return crc;
  }

  //**********EM-Marine***************************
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

  void FixCrc() {
    ID[7] = crc8(ID, 7, 0);  //считаем crc
  }

  String GetKeyStr() {
    return ByteToStrKey(ID);
  }

  String ByteToStrKey(byte key[]) {
    String s = "";
    for (int i = 0; i < 8; i++) {  // Запускаем цикл печати данных из массива
      s += String(key[i], HEX) + ' ';
    }
    return s;
  }

  emkeyTypes getKeyType() {
    if (ID[0] == 0x01) return keyDallas;  // это ключ формата dallas
    if ((ID[0] >> 4) == 0b0001) return keyCyfral;
    if ((ID[0] >> 4) == 0b0010) return keyMetacom;
    if ((ID[0] == 0xFF) && vertEvenCheck(ID)) return keyEM_Marine;
    return keyUnknown;
  }

  String GetKeyTypeStr() {
    switch (getKeyType()) {
      case keyDallas: return "Dallas wire"; break;
      case keyCyfral: return "Cyfral wire"; break;
      case keyMetacom: return "Metakom wire"; break;
      case keyEM_Marine: return "EM Marine"; break;
      case keyUnknown: return "Unknown"; break;
    }
    return "Unknown";
  }



  void GetKey(byte key[8]) {
    for (int i = 0; i < 8; i++) {
      key[i] = ID[i];
    }
  }

  // auto ds1990A = DS2401(0,0,0,0,0,0,0);
  void SetKey(byte key[8]) {
    //Key = key;
    for (int i = 0; i < 8; i++) {
      ID[i] = key[i];
    }
  }

  //Перекодировка из metacom в dallas.
  //Есть 2 типа перекодировок прямая и обратная
  void MetacomToDallasConversion(byte metacomKey[8], byte dallasKey[8], byte TypeConversion = 1) {
    dallasKey[0] = 0x01;

    for (int i = 1; i < 5; i++) {
      if (TypeConversion == 1) {
        dallasKey[i] = metacomKey[5 - i];
      } else {
        dallasKey[i] = metacomKey[i];
      }
    }
    for (int i = 5; i < 8; i++) {
      dallasKey[i] = 0;
    }
    //и считаем контройльную сумму
    dallasKey[7] = crc8(dallasKey, 7, 0);
  }

  byte CyfraTableCode(byte code, bool reverse = false) {
    if (reverse) {
      switch (code) {
        case 0b1110: return 0b11; break;
        case 0b1101: return 0b10; break;
        case 0b1011: return 0b01; break;
        case 0b0111: return 0b00; break;
        default: return 0;
      }
    } else {
      switch (code) {
        case 0b1110: return 0b00; break;
        case 0b1101: return 0b01; break;
        case 0b1011: return 0b10; break;
        case 0b0111: return 0b11; break;
        default: return 0;
      }
    }
  }
  //Перекодировка из цифрала в dallas.
  //И тут есть дофига вариантов, надо ещё реализовавать будет....
  void CyfralToDallasConversion(byte cyfralKey[8], byte dallasKey[8], byte TypeConversion = 1) {
    
    for(int i=0;i<8;i++) dallasKey[i] = 0; // обнуляем
    dallasKey[0] = 0x01; // код даласа
    

    for (int i = 1; i < 5; i+=2) { //для cyfral 2094
      dallasKey[i] = 0;
      if (TypeConversion == 1) {   
        dallasKey[3] = 0x01; // код даласа    
        for(int j=0;j<2;j++)
        {
          byte pb1 = cyfralKey[i+j] >> 4;  //Первый полубайт
          byte pb2 = cyfralKey[i+j] << 4;  //Второй полубайт
          pb2 = pb2 >> 4;                //Убираем нули в конце
          //Теперь кодируем по таблице
          byte code = CyfraTableCode(pb1,true);
          byte code2 = CyfraTableCode(pb2,true);
          dallasKey[3-(i+1)/2]+=code<<(6-j*4);
          dallasKey[3-(i+1)/2]+=code2<<(4-j*4);
        }        
      }
      else if (TypeConversion == 2 || TypeConversion == 4) {   //для cyfral 2094m и 2094.1
        dallasKey[3] = 0x80; // код даласа      
        for(int j=0;j<2;j++)
        {
          byte pb1 = cyfralKey[i+j] >> 4;  //Первый полубайт
          byte pb2 = cyfralKey[i+j] << 4;  //Второй полубайт
          pb2 = pb2 >> 4;                //Убираем нули в конце
          //Теперь кодируем по таблице
          byte code = CyfraTableCode(pb1,false);
          byte code2 = CyfraTableCode(pb2,false);

          Serial.print(code2,BIN)   ;
          Serial.print(code,BIN)   ;
          Serial.println(" ")   ;

          dallasKey[3-(i+1)/2]+=code2<<(6-j*4);
          dallasKey[3-(i+1)/2]+=code<<(4-j*4);
        }     
        Serial.println(dallasKey[(i+1)/2],BIN);
      }
    }

    if(TypeConversion == 4) // 2094.1 от 2094м отличается наложением
    {
        //char Key[] = {0x01,0x5A,0xA5,0x01,0x00,0x00,0x93};
        int k= ((int)dallasKey[2]<<8)|(int)(dallasKey[1]&0x00FF); 
        k=((k&0xAA00)>>3)|k;
      //  printf("%x,k");
        dallasKey[1] = k>>8;
        k=k<<8;
        dallasKey[2] = k>>8;
        Serial.print(k,HEX);
        Serial.print(" g4tg4tgrt ");
        Serial.println(k,BIN);

    }

    dallasKey[7] = crc8(dallasKey, 7, 0); // заполняем контрольную сумму
  }

  //Сама определяет какой ключ
  KeyID GetDallasKey() {
    /*switch (getKeyType()) {
      case keyDallas:  return *this; break;
      case keyCyfral: CyfralToDallasConversion(ID,dallasKey);return KeyID(dallasKey); break;
      case keyMetacom: MetacomToDallasConversion(ID,dallasKey);return KeyID(dallasKey); break;
    }*/
    if (getKeyType() == keyMetacom) {
      byte dallasKey[8];
      MetacomToDallasConversion(ID, dallasKey);
      KeyID dalas(dallasKey);
      return dalas;
    }
    else if (getKeyType() == keyCyfral) {
      byte dallasKey[8];
      CyfralToDallasConversion(ID, dallasKey,4);
      KeyID dalas(dallasKey);
      return dalas;
    }

    return *this;
  }
};