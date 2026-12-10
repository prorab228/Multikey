#include "Display.h"
//#include "iButton.h"
#include "TouchMemory.h"
#include <Wire.h>

DisplayMenu displayMenu;
TouchMemory touchMemory;

///////////КЛЮЧИ///////////
int keyCount = 12;

// Ключи по умолчанию пустые. Добавьте свои через меню устройства.
byte keys[12][8] = {};
String names[12] = {
    "Ключ 1", "Ключ 2", "Ключ 3", "Ключ 4",
    "Ключ 5", "Ключ 6", "Ключ 7", "Ключ 8",
    "Ключ 9", "Ключ 10", "Ключ 11", "Ключ 12"
};

void setup() {
  Serial.begin(115200);
  delay(200);

  EEPROM.begin(512);
  displayMenu.init(true);

  // RFID 125 кГц: CL/DAT из Config.h, поле выключено до чтения.
  touchMemory.rfid.begin(PIN_RFID_CL, PIN_RFID_DAT);
  touchMemory.rfid.fieldOff();

  Serial.print(F("Display: "));
  Serial.println(displayMenu.hasDisplay ? F("SSD1306 0x3C") : F("none (headless)"));
  Serial.println(F("MultyKey C3 ready. Serial: r=read, w=write, e=emulate, x=stop"));
}

bool isReading = false;

//Меню чтения ключей
bool ReadingKeyMenu() {
  if (touchMemory.readKey()) //Если ключ прочитан меняем страницу
  {
    touchMemory.Key.GetKey(keys[0]);
    isReading = true;
  }

  if (isReading) {
    String pageInfo[5] = { "Ключ", touchMemory.Key.GetKeyStr() ,touchMemory.Key.GetKeyTypeStr(),"", touchMemory.message}; //Формирование страницы. Каждая строка, это строка на экране
    if (displayMenu.ShowPage("Reading....", pageInfo, 5, true) == 2) { 
      isReading = false;
      return true;
    }
  } else {
    String pageInfo[0] = {};
    if (displayMenu.ShowPage("Reading....", pageInfo, 0) == 2) {
      isReading = false;
      return true;
    }
  }
  return false;
}

int keyInd = 0; //меняется в эмуляции

bool WritingKeyMenu() {
  touchMemory.Key.SetKey(keys[keyInd]);
  touchMemory.WriteKey();
  String pageInfo[4] = { "Ключ", touchMemory.Key.GetKeyStr() ,"",touchMemory.message};
  if (displayMenu.ShowPage("Writing....", pageInfo, 4, true) == 2) return true;
  
  
 // eb.tick();
  return false;
}

signed char cellsCount = 10;
signed char cellNumber = 0;

bool SaveKeyMenu() {

  byte keyInCell[8];
  for (int i = 0; i < 8; i++) {
    keyInCell[i] = EEPROM.read((cellNumber + 1) * 8 + i);
  }

  String pageInfo[5] = { "", "Ключ", touchMemory.Key.GetKeyStr() , "Данные в ячейке:", touchMemory.Key.ByteToStrKey(keyInCell)};
  int d = displayMenu.ShowPage("Записать в ячейку " + String(cellNumber), pageInfo, 5);
  if (d == 2) {
    touchMemory.SaveKeyInEEPROM(cellNumber);
    return true;
  }
  if (d == -1) cellNumber--;
  if (d == 1) cellNumber++;
  if (cellNumber >= cellsCount) cellNumber = 0;
  if (cellNumber < 0) cellNumber = cellsCount - 1;

 // eb.tick();
  return false;
}

bool ReadEEPROMKeyMenu() {
 /* byte key[8];
  for (int i = 0; i < 8; i++) {
    key[i] = EEPROM[(cellNumber + 1) * 8 + i];
  }*/
  touchMemory.ReadKeyInEEPROM(cellNumber);
  String pageInfo[3] = { "", "Ключ", touchMemory.Key.GetKeyStr() };
  int d = displayMenu.ShowPage("Ячейка " + String(cellNumber), pageInfo, 3);
  if (d == 2) {
    touchMemory.ReadKeyInEEPROM(cellNumber);
    touchMemory.Key.GetKey(keys[0]);
    return true;
  }
  if (d == -1) cellNumber--;
  if (d == 1) cellNumber++;
  if (cellNumber >= cellsCount) cellNumber = 0;
  if (cellNumber < 0) cellNumber = cellsCount - 1;

// eb.tick();
  return false;
}

////////ЭМУЛЯЦИЯ///////

bool emulateKeyMenu() {
  
  touchMemory.Key.SetKey(keys[keyInd]);
  touchMemory.EmulateKey();

  String pageInfo[5] = { "", "Ключ " + names[keyInd], touchMemory.Key.GetKeyStr(), "", "<Пред " + String(keyInd + 1) + " След>" };
  int d = displayMenu.ShowPage("Emulating.....", pageInfo, 5);

  if(d!=0) touchMemory.StopEmulate(); // Ксли произошло какое либо действие, отанавливаем текущую эмуляцию
  
  if (d == 2) {
   // touchMemory.KeyDetach() ;
    return true;
  }
  if (d == -1) keyInd--;
  if (d == 1) keyInd++;
  if (keyInd >= keyCount) keyInd = 0;
  if (keyInd < 0) keyInd = keyCount - 1;

  return false;
}

byte keyType = 1;
byte byteNum = 0;

byte key[8] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
bool KeyInputMenu() {
Serial.println("KeyInputMenu");
  String keyTypeStr = "dallas";
  switch (keyType) {
      case 1:
        key[0] = 0x01;
        keyTypeStr = "dallas";
        break;
      case 2:
        key[0] = 0x20;
        keyTypeStr = "metacom";
        break;
      case 3:
        key[0] = 0x10;
        keyTypeStr = "cyfral";
        break;      
      case 4:
        key[0] = 0xFF;
        keyTypeStr = "EMmarine";
        break;      
      default:
        break;
    }    

//Получаем ключ в формате строки для вывода
  String keyStr = "";
  for(int i = 0; i < byteNum; i++) 
  {
    keyStr+=String(key[i],HEX);
    keyStr += " ";
  }
  keyStr+="|" +String(key[byteNum],HEX)+"|";

  for(int i = byteNum+1; i < 8; i++) 
  {
    keyStr+=String(key[i],HEX);
    keyStr += " ";
  }


  String pageInfo[5] = { " ", keyTypeStr, keyStr, "", "<Пред " + String(keyInd + 1) + " След>" };
  int d = displayMenu.ShowPage("Установка ключа.....", pageInfo, 5);

  
  if (d == 2) {
    byteNum ++;
    if(byteNum >=8)
    {
      touchMemory.Key.SetKey(key);
      touchMemory.Key.FixCrc(); // чтоб crc не вводить
      touchMemory.Key.GetKey(keys[0]);
      
      keyType = 1;
      byteNum = 0;
      return true;
    }
    
  }

  if(byteNum==0)
  {
    if (d == -1) keyType--;
    if (d == 1) keyType++;

    if(keyType>4)keyType=1;
    if(keyType<1)keyType=4;
  }
  else
  {
    Serial.println(touchMemory.Key.ByteToStrKey(key));
    if (d == -1) key[byteNum]++;
    if (d == 1) key[byteNum]--;
    if (d == -10) key[byteNum]+=16;
    if (d == 10) key[byteNum]-=16;
  }
  


  return false;
}

bool isPage = false;

// Serial-команды для проверки без OLED/кнопок:
//   r — прочитать, w — записать, e — эмулировать, x — стоп.
void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'r') {
    if (touchMemory.readKey()) {
      Serial.print(F("READ: "));
      Serial.println(touchMemory.Key.GetKeyStr());
      Serial.print(F("TYPE: "));
      Serial.println(touchMemory.Key.GetKeyTypeStr());
    } else {
      Serial.println(F("READ: no key"));
    }
  } else if (c == 'q') {
    byte b[8];
    if (touchMemory.rfid.search(b)) {
      Serial.print(F("RFID: "));
      Serial.println(touchMemory.Key.ByteToStrKey(b));
    } else {
      Serial.print(F("RFID: none swing="));
      Serial.print(touchMemory.rfid.swing);
      Serial.print(F(" edges="));
      Serial.print(touchMemory.rfid.edges);
      Serial.print(F(" cells="));
      Serial.println(touchMemory.rfid.halfCells);
    }
    touchMemory.rfid.fieldOff();
  } else if (c == 'i') {
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
    int found = 0;
    for (uint8_t a = 1; a < 127; ++a) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        Serial.print(F("I2C: 0x"));
        Serial.println(a, HEX);
        ++found;
      }
    }
    if (!found) Serial.println(F("I2C: none"));
  } else if (c == 'j') {
    Serial.print(F("iButton pin="));
    Serial.println(digitalRead(PIN_IBUTTON));
    byte b[8];
    if (touchMemory.ibutton.readRomRaw(b)) {
      Serial.print(F("ROM: "));
      Serial.println(touchMemory.Key.ByteToStrKey(b));
      Serial.print(F("crc="));
      Serial.println(OneWireLite::crc8(b, 7) == b[7] ? F("OK") : F("BAD"));
    } else {
      Serial.println(F("iButton: no presence"));
    }
  } else if (c == 'k') {
    // Проверка, что пин вообще может тянуть вниз и отпускаться.
    pinMode(PIN_IBUTTON, OUTPUT);
    digitalWrite(PIN_IBUTTON, LOW);
    delay(2);
    int lo3 = digitalRead(PIN_IBUTTON);
    pinMode(PIN_IBUTTON, INPUT_PULLUP);
    delay(2);
    int hi3 = digitalRead(PIN_IBUTTON);
    Serial.print(F("GPIO"));
    Serial.print(PIN_IBUTTON);
    Serial.print(F(" low="));
    Serial.print(lo3);
    Serial.print(F(" high="));
    Serial.println(hi3);

    pinMode(6, OUTPUT);
    digitalWrite(6, LOW);
    delay(2);
    int lo6 = digitalRead(6);
    pinMode(6, INPUT_PULLUP);
    delay(2);
    int hi6 = digitalRead(6);
    Serial.print(F("GPIO6 low="));
    Serial.print(lo6);
    Serial.print(F(" high="));
    Serial.println(hi6);
  } else if (c == 'm') {
    // Проверка Dallas на свободном GPIO6: перекинь DATA туда.
    OneWireLite test(6);
    byte b[8];
    if (test.search(b)) {
      Serial.print(F("GPIO6 ROM: "));
      Serial.println(touchMemory.Key.ByteToStrKey(b));
      Serial.print(F("crc="));
      Serial.println(OneWireLite::crc8(b, 7) == b[7] ? F("OK") : F("BAD"));
    } else {
      Serial.println(F("GPIO6: no presence"));
    }
  } else if (c == 'n') {
    touchMemory.metacom.debugPulses();
  } else if (c == 'p') {
    touchMemory.SaveKeyInEEPROM(0);
    Serial.println(F("EEPROM: saved cell 0"));
  } else if (c == 'l') {
    touchMemory.ReadKeyInEEPROM(0);
    Serial.print(F("EEPROM: "));
    Serial.println(touchMemory.Key.GetKeyStr());
  } else if (c == 'u') {
    bt_up.simulateClick();
    Serial.println(F("btn up"));
  } else if (c == 'd') {
    bt_down.simulateClick();
    Serial.println(F("btn down"));
  } else if (c == 'c') {
    bt_press.simulateClick();
    Serial.println(F("btn press"));
  } else if (c == '?') {
    Serial.print(F("menu="));
    Serial.print(displayMenu.selectMenu);
    Serial.print(F(" page="));
    Serial.println(isPage ? 1 : 0);
  } else if (c == 'w') {
    bool ok = touchMemory.WriteKey();
    Serial.print(F("WRITE: "));
    Serial.println(ok ? F("OK") : F("FAIL"));
    Serial.println(touchMemory.message);
  } else if (c == 'z') {
    byte k[8] = {0x01, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
    touchMemory.Key.SetKey(k);
    Serial.println(F("test Dallas key set"));
  } else if (c == 'e') {
    touchMemory.EmulateKey();
    Serial.println(F("EMU"));
  } else if (c == 'x') {
    touchMemory.StopEmulate();
    Serial.println(F("STOP"));
  }
}

void loop() {
  handleSerial();
 // Serial.println("AAAA");
  String mainMenu[7] = { "Эмулировать", "Прочитать", "Записать", "Записать в память", "Считать из памяти", "Ввести ключ", "ТЕСТ" };

 // Serial.println(displayMenu.selectMenu);
  if (isPage) {
    switch (displayMenu.selectMenu) {
      case 0:
        isPage = !emulateKeyMenu();
        break;
      case 1:
        isPage = !ReadingKeyMenu();
        break;
      case 2:
        isPage = !WritingKeyMenu();
        break;
      case 3:
        isPage = !SaveKeyMenu();
        break;
      case 4:
        isPage = !ReadEEPROMKeyMenu();
        break;
      case 5:
        isPage = !KeyInputMenu();
        break;
      default:
        // statements
        break;
    }
  } else if (displayMenu.MenuHandler(mainMenu, 7)) {
    touchMemory.ClearMessage();
    isPage = true;
    delay(10);
  }
}

