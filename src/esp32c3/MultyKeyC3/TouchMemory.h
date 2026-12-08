#include "HardwareSerial.h"
#include "WString.h"

#include <EEPROM.h>
//#include "Key.h"
#include "Config.h"
#include "iButton.h"
#include "Metacom.h"
#include "Cyfral.h"
#include "EmMarineC3.h"

class TouchMemory {
public:

  KeyID Key;
  iButton ibutton;
  Cyfral cyfral;
  Metacom metacom;
  EmMarineC3 rfid;
  bool lastWasRFID = false;

  String message;
  void ClearMessage() {
    ibutton.ClearMessage();
    message = "";
  }
  String GetMessage() {
    return message;
  }

  void ReadKeyInEEPROM(int ind) {
    ind++;
    int keyInd = ind * 8;
    byte buf[8];
    for (int i = keyInd; i < keyInd + 8; i++) {
      buf[i - keyInd] = EEPROM.read(i);
    }
    Key.SetKey(buf);
  }

  void SaveKeyInEEPROM(int ind) {
    ind++;
    int keyInd = ind * 8;
    for (int i = keyInd; i < keyInd + 8; i++) {
      EEPROM.write(i,Key.ID[i - keyInd]);
     // EEPROM[i] = Key.ID[i - keyInd];
    }
    EEPROM.commit();
  }

 void StopEmulate()
  {
    cyfral.StopEmulate();
    metacom.StopEmulate();
    ibutton.StopEmulate();
    rfid.stopEmulate();
  }
  void EmulateKey() {
    if (Key.getKeyType() == Key.keyCyfral) cyfral.Emulate(Key.ID);
    else if (Key.getKeyType() == Key.keyMetacom) metacom.Emulate(Key.ID);
    else if (Key.getKeyType() == Key.keyEM_Marine) rfid.emulate(Key.ID);
    else ibutton.Emulate(Key.ID);
  }


  bool WriteKey() {
    // EM-Marine пишем на T5577, остальное — на iButton-болванки.
    if (Key.getKeyType() == Key.keyEM_Marine) {
      rfid.fieldOff();
      delay(5);
      bool result = rfid.writeKey(Key.ID);
      rfid.fieldOff();
      message = result ? "RFID: the key has copied" : "RFID: write failed";
      return result;
    }

    rfid.fieldOff();
    bool result =  ibutton.WriteKey(Key);
   // bool result =  ibutton.WriteKeyHard(Key.ID);
   // if(!result) ibutton.WriteKeyHard(Key.ID);
    message = ibutton.message;
    return result;
  }



  bool readKey() {
    byte buf[8];
    rfid.fieldOff();  // 125 кГц не мешает контактным ключам

    // RFID первым: Metacom/Cyfral перенастраивают ADC на CH4, после них
    // RFID-канал CH0 может не читаться.
    if (rfid.search(buf)) {  // RFID EM-Marine
      Key.SetKey(buf);
      lastWasRFID = true;
      message = "RFID EM-Marine";
      rfid.fieldOff();
      return true;
    }
    rfid.fieldOff();

    if (metacom.Search(buf) || cyfral.Search(buf)) {  // Если устройство подключено - считываем
      KeyID k = Key.GetDallasKey();
      message = k.GetKeyStr();
      Key.SetKey(buf);
      lastWasRFID = false;
      return true;
    }

    if (ibutton.Search(buf)) {  // Если устройство подключено - считываем
      Key.SetKey(buf);
      lastWasRFID = false;
      return true;
    }

    rfid.fieldOff();
    return false;
  }
};
