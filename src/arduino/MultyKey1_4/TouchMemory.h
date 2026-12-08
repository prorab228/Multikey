#include "HardwareSerial.h"
#include "WString.h"

#include <EEPROM.h>
//#include "Key.h"
#include "iButton.h"
#include "Metacom.h"
#include "Cyfral.h"

#include "Emmarine.h"

class TouchMemory {
public:

  KeyID Key;
  iButton ibutton;
  Cyfral cyfral;
  Metacom metacom;
  EM_Marine emMarine;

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
      buf[i - keyInd] = EEPROM[i];
    }
    Key.SetKey(buf);
  }

  void SaveKeyInEEPROM(int ind) {
    ind++;
    int keyInd = ind * 8;
    for (int i = keyInd; i < keyInd + 8; i++) {
      EEPROM[i] = Key.ID[i - keyInd];
    }
    EEPROM.commit();
  }

 void StopEmulate()
  {
    cyfral.StopEmulate();
    metacom.StopEmulate();
    ibutton.StopEmulate();
  }
  void  EmulateKey () {
    if (Key.getKeyType() == Key.keyCyfral) cyfral.Emulate(Key.ID);
    else if (Key.getKeyType() == Key.keyMetacom) metacom.Emulate(Key.ID);
    else if (Key.getKeyType() == Key.keyEM_Marine) emMarine.Emulate(Key.ID);
    else ibutton.Emulate(Key.ID);
  }


  bool WriteKey() {
    bool result =  ibutton.WriteKey(Key);
   // bool result =  ibutton.WriteKeyHard(Key.ID);
   // if(!result) ibutton.WriteKeyHard(Key.ID);
    message = ibutton.message;
    return result;
  }



  bool readKey() {
    byte buf[8];
    if (metacom.Search(buf) || cyfral.Search(buf)) {  // Если устройство подключено - считываем
      KeyID k = Key.GetDallasKey();
      message = k.GetKeyStr();
      Key.SetKey(buf);
      return true;
    }

    

    if (ibutton.Search(buf)) {  // Если устройство подключено - считываем
      Key.SetKey(buf);
      return true;
    }

    /*if (emMarine.Search(buf)) {  // Если устройство подключено - считываем
      Key.SetKey(buf);
      return true;
    }*/
    return false;
  }
};
