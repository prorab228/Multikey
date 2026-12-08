/*
  MultyKey — чтение RFID-ключей EM-Marine (125 кГц) на ESP32-C3.

  Это отдельный тестовый/рабочий скетч: он ничего не знает про OLED,
  кнопки и контактные ключи, поэтому его можно прошить на голую C3
  и проверить именно RFID-тракт.

  Подключение (см. docs/reader-schematic.png):
    CL  (катушка LC-контура) -> RFID_GEN_PIN, по умолчанию GPIO1
    DAT (выход детектора)    -> RFID_ADC_PIN, по умолчанию GPIO0
    GND                      -> GND

  ВАЖНО: на ESP32-C3 АЦП ADC1 доступен только на GPIO0..GPIO4.
  Если у вас другая разводка — поменяйте два #define ниже.

  Плата в Arduino IDE: "ESP32C3 Dev Module"
  Ядро ESP32: 3.x (проверено на 3.1.3). Скетч использует новый LEDC API.

  Что должно быть в Serial (115200):
    MultyKey EM-Marine reader for ESP32-C3
    CL/coil -> GPIO1, DAT/ADC -> GPIO0
    Field ON, waiting for key...
    ...
    KEY : FF 8C A6 4A 98 F8 CA 96
    ID  : 878082202 (0x3456789A), version 0x12

  Полученные 8 байт — ровно тот формат, который MultyKey хранит в EEPROM
  и показывает в меню "Прочитать". Их же можно ввести вручную через
  "Ввести ключ" -> EMmarine.
*/

#include "EmMarineC3.h"
#include <Preferences.h>

// ----------------------- разводка платы -----------------------
// Как в старом EmMarineESP32: FreqGen = 1, ADC1_CHANNEL_0.
// На ESP32-C3 ADC1_CHANNEL_0 — это GPIO0, поэтому CL=GPIO1, DAT=GPIO0.
#define RFID_GEN_PIN 1  // CL, катушка 125 кГц (любой свободный GPIO)
#define RFID_ADC_PIN 0  // DAT, детектор (только GPIO0..GPIO4 у C3)

EmMarineC3 rfid;

byte lastKey[8];
byte sourceKey[8];
bool haveLast = false;
bool haveSource = false;
uint32_t lastSeenMs = 0;
uint32_t lastDiagMs = 0;
uint8_t fieldDuty = 8;  // 8/16 = 50 %
Preferences prefs;

static void printKey(const byte key[8]) {
  char hex[32];
  snprintf(hex, sizeof(hex), "%02X %02X %02X %02X %02X %02X %02X %02X",
           key[0], key[1], key[2], key[3], key[4], key[5], key[6], key[7]);

  uint32_t num = ((uint32_t)rfid.rfidData[1] << 24) |
                 ((uint32_t)rfid.rfidData[2] << 16) |
                 ((uint32_t)rfid.rfidData[3] << 8) |
                 (uint32_t)rfid.rfidData[4];

  Serial.println();
  Serial.print(F("KEY : "));
  Serial.println(hex);
  Serial.print(F("ID  : "));
  Serial.print(num);
  Serial.print(F(" (0x"));
  Serial.print(num, HEX);
  Serial.print(F("), version 0x"));
  if (rfid.rfidData[0] < 0x10) Serial.print('0');
  Serial.println(rfid.rfidData[0], HEX);
  Serial.print(F("NUM : "));
  Serial.println(num);  // номер, который обычно написан на ключе
  Serial.print(F("DIAG: dt="));
  Serial.print(rfid.sampleUs, 1);
  Serial.print(F("us swing="));
  Serial.print(rfid.swing);
  Serial.print(F(" edges="));
  Serial.print(rfid.edges);
  Serial.print(F(" cells="));
  Serial.println(rfid.halfCells);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println(F("MultyKey EM-Marine reader for ESP32-C3"));
  Serial.print(F("CL/coil -> GPIO"));
  Serial.print(RFID_GEN_PIN);
  Serial.print(F(", DAT/ADC -> GPIO"));
  Serial.println(RFID_ADC_PIN);

  if (!rfid.begin(RFID_GEN_PIN, RFID_ADC_PIN)) {
    Serial.println(F("Init failed! ADC pin must be GPIO0..GPIO4 on ESP32-C3."));
    while (true) delay(1000);
  }

  Serial.println(F("Field ON, waiting for key..."));

  prefs.begin("multykey", false);
  if (prefs.getBool("has_src", false) &&
      prefs.getBytes("src", sourceKey, 8) == 8) {
    haveSource = true;
    Serial.println(F("Loaded source key from NVS (command s to show, x to clear)"));
  }
}

void loop() {
  byte key[8];
  bool found = rfid.search(key);

  if (found) {
    bool changed = !haveLast || memcmp(key, lastKey, 8) != 0;
    if (changed) {
      memcpy(lastKey, key, 8);
      memcpy(sourceKey, key, 8);
      haveLast = true;
      haveSource = true;
      prefs.putBytes("src", key, 8);
      prefs.putBool("has_src", true);
      printKey(key);
    }
    lastSeenMs = millis();
  } else {
    if (haveLast && millis() - lastSeenMs > 1000) {
      haveLast = false;
      Serial.println(F("Key removed"));
    }

    // Раз в 2 секунды — короткая диагностика, чтобы понимать, что видит АЦП.
    if (millis() - lastDiagMs > 2000) {
      lastDiagMs = millis();
      Serial.print(F("no key: swing="));
      Serial.print(rfid.swing);
      Serial.print(F(" dt="));
      Serial.print(rfid.sampleUs, 1);
      Serial.print(F("us edges="));
      Serial.print(rfid.edges);
      Serial.print(F(" cells="));
      Serial.println(rfid.halfCells);

      if (rfid.swing == 0) {
        Serial.println(F("  -> ADC silent: check DAT, detector power and GND"));
      } else if (rfid.swing < EmMarineC3::kMinSwing) {
        Serial.println(F("  -> low swing: key too far or weak coil"));
      } else if (rfid.sampleUs > 120.0f) {
        Serial.println(F("  -> ADC too slow: reduce kSampleUs / check pin"));
      }
    }

    // Команды в Serial Monitor:
    //   d — сырые отсчёты АЦП, h — восстановленные полубиты.
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') {
      Serial.println(F("--- raw ADC ---"));
      rfid.dumpSamples(Serial, 1);
      Serial.println(F("---------------"));
    } else if (c == 'h') {
      Serial.println(F("--- half cells ---"));
      rfid.dumpHalf(Serial);
      Serial.println(F("------------------"));
    } else if (c == 's') {
      if (!haveSource) {
        Serial.println(F("No source key"));
      } else {
        Serial.print(F("Source: "));
        for (int i = 0; i < 8; ++i) {
          if (sourceKey[i] < 0x10) Serial.print('0');
          Serial.print(sourceKey[i], HEX);
          Serial.print(' ');
        }
        Serial.println();
      }
    } else if (c == 'x') {
      prefs.remove("src");
      prefs.putBool("has_src", false);
      haveSource = false;
      Serial.println(F("Source key cleared"));
    } else if (c == 'w') {
      if (!haveSource) {
        Serial.println(F("No source key: read a key first"));
      } else {
        Serial.println(F("Writing T5577..."));
        bool ok = rfid.writeKey(sourceKey);
        Serial.print(F("Write "));
        Serial.println(ok ? F("OK") : F("FAILED"));
        Serial.print(F("Chip: "));
        Serial.print(rfid.lastRWType == EmMarineC3::T5557 ? F("T5577") : F("unknown"));
        Serial.print(F(" aver="));
        Serial.print(rfid.dbgAver);
        Serial.print(F(" bits="));
        for (int i = 0; i < rfid.dbgCount; ++i) Serial.print(rfid.dbgBits[i]);
        Serial.print(F(" data32=0x"));
        Serial.print(rfid.dbgData32, HEX);
        Serial.print(F(" data33=0x"));
        Serial.println(rfid.dbgData33, HEX);
      }
    } else if (c == 'f') {
      fieldDuty = (fieldDuty == 8) ? 4 : (fieldDuty == 4) ? 2 : 8;
      rfid.setFieldDuty(fieldDuty);
      Serial.print(F("field duty = "));
      Serial.print(fieldDuty);
      Serial.println(F(" / 16"));
    }
  }

  delay(20);
}
