/*
  Config.h — разводка полной прошивки MultyKey на ESP32-C3.

  Пины подобраны так, чтобы не конфликтовать:
    RFID:      CL = GPIO1, DAT = GPIO0 (ADC1_CHANNEL_0)
    iButton:   данные = GPIO3, подтяжка = GPIO6
    Metacom/Cyfral: ADC = GPIO4 (A4), эмуляция = GPIO3
    Кнопки:    GPIO5, GPIO7, GPIO10
    OLED I2C:  SDA = GPIO8, SCL = GPIO9 (по умолчанию ядра C3)

  Если плата разведена иначе — поменяйте значения ниже.
*/

#pragma once

#define PIN_RFID_CL 1    // катушка 125 кГц (CL)
#define PIN_RFID_DAT 0   // выход детектора (DAT), только GPIO0..GPIO4
#define PIN_IBUTTON 3    // 1-Wire данные
#define PIN_IBUTTON_LIFT 6  // опциональная сильная подтяжка (MULTYKEY_USE_LIFT)
// 0 — отдельный ADC-пин GPIO4 (как в оригинале, надёжнее).
// 1 — АЦП на том же GPIO3, что и Dallas: меньше один пин, но аналоговая
//     обвязка должна быть высокоомной и учитывать подтяжку 4.7 кОм.
#ifndef MULTYKEY_SHARED_CONTACT_ADC
#define MULTYKEY_SHARED_CONTACT_ADC 0
#endif
#if MULTYKEY_SHARED_CONTACT_ADC
#define PIN_CYFRAL_ADC PIN_IBUTTON
#else
#define PIN_CYFRAL_ADC 4    // A4: Metacom/Cyfral
#endif
#define PIN_EMULATE 3       // эмуляция Metacom/Cyfral (совмещена с iButton)
#define PIN_BTN_UP 5
#define PIN_BTN_PRESS 7
#define PIN_BTN_DOWN 10
#define PIN_OLED_SDA 8
#define PIN_OLED_SCL 9

// 1 — распаян транзистор сильной подтяжки на GPIO6 (ревизия 1.4).
// 0 — LIFT не нужен: в ранних версиях (1.2.2/1.3.2) его не было,
//     запись/эмуляция работали на обычной подтяжке 4.7 кОм.
#ifndef MULTYKEY_USE_LIFT
#define MULTYKEY_USE_LIFT 0
#endif

// 1 — включить эмуляцию Dallas через OneWireHub (на ядре 3.x требуется
// подмена microsecondsToClockCycles, см. iButton.h).
#define MULTYKEY_ONEWIRE_EMU 1
