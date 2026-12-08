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
#define PIN_IBUTTON_LIFT 6  // подтяжка iButton к 1 при записи
#define PIN_CYFRAL_ADC 4    // A4: Metacom/Cyfral
#define PIN_EMULATE 3       // эмуляция Metacom/Cyfral (совмещена с iButton)
#define PIN_BTN_UP 5
#define PIN_BTN_PRESS 7
#define PIN_BTN_DOWN 10
#define PIN_OLED_SDA 8
#define PIN_OLED_SCL 9

// 1 — включить эмуляцию Dallas через OneWireHub (на ядре 3.x требуется
// подмена microsecondsToClockCycles, см. iButton.h).
#define MULTYKEY_ONEWIRE_EMU 1
