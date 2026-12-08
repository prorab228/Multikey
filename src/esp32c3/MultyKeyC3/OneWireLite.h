/*
  OneWireLite — минимальный 1-Wire мастер для iButton (Dallas DS1990/DS2401).

  Замена библиотеки OneWire, которая на ядре ESP32 3.x не собирается
  (использует удалённую структуру GPIO). Здесь только то, что нужно
  прошивке: reset/presence, чтение ROM (0x33), побайтовый обмен и CRC8.
*/

#pragma once

#include <Arduino.h>

class OneWireLite {
public:
  explicit OneWireLite(uint8_t pin) : _pin(pin) {
    pinMode(_pin, INPUT_PULLUP);
  }

  // Сброс + ожидание presence. false — ключа на линии нет.
  bool reset() {
    pinMode(_pin, OUTPUT);
    digitalWrite(_pin, LOW);
    delayMicroseconds(480);
    pinMode(_pin, INPUT_PULLUP);
    delayMicroseconds(70);
    bool presence = (digitalRead(_pin) == LOW);
    delayMicroseconds(410);
    return presence;
  }

  void write_bit(uint8_t v) {
    pinMode(_pin, OUTPUT);
    digitalWrite(_pin, LOW);
    if (v) {
      delayMicroseconds(6);
      pinMode(_pin, INPUT_PULLUP);
      delayMicroseconds(64);
    } else {
      delayMicroseconds(60);
      pinMode(_pin, INPUT_PULLUP);
      delayMicroseconds(10);
    }
  }

  void write(uint8_t v) {
    for (int i = 0; i < 8; ++i) {
      write_bit(v & 1);
      v >>= 1;
    }
  }

  uint8_t read_bit() {
    pinMode(_pin, OUTPUT);
    digitalWrite(_pin, LOW);
    delayMicroseconds(3);
    pinMode(_pin, INPUT_PULLUP);
    delayMicroseconds(10);
    uint8_t r = digitalRead(_pin);
    delayMicroseconds(50);
    return r;
  }

  uint8_t read() {
    uint8_t v = 0;
    for (int i = 0; i < 8; ++i)
      if (read_bit()) v |= (1 << i);
    return v;
  }

  void read_bytes(uint8_t *buf, uint8_t n) {
    for (uint8_t i = 0; i < n; ++i) buf[i] = read();
  }

  void skip() { write(0xCC); }

  // Для прошивки достаточно одного ключа на линии: READ ROM.
  bool search(uint8_t *addr) {
    if (!reset()) return false;
    write(0x33);
    read_bytes(addr, 8);
    return crc8(addr, 7) == addr[7];
  }

  void reset_search() {}

  static uint8_t crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; ++i) {
      uint8_t in = data[i];
      for (uint8_t b = 0; b < 8; ++b) {
        uint8_t mix = (crc ^ in) & 0x01;
        crc >>= 1;
        if (mix) crc ^= 0x8C;
        in >>= 1;
      }
    }
    return crc;
  }

private:
  uint8_t _pin;
};
