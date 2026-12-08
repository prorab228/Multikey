/*
  EmMarineC3 — чтение EM-Marine / EM4100 (RFID 125 кГц) на ESP32-C3.

  Модуль не зависит от остальной прошивки MultyKey и не требует библиотек:
  только Arduino core ESP32 >= 3.0 (в нём новый LEDC API и driver/adc.h).

  Схема фронтенда — docs/reader-schematic.png:
    CL  (катушка 125 кГц, через LC-контур) -> пин генератора
    DAT (выход детектора)                  -> пин АЦП
    GND                                    -> GND

  На ESP32-C3 АЦП ADC1 есть только на GPIO0..GPIO4. На других пинах
  analogRead/adc1_get_raw не работает, поэтому begin() это проверяет.

  Как это работает:
    1) LEDC генерирует 125 кГц (меандр 50 %) на катушку;
    2) АЦП пишет 4096 отсчётов подряд (~164 мс при 40 мкс/отсчёт);
    3) по гистерезису ищем фронты огибающей и переводим их в полубиты
       Manchester-кода (полубит EM4100 = 256 мкс);
    4) перебираем все выравнивания, проверяем 9 стартовых единиц,
       чётность 10 строк, 4 столбца и стоп-бит;
    5) из 64 бит собираем те же 8 байт, что и старая прошивка MultyKey,
       поэтому ключ можно вводить/хранить как обычно (FF xx xx ...).

  Автор: MultyKey project.
*/

#pragma once

#include <Arduino.h>
#include <driver/adc.h>

#ifndef RFID_DEBUG
#define RFID_DEBUG 1  // 1 — краткая диагностика в Serial, 2 — ещё и сырые отсчёты
#endif

class EmMarineC3 {
public:
  static const int kSamples = 4096;      // 4096 * 40 мкс ≈ 164 мс
  static const int kSampleUs = 40;       // целевой период опроса АЦП
  static const int kMaxEdges = 768;      // фронтов на захват
  static const int kMaxHalf = 1536;      // полубитов на захват
  static const int kMinSwing = 40;       // меньше — считаем, что ключа нет

  // Последний результат (для отладки/вывода):
  byte rfidData[5] = {0};                // 5 значащих байт EM-Marine
  int swing = 0;                         // размах огибающей в отсчётах АЦП
  int edges = 0;                         // найдено фронтов
  int halfCells = 0;                     // восстановлено полубитов
  float sampleUs = 0;                    // реальный период опроса

  EmMarineC3() {}

  // genPin — пин катушки (CL), adcPin — пин детектора (DAT), только 0..4.
  bool begin(int genPin, int adcPin) {
    if (adcPin < 0 || adcPin > 4) return false;
    _genPin = genPin;
    _ch = channelFor(adcPin);

    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(_ch, ADC_ATTEN_DB_12);

    // 125 кГц, 4 бита: 80 МГц / (125 кГц * 16) = 40, делитель целый.
    if (!ledcAttach(genPin, 125000, 4)) return false;
    ledcWrite(genPin, 8);  // 8 из 16 = 50 %
    delay(15);             // переходные процессы детектора
    return true;
  }

  // Один захват и попытка декодирования. key[8] — формат MultyKey.
  bool search(byte key[8]) {
    fieldOn();
    delay(12);  // холодный старт: детектору нужно время после fieldOff
    uint32_t elapsed = capture();
    sampleUs = (float)elapsed / (kSamples - 1);
    return decode(key);
  }

  enum emRWType { rwUnknown,
                  T5557,
                  EM4305 };
  emRWType lastRWType = rwUnknown;
  int dbgAver = 0;
  byte dbgBits[40] = {0};
  int dbgCount = 0;
  unsigned long dbgData32 = 0, dbgData33 = 0;

  // Записать 8 байт EM-Marine в T5577 (блоки 1 и 2 + конфиг EM4100).
  // Ключ должен быть валидным кадром EM4100 (9 единиц, чётности).
  bool writeKey(byte key[8]) {
    fieldOn();
    setFieldDuty(12);  // для записи поле помощнее
    delay(13);
    lastRWType = detectRWType();
    bool ok = false;
    if (lastRWType == T5557) {
      ok = writeT5557(key);
    } else {
      // Запрограммированная T5577 в EM-режиме может уже не отдавать vendor ID.
      // Всё равно шлём конфиг EM4100 и блоки: для read-only EM это no-op.
      rfidGap(30 * 8);
      sendOp(0b10, 0, 0, 0b00000000000101001000000001000000UL, 0);
      delay(6);
      ok = writeT5557(key);
    }
    setFieldDuty(8);
    fieldOn();
    return ok;
  }

  // Включить/выключить поле 125 кГц (не обязательно для чтения).
  void field(bool on) {
    if (on) fieldOn(); else fieldOff();
  }

  // Эмуляция EM-Marine: дёргаем катушку на 2 кбит/с (как в Emmarine.h).
  void emulate(byte key[8]) {
    if (_genPin < 0) return;
    ledcDetach(_genPin);
    pinMode(_genPin, OUTPUT);
    digitalWrite(_genPin, LOW);
    delay(20);
    for (byte k = 0; k < 10; ++k) {
      for (byte i = 0; i < 8; ++i) {
        for (byte j = 0; j < 8; ++j) {
          if (key[i] & (0x80 >> j)) {
            pinMode(_genPin, INPUT);
            delayMicroseconds(250);
            pinMode(_genPin, OUTPUT);
            delayMicroseconds(250);
          } else {
            pinMode(_genPin, OUTPUT);
            delayMicroseconds(250);
            pinMode(_genPin, INPUT);
            delayMicroseconds(250);
          }
        }
      }
    }
    pinMode(_genPin, INPUT);
  }

  void stopEmulate() {
    if (_genPin < 0) return;
    pinMode(_genPin, INPUT);
    ledcAttach(_genPin, 125000, 4);
    fieldOff();
  }

  void fieldOn() {
    if (_genPin >= 0) ledcWrite(_genPin, _duty);
  }
  void fieldOff() {
    if (_genPin >= 0) ledcWrite(_genPin, 0);
  }

  // Скважность ШИМ: 8 = 50 %, 4 = 25 %, 2 = 12.5 %. Меньше — слабее поле,
  // помогает, если детектор перегружен близко поднесённым ключом.
  void setFieldDuty(uint8_t duty) {
    if (duty > 15) return;
    _duty = duty;
    if (_genPin >= 0) ledcWrite(_genPin, duty);
  }

  // Сырые отсчёты в Serial — для настройки фронтенда (RFID_DEBUG >= 2).
  void dumpSamples(Stream &s, int step = 4) {
    int col = 0;
    for (int i = 0; i < kSamples; i += step) {
      s.print(_samples[i]);
      if (++col % 32 == 0) {
        s.println();
      } else {
        s.print(' ');
      }
    }
    s.println();
  }

  // Восстановленные полубиты: удобно смотреть формат кадра чужого ключа.
  void dumpHalf(Stream &s) {
    s.print(F("half cells: "));
    s.println(halfCells);
    for (int i = 0; i < halfCells; ++i) {
      s.print(_half[i] ? '1' : '0');
      if ((i % 64) == 63) s.println();
    }
    s.println();
  }

private:
  int _genPin = -1;
  uint8_t _duty = 8;
  adc1_channel_t _ch = ADC1_CHANNEL_0;

  uint16_t _samples[kSamples];
  float _edgeUs[kMaxEdges];  // время фронта с подвыборочной точностью
  uint8_t _edgeLvl[kMaxEdges];
  uint8_t _half[kMaxHalf];

  static adc1_channel_t channelFor(int pin) {
    switch (pin) {
      case 0: return ADC1_CHANNEL_0;
      case 1: return ADC1_CHANNEL_1;
      case 2: return ADC1_CHANNEL_2;
      case 3: return ADC1_CHANNEL_3;
      default: return ADC1_CHANNEL_4;
    }
  }

  // Равномерный опрос по абсолютному времени, чтобы не копить дрейф.
  uint32_t capture() {
    uint32_t t0 = micros();
    for (int i = 0; i < kSamples; ++i) {
      uint32_t due = t0 + (uint32_t)i * kSampleUs;
      while ((int32_t)(micros() - due) < 0) {
      }
      _samples[i] = (uint16_t)adc1_get_raw(_ch);
    }
    return (uint32_t)(micros() - t0);
  }

  // 3-точечное сглаживание на лету: давит шум, не съедая лишнюю память.
  int smooth(int i) const {
    if (i <= 0 || i >= kSamples - 1) return _samples[i];
    return ((int)_samples[i - 1] + (int)_samples[i] + (int)_samples[i + 1]) / 3;
  }

  bool decode(byte out[8]) {
    int lo = 0xFFFF, hi = 0;
    for (int i = 0; i < kSamples; ++i) {
      int v = smooth(i);
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    int range = hi - lo;
    if (range < 2) {
      swing = 0;
      return false;
    }

    // 2/98-й перцентиль вместо min/max: одиночный выброс не сдвигает порог.
    int hist[32] = {0};
    for (int i = 0; i < kSamples; ++i) {
      int b = (int)((long)(smooth(i) - lo) * 31 / range);
      if (b < 0) b = 0;
      if (b > 31) b = 31;
      hist[b]++;
    }
    int tail = kSamples / 50;  // 2 %
    int acc = 0, pLo = lo;
    for (int b = 0; b < 32; ++b) {
      acc += hist[b];
      if (acc >= tail) {
        pLo = lo + range * b / 31;
        break;
      }
    }
    acc = 0;
    int pHi = hi;
    for (int b = 31; b >= 0; --b) {
      acc += hist[b];
      if (acc >= tail) {
        pHi = lo + range * b / 31;
        break;
      }
    }

    swing = pHi - pLo;
    if (swing < kMinSwing) return false;

    int mid = (pLo + pHi) / 2;
    int hyst = swing / 8;
    if (hyst < 4) hyst = 4;

    // Фронты огибающей с гистерезисом. Время фронта уточняем линейной
    // интерполяцией между отсчётами — это важно при медленном АЦП.
    edges = 0;
    uint8_t state = (smooth(0) > mid) ? 1 : 0;
    for (int i = 1; i < kSamples && edges < kMaxEdges; ++i) {
      int v = smooth(i);
      if (!state) {
        if (v > mid + hyst) {
          float thr = (float)(mid + hyst);
          float v0 = (float)smooth(i - 1);
          float frac = (v != v0) ? (thr - v0) / ((float)v - v0) : 0.5f;
          _edgeUs[edges] = ((float)(i - 1) + frac) * sampleUs;
          _edgeLvl[edges] = 1;
          state = 1;
          ++edges;
        }
      } else {
        if (v < mid - hyst) {
          float thr = (float)(mid - hyst);
          float v0 = (float)smooth(i - 1);
          float frac = (v != v0) ? (thr - v0) / ((float)v - v0) : 0.5f;
          _edgeUs[edges] = ((float)(i - 1) + frac) * sampleUs;
          _edgeLvl[edges] = 0;
          state = 0;
          ++edges;
        }
      }
    }
    if (edges < 24) return false;

    // Интервал между фронтами кратен полубиту (256 мкс).
    // 256 мкс -> 1 полубит, 512 мкс -> 2 полубита того же уровня.
    halfCells = 0;
    for (int k = 0; k + 1 < edges; ++k) {
      float dUs = _edgeUs[k + 1] - _edgeUs[k];
      if (dUs < 80.0f) continue;  // дребезг
      int cells = (int)(dUs / 256.0f + 0.5f);
      if (cells < 1) cells = 1;
      if (cells > 3) {       // пауза/потеря фронта — начинаем поток заново
        halfCells = 0;
        continue;
      }
      if (halfCells + cells > kMaxHalf) break;
      for (int c = 0; c < cells; ++c) _half[halfCells++] = _edgeLvl[k];
    }
    if (halfCells < 128) return false;

    if (tryFrame(_half, halfCells, 0, out)) return true;
    // Полярность детектора зависит от конкретной платы — пробуем инвертировать.
    return tryFrame(_half, halfCells, 1, out);
  }

  // Перебор выравниваний: 64 бита = 128 полубитов.
  bool tryFrame(const uint8_t *h, int len, int inv, byte out[8]) {
    for (int o = 0; o + 128 <= len; ++o) {
      uint8_t bits[64];
      bool ok = true;
      for (int i = 0; i < 64; ++i) {
        uint8_t a = h[o + 2 * i] ^ inv;
        uint8_t b = h[o + 2 * i + 1] ^ inv;
        if (a == b) {  // в Manchester полубиты всегда разные
          ok = false;
          break;
        }
        bits[i] = a;  // 1 = высокий, затем низкий
      }
      if (!ok) continue;

      int ones = 0;
      for (int i = 0; i < 9; ++i) ones += bits[i];
      if (ones != 9) continue;       // 9 стартовых единиц
      if (bits[63] != 0) continue;   // стоп-бит

      // Чётность 10 строк: 4 бита данных + бит чётности = чётное число единиц.
      bool parityOk = true;
      for (int g = 0; g < 10 && parityOk; ++g) {
        int s = 0;
        for (int j = 0; j < 5; ++j) s += bits[9 + g * 5 + j];
        if (s & 1) parityOk = false;
      }
      if (!parityOk) continue;

      // Чётность 4 столбцов: 10 бит данных столбца + столбцовый бит.
      for (int j = 0; j < 4 && parityOk; ++j) {
        int s = bits[59 + j];
        for (int g = 0; g < 10; ++g) s += bits[9 + g * 5 + j];
        if (s & 1) parityOk = false;
      }
      if (!parityOk) continue;

      // 40 значащих бит (по 4 из каждой строки) -> 5 байт rfidData.
      byte data[5] = {0};
      int di = 0;
      for (int g = 0; g < 10; ++g) {
        for (int j = 0; j < 4; ++j) {
          if (bits[9 + g * 5 + j]) data[di >> 3] |= (byte)(0x80 >> (di & 7));
          ++di;
        }
      }

      // 64 бита -> 8 байт в формате MultyKey (стартовые единицы дают FF ...).
      byte buf[8] = {0};
      for (int i = 0; i < 64; ++i)
        if (bits[i]) buf[i >> 3] |= (byte)(0x80 >> (i & 7));

      memcpy(rfidData, data, 5);
      memcpy(out, buf, 8);
      return true;
    }
    return false;
  }

  // ---------- запись T5577 ----------

  int calcAverageU() {
    unsigned long sum = 512;
    for (byte i = 0; i < 255; ++i) {
      delayMicroseconds(10);
      sum += adc1_get_raw(_ch);
    }
    return (int)(sum >> 8);
  }

  // 0/1 — уровень после перехода, 2 — таймаут.
  byte ttAComp(int aver, int period = 230, unsigned long timeOut = 600, int offset = 30) {
    aver += offset;
    bool init = adc1_get_raw(_ch) > aver;
    unsigned long tEnd = micros() + timeOut;
    do {
      bool st = adc1_get_raw(_ch) > aver;
      if (st != init) {
        tEnd = micros() + period;
        delayMicroseconds(83);
        st = adc1_get_raw(_ch) > aver;
        if (st == init) continue;
        delayMicroseconds((int)(tEnd - micros()));
        return st ? 1 : 0;
      }
    } while (micros() < tEnd);
    return 2;
  }

  void txBit(byte data) {
    if (data & 1) delayMicroseconds(54 * 8);
    else delayMicroseconds(24 * 8);
    rfidGap(19 * 8);
  }

  void rfidGap(unsigned int tm) {
    fieldOff();
    delayMicroseconds(tm);
    fieldOn();
  }

  void sendOp(byte opCode, unsigned long password = 0, byte lockBit = 0,
              unsigned long data = 0, byte blokAddr = 1) {
    (void)password;
    txBit(opCode >> 1);
    txBit(opCode & 1);
    if (opCode == 0) return;
    txBit(lockBit & 1);
    if (data != 0) {
      for (byte i = 0; i < 32; ++i) txBit((data >> (31 - i)) & 1);
    }
    txBit(blokAddr >> 2);
    txBit(blokAddr >> 1);
    txBit(blokAddr & 1);
    delay(4);
  }

  bool blockRead(byte *buf, int aver) {
    dbgAver = aver;
    dbgCount = 0;
    int inv = 0;
    for (int i = 0; i < 33; ++i) {
      byte ti = ttAComp(aver, 230, 2000, 10);
      if (i < 40) dbgBits[i] = ti;
      dbgCount = i + 1;
      if (ti == 2) return false;
      if (i == 0) {
        inv = ti;  // стартовый бит задаёт полярность ответа
        continue;
      }
      int bit = i - 1;
      if (ti ^ inv) buf[bit >> 3] |= (byte)(0x80 >> (bit & 7));
      else buf[bit >> 3] &= (byte)~(0x80 >> (bit & 7));
    }
    return true;
  }

  // Читает vendor ID, пишет конфиг EM4100 и проверяет, что это T5577.
  emRWType detectRWType() {
    unsigned long data32, data33;
    byte buf[4] = {0};

    // Пустая T5577 после включения сидит в test mode и сыплет тест-кадром.
    // Reset (opcode 00) выводит её из test mode, после чего она слушает команды.
    rfidGap(30 * 8);
    sendOp(0b00, 0, 0, 0, 0);
    delay(6);

    int aver = calcAverageU();  // ДО команды: после неё ответ уже уйдёт
    rfidGap(30 * 8);
    sendOp(0b11, 0, 0, 0, 1);  // read vendor id
    if (!blockRead(buf, aver)) return rwUnknown;
    data32 = ((unsigned long)buf[0] << 24) | ((unsigned long)buf[1] << 16) |
             ((unsigned long)buf[2] << 8) | buf[3];
    dbgData32 = data32;

    delay(4);
    rfidGap(20 * 8);
    // Конфиг EM4100: Manchester, RF/64, 125 кГц.
    data33 = 0b00000000000101001000000001000000UL;
    sendOp(0b10, 0, 0, data33, 0);
    delay(4);

    aver = calcAverageU();
    rfidGap(30 * 8);
    sendOp(0b11, 0, 0, 0, 1);
    if (!blockRead(buf, aver)) return rwUnknown;
    data33 = ((unsigned long)buf[0] << 24) | ((unsigned long)buf[1] << 16) |
             ((unsigned long)buf[2] << 8) | buf[3];
    dbgData33 = data33;
    sendOp(0b00, 0, 0, 0, 0);
    delay(6);
    // Чтения vendor ID могут расходиться на несколько бит из-за таймингов.
    unsigned long x = data32 ^ data33;
    int diff = 0;
    while (x) {
      diff += (x & 1);
      x >>= 1;
    }
    if (diff > 8) return rwUnknown;
    return T5557;
  }

  bool writeT5557(byte *key) {
    delay(6);
    for (byte k = 0; k < 2; ++k) {
      unsigned long data32 = ((unsigned long)key[0 + (k << 2)] << 24) |
                             ((unsigned long)key[1 + (k << 2)] << 16) |
                             ((unsigned long)key[2 + (k << 2)] << 8) |
                             (unsigned long)key[3 + (k << 2)];
      rfidGap(30 * 8);
      sendOp(0b10, 0, 0, data32, k + 1);  // блоки 1 и 2
      delay(6);
    }
    delay(6);
    rfidGap(30 * 8);
    sendOp(0b00);
    delay(4);

    // Проверяем чтением: после записи метка должна отдавать EM4100.
    setFieldDuty(8);
    fieldOff();
    delay(10);
    fieldOn();
    delay(15);

    byte back[8];
    if (!search(back)) return false;
    return memcmp(back, key, 8) == 0;
  }
};
