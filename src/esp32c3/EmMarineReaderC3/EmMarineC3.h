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
    uint32_t elapsed = capture();
    sampleUs = (float)elapsed / (kSamples - 1);
    return decode(key);
  }

  // Включить/выключить поле 125 кГц (не обязательно для чтения).
  void field(bool on) {
    if (_genPin >= 0) ledcWrite(_genPin, on ? 8 : 0);
  }

  // Скважность ШИМ: 8 = 50 %, 4 = 25 %, 2 = 12.5 %. Меньше — слабее поле,
  // помогает, если детектор перегружен близко поднесённым ключом.
  void setFieldDuty(uint8_t duty) {
    if (_genPin >= 0 && duty <= 15) ledcWrite(_genPin, duty);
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
};
