#pragma once
#include <driver/adc.h>

// C3: ADC1_CHANNEL_n == GPIO n (n = 0..4).
static inline adc1_channel_t adcChannelForPin(uint8_t pin) {
  switch (pin) {
    case 0: return ADC1_CHANNEL_0;
    case 1: return ADC1_CHANNEL_1;
    case 2: return ADC1_CHANNEL_2;
    case 3: return ADC1_CHANNEL_3;
    default: return ADC1_CHANNEL_4;
  }
}

uint16_t analogReadFast(byte pin) {
  adc1_channel_t ch = adcChannelForPin(pin);
  adc1_config_channel_atten(ch, ADC_ATTEN_DB_12);
  return adc1_get_raw(ch);
}

uint16_t analogReadFast0() {  // RFID DAT = GPIO0
  adc1_config_channel_atten(ADC1_CHANNEL_0, ADC_ATTEN_DB_12);
  return adc1_get_raw(ADC1_CHANNEL_0);
}
