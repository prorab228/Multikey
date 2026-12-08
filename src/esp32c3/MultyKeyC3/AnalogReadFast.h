	
#pragma once
#include <driver/adc.h>
uint16_t analogReadFast(byte pin) //pin просто для совместимости
{
 
  adc1_config_channel_atten(ADC1_CHANNEL_4,ADC_ATTEN_DB_12);
  return adc1_get_raw(ADC1_CHANNEL_4); //4 пин
}

uint16_t analogReadFast0() //pin просто для совместимости
{
 
  adc1_config_channel_atten(ADC1_CHANNEL_0,ADC_ATTEN_DB_12);
  return adc1_get_raw(ADC1_CHANNEL_0); //4 пин
}