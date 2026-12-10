#include "esp32-hal-gpio.h"
/*class Button
{
  int Pin;
  bool Click = false;
  public:
  Button(int pin)
  {
    Pin = pin;

  }

  void clear()
  {
    Click = false;
  }


  bool click()
  {
    return Click;
  }

  bool hold()
  {
    return false;
  }

  void tickRaw()
  {
    if(Click == false)
    {
      Click = digitalRead(Pin);
    }
  }

};*/


#include "pins_arduino.h"
#include <Wire.h>
#include <GyverOLED.h>
#include <Ticker.h>
#include "Config.h"

#define VERSION "  1.4.0"
#define TICK_TIME 500
#define DISPLAY_LINES_COUNT 5 //для 128x64

#define BUTTON_INPUT  //через кнопки или энкодер
//GyverOLED<SSH1106_128x64> oled;
//GyverOLED<SSD1306_128x32, OLED_BUFFER> oled;
GyverOLED<SSD1306_128x64, OLED_BUFFER> oled(0x3C); 

// Простая кнопка вместо EncButton/GyverIO: на ядре ESP32 3.x GyverIO
// не собирается (нет структуры GPIO). Логика та же: click/hold/tickRaw.
class Button {
public:
  explicit Button(uint8_t pin) : _pin(pin) {}

  void tickRaw() {
    bool pressed = !digitalRead(_pin);
    uint32_t now = millis();
    if (pressed != _lastRaw) {
      _lastRaw = pressed;
      _changeMs = now;
    }
    if (now - _changeMs < 15) return;  // антидребезг: 2 тика по 10 мс
    if (pressed && !_stable) {
      _stable = true;
      _pressMs = now;
      _click = true;
    } else if (!pressed && _stable) {
      _stable = false;
    }
    if (_stable && (now - _pressMs > 700)) _hold = true;
  }

  bool click() { return _click; }
  bool hold() { return _hold; }
  void clear() {
    _click = false;
    _hold = false;
  }
  // Для проверки меню по Serial без физических кнопок.
  void simulateClick() { _click = true; }

private:
  uint8_t _pin;
  bool _lastRaw = false;
  bool _stable = false;
  bool _click = false;
  bool _hold = false;
  uint32_t _changeMs = 0;
  uint32_t _pressMs = 0;
};

//#ifdef BUTTON_INPUT
  Button bt_up(5); 
  Button bt_press(7); 
  Button bt_down(10); 
/*#else
  EncButton eb(12, 14, 13); //vemos
#endif*/
//EncButton eb(D7,D6,D5); //encA, encB, btn //nodemcu
Ticker blinker;
//Фигачим прерывание
    void timerIsr()
    {
   // #ifdef BUTTON_INPUT
      bt_up.tickRaw();
      bt_press.tickRaw(); 
      bt_down.tickRaw();
  /*  #else
      eb.tickRaw();
      #endif*/
    }

class DisplayMenu {
  public:
    int selectMenu = 0;
    bool hasDisplay = false;

    static bool i2cPresent(uint8_t addr) {
      Wire.beginTransmission(addr);
      return Wire.endTransmission() == 0;
    }

  void init(bool reverse = false) {
    //#ifdef BUTTON_INPUT
      pinMode(5, INPUT_PULLUP);
      pinMode(7, INPUT_PULLUP);
      pinMode(10, INPUT_PULLUP);
    //#endif

    blinker.attach_ms(10, timerIsr);

    // Если OLED нет — работаем headless, только Serial/кнопки.
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
    // Некоторым SSD1306 нужно время после подачи питания.
    for (byte i = 0; i < 5 && !hasDisplay; ++i) {
      delay(60);
      hasDisplay = i2cPresent(0x3C);
    }
    if (!hasDisplay) {
      Serial.print(F("OLED: 0x3C not found on SDA="));
      Serial.print(PIN_OLED_SDA);
      Serial.print(F(" SCL="));
      Serial.print(PIN_OLED_SCL);
      if (i2cPresent(0x3D)) {
        Serial.println(F(" (found 0x3D, unsupported address)"));
      } else {
        Serial.println(F(" (headless)"));
      }
      return;
    }

    oled.init(PIN_OLED_SDA, PIN_OLED_SCL);

      oled.flipH(reverse);
      oled.flipV(reverse);

    //oled.setContrast(255);
    oled.clear();  // очистка   
    oled.setScale(2);
    oled.setCursor(2, 2);
    oled.print(" MultyKey");
    oled.setCursor(3, 4);
    oled.print(VERSION);
    oled.update();
    oled.setScale(1);
    //delay(500);
  }

  void PrintMessageDisplay(String message, int pos = 2) {
    if (!hasDisplay) return;
    oled.setCursor(0, pos);
    oled.print(message);
    oled.update();
  }

  #define VREF 3.3      // точное напряжение на пине 5V (в данном случае зависит от стабилизатора на плате Arduino)
  #define DIV_R1 1000.  // точное значение 10 кОм резистора
  #define DIV_R2 4000.   // точное значение 4.7 кОм резистора
  float getVin()
  {
    // На C3 нельзя смешивать новый analogRead() с legacy adc1_get_raw():
    // ядро 3.x ругается "ADC: CONFLICT". Питание тут не критично.
    return 0.0f;
  }

  void ClearDisplay() {
    if (!hasDisplay) return;
    oled.clear();  // очистка
    oled.home();   // курсор в 0,0
    oled.print("MultyKey");
    oled.print(VERSION);
    oled.print(" ");
    oled.print(getVin());
    oled.fastLineH(10, 10, 118, 1); 
  }

  //выводим только 5 пунктов меню
  void ShowMenu(String Menu[], int len, int select) {
    if (!hasDisplay) return;

    byte page =select/DISPLAY_LINES_COUNT; //Просто делением определяем какую страницу надо выдать

    for (int i = 0; i < DISPLAY_LINES_COUNT; i++) {
      if(i+page*DISPLAY_LINES_COUNT < len)
      {
        String message = Menu[i+page*DISPLAY_LINES_COUNT];

        if (i+page*DISPLAY_LINES_COUNT == select) message = '>' + message;
        else message = ' ' + message;

        oled.setCursor(0, i + 2);
        oled.print(message);
      }
      
      
    }
    //aфигачим полосу прокрутки
    byte pos = 50*(float(select)/len)+15;
  //  Serial.println(pos);
    oled.fastLineV(127, pos-4, pos+4, 1);
    oled.update();
  }

  bool ShowMenuAllowed = true; // работает лучше
  int MenuHandler(String Menu[], int len) {
    ClearDisplay();
    if(ShowMenuAllowed)
        {
          ShowMenu(Menu, len, selectMenu);
          ShowMenuAllowed = false;
        }
    bool result = false;
   // #ifdef BUTTON_INPUT
          if (bt_up.click() || bt_press.click() || bt_down.click()) {
          if (bt_up.click()) selectMenu -= 1;
          if (bt_down.click()) selectMenu += 1;

          if (selectMenu < 0) selectMenu = len - 1;
          if (selectMenu >= len) selectMenu = 0;

          
          
          
          if (bt_press.click()) result = true; 

          bt_up.clear();
          bt_down.clear();
          bt_press.clear();
          ShowMenuAllowed = true;
          
        }
   /* #else
      if (eb.left() || eb.right()  || eb.press()) {
        if (eb.left()) selectMenu -= 1;
        if (eb.right()) selectMenu += 1;
        if (selectMenu < 0) selectMenu = len - 1;
        if (selectMenu >= len) selectMenu = 0;

        if (eb.press()) result =  true;
        eb.clear();
        ShowMenuAllowed = true;
      }

    #endif*/

    return result;
  }

  unsigned long time = 0;

  bool tickAllowed() {
    if(millis() - time >= TICK_TIME) {
      time = millis();
      //Serial.println("tickAllowed");
      //Serial.println(time);
      return true;
    }
    return false;
  }

  bool ShowPageAllowed = true; // работает лучше
  int ShowPage(String header, String lines[], int len, bool update = false) //Заголовок, страницы и нужно ли обновить
  {
    if (/*tickAllowed() ||*/ ShowPageAllowed || update) //рисуется долго, чтоб кнопка нормально читалась
    { 
      if (hasDisplay) {
        ClearDisplay();
        oled.setCursor(0, 1);
        oled.print(header);
        for (int i = 0; i < len; i++) 
        {
          oled.setCursor(0, 2 + i);
          oled.print(lines[i]);
        }
        oled.update();
      }
      ShowPageAllowed = false;
    }

   
    signed char result = 0;

    //#ifdef BUTTON_INPUT
     /* if (bt_up.tick() || bt_press.tick() || bt_down.tick()) {
        ShowPageAllowed = true;
        if (bt_up.click()) return -1;
        if (bt_down.click()) return 1;
        if (bt_press.click()) return  2;
        //delay(10);
      }*/
      
      if (bt_up.click()) {ShowPageAllowed = true; result = -1;}
      if (bt_down.click()) {ShowPageAllowed = true; result = 1;}
      if (bt_up.hold()) {ShowPageAllowed = true; result = -10;}
      if (bt_down.hold()) {ShowPageAllowed = true; result = 10;}
      if (bt_press.click()) {ShowPageAllowed = true; result =  2;}
      bt_up.clear();
      bt_down.clear();
      bt_press.clear();
      

   /* #else
      if (eb.left()||eb.right()||eb.press()) {
        ShowPageAllowed = true;       
        if (eb.left()) result = -1;
        if (eb.right()) result = 1;
        if (eb.press()) result =  2;
        eb.clear();      
      }
      
    #endif*/
    return result;
  }
};