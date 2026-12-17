# Hill-Dash
A  car game which can run on esp 8266  and esp 32
HILL DASH - WIRING 


OLED (SSD1306 128x64, I2C):
  OLED VCC  -> 3V3
  OLED GND  -> GND
  OLED SDA  -> GPIO4
  OLED SCL  -> GPIO5

BUTTONS (momentary, to GND, internal pull-up):
  GAS button   leg 1 -> GPIO14
  GAS button   leg 2 -> GND
  BRAKE button leg 1 -> GPIO12
  BRAKE button leg 2 -> GND

BUZZER (optional):
  Buzzer +  -> GPIO13
  Buzzer -  -> GND

----------------------------------------
BOARD LABELS
----------------------------------------
ESP8266 NodeMCU / D1 mini:
  GPIO4  = D2
  GPIO5  = D1
  GPIO14 = D5
  GPIO12 = D6
  GPIO13 = D7

ESP32 Dev Module:
  GPIO4  = IO4
  GPIO5  = IO5
  GPIO14 = IO14
  GPIO12 = IO12
  GPIO13 = IO13

----------------------------------------
ESP32 ONLY - OPTIONAL BRAKE MOVE
----------------------------------------
GPIO12 is an ESP32 boot-strapping pin.
Do NOT hold BRAKE while resetting/powering up.
To avoid it completely:
  BRAKE button -> GPIO27 (instead of GPIO12)
  and in hillclimb8266.ino change:
  constexpr uint8_t PIN_BRAKE = 27;

----------------------------------------
ARDUINO IDE
----------------------------------------
ESP8266: board "NodeMCU 1.0 (ESP-12E Module)" or "LOLIN(WEMOS) D1 R2 & mini"
ESP32:   board "ESP32 Dev Module"
Libraries: Adafruit GFX Library + Adafruit SSD1306
