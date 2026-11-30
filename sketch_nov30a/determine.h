#include <Complex.h>

#define MotorPWM_A 4   // Left motor PWM pin
#define MotorPWM_B 5   // Right motor PWM pin

#define INA1A 32        // Left motor direction input 1
#define INA2A 34        // Left motor direction input 2
#define INA1B 30        // Right motor direction input 1
#define INA2B 36        // Right motor direction input 2

#define ENCODER_LEFT 2    // Left motor encoder
#define ENCODER_RIGHT 18   // Right motor encoder

#define BRAKE_LIGHTS_LEFT 27
#define BRAKE_LIGHTS_RIGHT 33

#define LED_FLT_pin 49
#define LED_FLH_pin 47
#define LED_FLL_pin 45

#define LED_FRT_pin 43
#define LED_FRH_pin 41
#define LED_FRL_pin 39

#include <Adafruit_BusIO_Register.h>
#include <Adafruit_GenericDevice.h>
#include <Adafruit_I2CDevice.h>
#include <Adafruit_I2CRegister.h>
#include <Adafruit_SPIDevice.h>

#include <Adafruit_SSD1306.h>
#include <splash.h>

#include <Adafruit_GFX.h>
#include <Adafruit_GrayOLED.h>
#include <Adafruit_SPITFT.h>
#include <Adafruit_SPITFT_Macros.h>
#include <gfxfont.h>

#include <stdint.h>

#include <string.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1 // doesn't allow there to be a reset.
#define SCREEN_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);