#include <Complex.h>
//#include <iostream>
//#include <format>
//#include <iomanip>
//#include <limits>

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

const String Line_1 = "Total Time: "; // opening line that gets displayed
const int min_val = 0;
const int competing_val = 1;
const int later_val = 2;
const int SIX_SEC = 6000; // six seconds
const int FIVE_SEC = 5000; // five seconds
const int MILI_SEC = 100; // 1 mili second
const int mode_max = 3;
int text_size = 1; // the font size 
uint8_t display_start = 0x00; // the top of the screen
uint8_t display_end = 0x0F; // the bottom of the screen

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1 // doesn't allow there to be a reset.
#define SCREEN_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

static volatile int16_t count_left = 0;
static volatile int16_t count_right = 0;

float RPM_A = 0, RPM_B = 0, Robot_speed = 0;
int Left_PWM, Right_PWM;
float Speed_target = 5;
float error, last_error = 0, total_error = 0, KP = 2, KI = 0, KD = 1;

float distance = 0.75; // meter
float ellapsed_distance = 0;


float rotation = 3.125;
float Left_RPM = 0, Right_RPM = 0;

int cas = 0;
char data;

using namespace std;

int resolution = 100;
const int cap = 21;
int outer_speed = 255;
int h = 50;
int a = 384;
int total_time = 0;
const int TENTH = 100;
double speed;



double calculated_arr[100 + cap];

enum blinker {
  LEFT,
  RIGHT,
  BRAKE,
  NONE,
};
blinker b = NONE;


void Left_PID(int rpm, float speed){
  last_error = error;
  error = speed - rpm;
  total_error = total_error + error;
  Left_PWM = Left_PWM +  
    KP * error +
    KI * total_error + 
    KD * (error - last_error);
}

void Right_PID(int rpm, float speed){
  last_error = error;
  error = speed - rpm;
  total_error = total_error + error;
  Right_PWM = Right_PWM +  
    KP * error +
    KI * total_error + 
    KD * (error - last_error);
}



void setup() {
  Serial.begin(9600);
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)){ // incase it can't connect, it sends an error and puts the system in a non-value for loop
    Serial.println(F("SSD1306 allocation failed"));
    for(;;);
  }

  update_time(1);


  pinMode(ENCODER_LEFT, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT), ISRMotorLeft, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT), ISRMotorRight, FALLING);

  pinMode(MotorPWM_A, OUTPUT);
  pinMode(MotorPWM_B, OUTPUT);

  pinMode(INA1A, OUTPUT);
  pinMode(INA2A, OUTPUT);

  pinMode(INA1B, OUTPUT);
  pinMode(INA2B, OUTPUT);

  
  // put your setup code here, to run once:

}

void blink(int i) {
  b = i;

  switch (b) {
    case LEFT:
      digitalWrite(LED_FLT_pin, HIGH);
      digitalWrite(LED_FLH_pin, HIGH);
      digitalWrite(LED_FLL_pin, HIGH);
      Serial.println(" | Turning left!");
    break;
    case RIGHT:
      digitalWrite(LED_FRT_pin, HIGH);
      digitalWrite(LED_FRH_pin, HIGH);
      digitalWrite(LED_FRL_pin, HIGH);
      Serial.println(" | Turning right!");
    break;
    case BRAKE:
      digitalWrite(LED_FLT_pin, HIGH);
      digitalWrite(LED_FLH_pin, HIGH);
      digitalWrite(LED_FLL_pin, HIGH);
      digitalWrite(LED_FRT_pin, HIGH);
      digitalWrite(LED_FRH_pin, HIGH);
      digitalWrite(LED_FRL_pin, HIGH);
      digitalWrite(BRAKE_LIGHTS_LEFT, HIGH);
      digitalWrite(BRAKE_LIGHTS_RIGHT, HIGH);
      Serial.println(" | Breaking!");
    break;
    case NONE:
      digitalWrite(BRAKE_LIGHTS_LEFT, LOW);
      digitalWrite(BRAKE_LIGHTS_RIGHT, LOW);
      digitalWrite(LED_FLT_pin, LOW);
      digitalWrite(LED_FRT_pin, LOW);
      digitalWrite(LED_FLH_pin, LOW);
      digitalWrite(LED_FLL_pin, LOW);
      digitalWrite(LED_FRH_pin, LOW);
      digitalWrite(LED_FRL_pin, LOW);
      Serial.println(" | Cruising!");
    break;
    default:
      Serial.println(" | Cruising!");
    break;
  }
}

void Forward()
{
  // Left Motor Direction
  digitalWrite(INA1A, HIGH);
  digitalWrite(INA2A, LOW);

  // Right Motor Direction
  digitalWrite(INA1B, HIGH);
  digitalWrite(INA2B, LOW);
  // Set motor speeds
  analogWrite(MotorPWM_A, Left_PWM);
  analogWrite(MotorPWM_B, Right_PWM);
}

void Stop()
{
  digitalWrite(INA1A, LOW); 
  digitalWrite(INA2A, LOW); // Left Forward

  digitalWrite(INA1B, LOW); 
  digitalWrite(INA2B, LOW); // Right Backward
  analogWrite(MotorPWM_A, 0);
  analogWrite(MotorPWM_B, 0);
}

void TURN_LEFT(){
  digitalWrite(INA1A, HIGH); 
  digitalWrite(INA2A, LOW); // Left Forward

  digitalWrite(INA1B, LOW); 
  digitalWrite(INA2B, HIGH); // Right Backward
  analogWrite(MotorPWM_A, 65);
  analogWrite(MotorPWM_B, 65);
}


void ISRMotorLeft()
{
  count_left++;
}

void ISRMotorRight()
{
  count_right++;
}

float tireD = 3.14159265 * 0.065;
int go = 5;

float Distance(float r, float s){
  return (r *  (s / 60.0) * tireD);
}
int time = 0;
int turns = 0;

void loop() {
  switch(go){
    case 0: // straight line
      if (ellapsed_distance <= distance){
        count_left = 0;
        count_right = 0;
        Forward();
        delay(TENTH);
        update_time(TENTH / 1000);
        Left_RPM = count_left * rotation;
        Right_RPM = count_right * rotation;
        Left_PWM = 100;
        Right_PWM = Left_PWM;
        ellapsed_distance += Distance(Left_RPM, 0.1);
      }
      else{
        go = 1;
        break;
      }
    case 1:
      Stop();
      delay(500);
      update_time(500 / 1000);
      go = 2;
      distance = 3.14159 * 0.5 * 0.155;
      ellapsed_distance = 0;
      Speed_target = 65;
      break;
    case 2: // turn"      
      if (ellapsed_distance <= distance )
      {
        TURN_LEFT();
        Left_RPM = count_left * rotation;
        Right_RPM = count_right * rotation;
        count_left = 0;
        count_right = 0;
        delay(TENTH);
        update_time(TENTH / 1000);
        time += TENTH;
        if (time % 500 == 0){
          time = 0;
          blink(1);
        }
        else{
          blink(3);
        }
        ellapsed_distance += Distance(Right_RPM, 0.1);
      }
      else{
        go = 3;
        break;
      }
    case 3:
      Stop();
      distance = 0.75;
      ellapsed_distance = 0;
      Speed_target = 65;
      delay(400);
      update_time(400 / 1000);
      if (turns >= 3){
        go == 5;
        break;
      }
      else{
        turns++;
        go = 0;
        break;
      }
    default:
      Stop();
      delay(TENTH);
      blink(2);
      break;
  }
}

void update_time(int time){
  display.clearDisplay();
  display.print(Line_1 + time); // setting our custom text to be displayed
  display.display(); // displaying the text
}