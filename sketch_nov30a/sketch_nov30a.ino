#include "directions.h"
#include <Complex.h>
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
#include "pt.h"
#include <Pixy2.h>
#include <Servo.h>


#define LTsensor_l 8
#define LTsensor_c 7 
#define LTsensor_r 6

#define SERVO 12

#define echoPin 31
#define trigPin 33
unsigned long duration;
float waveDistance;

#define BRAKE_LIGHTS_LEFT 27
#define BRAKE_LIGHTS_RIGHT 33
#define LED_FLT_pin 49
#define LED_FLH_pin 47
#define LED_FLL_pin 45
#define LED_FRT_pin 43
#define LED_FRH_pin 41
#define LED_FRL_pin 39

#define SDA 20

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1 // doesn't allow there to be a reset.
#define SCREEN_ADDRESS 0x3C

Pixy2 pixy;
Servo arm;

const String Text1 = "Total Time: "; // opening line that gets displayed
const int CENTER_X = 39;
const int SIX_SEC = 6000; // six seconds
const int FIVE_SEC = 5000; // five seconds
const int SEC = 1000;
const int MILI_SEC = 100; // 1 mili second
const int FIVE_MILI_SEC = 500;
int text_size = 1; // the font size 
int line_error;
uint8_t display_start = 0x00; // the top of the screen
uint8_t display_end = 0x0F; // the bottom of the screen
struct pt pt1; // blinkers
struct pt pt2; // line folling algorithm
struct pt pt3; // pixy camera

using namespace std;

enum blinker {
  LEFT,
  RIGHT,
  BRAKE,
  NONE,
};
blinker b1 = LEFT;

static int blink(struct pt *pt) {
  static uint32_t timestamp;
  PT_BEGIN(pt);
  for(;;){
    switch (b1) {
      case LEFT:
        digitalWrite(LED_FLT_pin, HIGH);
        digitalWrite(LED_FLH_pin, HIGH);
        digitalWrite(LED_FLL_pin, HIGH);
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= FIVE_MILI_SEC);
        digitalWrite(LED_FLT_pin, LOW);
        digitalWrite(LED_FLH_pin, LOW);
        digitalWrite(LED_FLL_pin, LOW);
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= FIVE_MILI_SEC);
        Serial.println(" | Turning left!");
      break;
      case RIGHT:
        digitalWrite(LED_FRT_pin, HIGH);
        digitalWrite(LED_FRH_pin, HIGH);
        digitalWrite(LED_FRL_pin, HIGH);
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= FIVE_MILI_SEC);
        digitalWrite(LED_FRT_pin, HIGH);
        digitalWrite(LED_FRH_pin, HIGH);
        digitalWrite(LED_FRL_pin, HIGH);
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= FIVE_MILI_SEC);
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
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= SEC);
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
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= SEC);
        Serial.println(" | Cruising!");
      break;
      default:
        timestamp = millis();
        PT_WAIT_UNTIL(pt, (millis() - timestamp) >= SEC);
        Serial.println(" | Cruising!");
      break;
    }
  }
  PT_END(pt);
}

direction d1 = HRIGHT; // initially STOP, but changed to LLEFT to test and stuff

static void lineFollower(struct pt *pt){
  static uint32_t timestamp;
  PT_BEGIN(pt);
  for(;;){

    /*
  
    int left_sensor = digitalRead(LTsensor_l);
    int center_sensor = digitalRead(TLsensor_c);
    int right_sensor = digitalRead(TLsensor_r);
  
    if (d1 = STOP){
      d1 = STOP;
    }
    else if (LTsensor_l == true && LTsensor_c == true && LTsensor_r == true){ //detecting all so straight
      d1 = FORWARD;
    }
    else if(LTsensor_l == false && LTsensor_c == true && LTsensor_r == true){ //detecting slight drift left so light left
      d1 = LLEFT;
    }
    else if(LTsensor_l == false && LTsensor_c == false && LTsensor_r == true){ //detecting hard drift left so hard left
      d1 = HLEFT;
    }
    else if(LTsensor_l == true && LTsensor_c == true && LTsensor_r == false){ //detecting slight drift right so light right
      d1 = LRIGHT;
    }
    else if(LTsensor_l == true && LTsensor_c == false && LTsensor_r == false){ //detecting hard drift right so hard right
      d1 = HRIGHT;
    }
    timestamp = millis();
    PT_WAIT_UNTIL(pt, (millis() - timestamp) >= MILI_SEC);
    */
  }
  PT_END(pt);
}

static int pixyCode(struct pt *pt){
  static uint32_t timestamp;
  int8_t result;
  PT_BEGIN(pt);
  for(;;){
    
    result = pixy.line.getMainFeatures();
    if(result >= 0 && pixy.line.numVectors > 0){
      auto &v = pixy.line.vectors[0];
      int error = (int)v.m_x1 - CENTER_X;
      line_error = error;
      Serial.print("Line error: ");
      Serial.println(error);
    }
    else{
      line_error = -99;
      Serial.println("No line/ read error");
    }
    if (result >= 0 && pixy.line.numBarcodes > 0){
      Serial.print("Barcode: ");
      Serial.println(pixy.line.barcodes[0].m_code);
    }
    
    int barcodeResult = pixy.line.getAllFeatures(LINE_BARCODE, false);
    int code;
    for(int i = 0; i < pixy.line.numBarcodes; i++) {
      code = pixy.line.barcodes[i].m_code;
    }
    
    switch(code){
      case 0: // starts
        d1; // something to start the thing.
      break;
      case 1: // turn right. So in driver it's the switch case: HRIGHT
        Serial.println("1");
        d1 = HRIGHT;
      break;
      case 2: // u-turn to the right.
        Serial.println("2");
        d1 = URIGHT;
      break;
      case 3: // u-turn to the left.
        Serial.println("3");
        d1 = ULEFT;
      break;
      case 4: // turn left. So in driver it's the switch case: HLEFT
        d1 = HLEFT;
      break;
      case 5: // stop
        d1 = STOP;
      break;
      case 6: // animal, slow
        d1 = SLOW;
      break;
      default:

      break;
    }
    timestamp = millis();
    PT_WAIT_UNTIL(pt, (millis() - timestamp) >= MILI_SEC);
  }
  PT_END(pt);
}

static int ultraSonic(struct pt *pt){
  static uint32_t timestamp;
  int8_t result;
  PT_BEGIN(pt);
  for(;;){
    
    digitalWrite(trigPin, LOW);
    timestamp = millis();
    PT_WAIT_UNTIL(pt, (millis() - timestamp) >= 2);

    digitalWrite(trigPin, HIGH);
    timestamp = millis();
    PT_WAIT_UNTIL(pt, (millis() - timestamp) >= 10);
    
    digitalWrite(trigPin, LOW);
    duration = pulseIn(echoPin, HIGH, 30000UL);
    

    if(duration == 0){
      Serial.println("No object dectected.");
    }
    else{
      waveDistance = duration * 0.034 / 2.0;
    }

    Serial.print("Distance: ");
    Serial.print(waveDistance);
    Serial.println(" cm");
    timestamp = millis();
    PT_WAIT_UNTIL(pt, (millis() - timestamp) >= MILI_SEC);
  }
  PT_END(pt);
}

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void setup(){
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);
  Serial.begin(9600);

  PT_INIT(&pt1);
  PT_INIT(&pt2);
  PT_INIT(&pt3);
  
  if (pixy.init() < 0 || pixy.changeProg("line") < 0) {
    Serial.println("Pixy2 initialization failed. Check camera connection.");
    return;
  }
  arm.attach(SERVO);

  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)){ // incase it can't connect, it sends an error and puts the system in a non-value for loop
    Serial.println(F("SSD1306 allocation failed"));
    for(;;);
  }

  pinMode(LTsensor_l, INPUT_PULLUP);
  pinMode(LTsensor_c, INPUT_PULLUP);
  pinMode(LTsensor_r, INPUT_PULLUP);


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

  //QuarterTurn();
}
int x = 0;

void loop(){
  //Serial.println(Text1);
  PT_SCHEDULE(blink(&pt1));
  PT_SCHEDULE(ultraSonic(&pt2)); // I don't know which pins the ultrasonic are connected to.
   // initialized the threads, but if that doesn't work, gonna try and have these functions run on the same thread pt1
  //lineFollower(&pt2); // unecessary because using the line following camera, rather than the light sensors.
  PT_SCHEDULE(pixyCode(&pt3));


  // should add some logic for taking in pixy codes, and what the system is at before acting. basically buffering the actions.
  /*
  if (x == 0){
    QuarterTurn();
    x++;
  }
  Serial.println(driver(d1));
  if (driver(d1) == STOP){
    d1 = STOP;
  }
  */

  // this bit makes the car follow a line.
  /*
  if (line_error < -10){
    driver(LLEFT);
    b1 = LEFT;
  }
  else if (line_error > 10){
    driver(LRIGHT);
    b1 = RIGHT;
  }
  else if (line_error == -99){
    driver(STOP);
    b1 = BRAKE;
  }
  else{
    driver(FORWARD);
    b1 = NONE;
  }
  */

  //driver(ULEFT); // is the u turn to the left
  //driver(LRIGHT); // is the u turn to the right
  

  /*
  arm.write(0); // basic code to get the servo to move. probably should do stuff with this, because the camera needs to detect if there's an animal.
  delay(1000);
  arm.write(90);
  delay(1000);
  
  arm.write(160);
  delay(1000);
  */
  
}