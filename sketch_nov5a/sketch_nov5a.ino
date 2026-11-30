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

static volatile int16_t count_left = 0;

float rotation = 3.125;
float RPM = 0;

int cas = 0;
char data;

using namespace std;

const int resolution = 20;
const int cap = 10;
int outer_speed = 255;
int h = 255;
int a = 384;
double speed;

double calculated_arr[resolution + cap];

enum blinker {
  LEFT,
  RIGHT,
  BRAKE,
  NONE,
};
blinker b = NONE;

void setup() {
  Serial.begin(9600);

  pinMode(ENCODER_LEFT, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT), ISRMotorLeft, FALLING);

  pinMode(MotorPWM_A, OUTPUT);
  pinMode(MotorPWM_B, OUTPUT);

  pinMode(INA1A, OUTPUT);
  pinMode(INA2A, OUTPUT);

  pinMode(INA1B, OUTPUT);
  pinMode(INA2B, OUTPUT);

  calc_func();
  for (int i = 0; i < resolution; i++){
    speed = (calculated_arr[i] + outer_speed) / 2;
    Serial.print(calculated_arr[i]);
    Serial.print(" , ");
    Serial.print(outer_speed);
    blink(i);
  }
  // put your setup code here, to run once:

}

void calc_func(){
  double full_length = 4;
  double shard = full_length / resolution;
  double power;
  
  double x;
  int k = 0;
  for (int i = resolution; i > 0; i--){
    x = i * 1.0 * shard;
    power  = 2.0 - (x * 1.0);
    calculated_arr[k] = a * -pow(x, power) + h * 1.0;
    k++;
  }
}

void blink(int i) {
  if (calculated_arr[i] > outer_speed + 1){
    b = RIGHT;
  }
  else if (calculated_arr[i] < outer_speed - 1){
    b = LEFT;
  }
  else if (calculated_arr[i] < speed && outer_speed < speed){
    b = BRAKE;
  }
  else{
    b = NONE;
  }

  switch (b) {
    case LEFT:
      Serial.println(" | Turning left!");
    break;
    case RIGHT:
      Serial.println(" | Turning right!");
    break;
    case BRAKE:
      Serial.println(" | Breaking!");
    break;
    case NONE:
      Serial.println(" | Cruising!");
    break;
    default:
      Serial.println(" | Cruising!");
    break;
  }
}

void Forward(int outer_speed = 0, int inner_speed = 0)
{

  // Set motor speeds
  analogWrite(MotorPWM_A, outer_speed);
  analogWrite(MotorPWM_B, inner_speed);

  // Left Motor Direction
  digitalWrite(INA1A, HIGH);
  digitalWrite(INA2A, LOW);

  // Right Motor Direction
  digitalWrite(INA1B, HIGH);
  digitalWrite(INA2B, LOW);
}


void ISRMotorLeft()
{
  count_left++;
}

int go = 0;

void loop() {
  switch (go){
    case 0:
      for (int j = 0; j < 1; j++){
        for (int i = 0; i < resolution + cap; i++){
          /*
          if(Serial.available() > min_val)
          {      //  Send data only when you receive data:
          data = Serial.read();
          }
          */

          Serial.print("Data : ");
          Serial.println(data);


          cas = calculated_arr[i];



          count_left = 0;
          Forward(cas, h);
          // Measure pulses for 100 milliseconds
          delay(0.8);
          // Convert encoder pulse count to RPM
          RPM = count_left * rotation;
          // Display calculated RPM
          Serial.print("RPM = ");
          Serial.println(RPM);
          // Display cooresponding PMW to RPM
          Serial.print("PWM = ");
          Serial.println(cas);
        }
      }
      
      go++;
    break;
    default:
     Forward(0, 0);
    break;
  }


  // Reset encoder pulse count

  // put your main code here, to run repeatedly:

}
