#define MotorPWM_A 4   // Left motor PWM pin
#define MotorPWM_B 5   // Right motor PWM pin
#define INA1A 32        // Left motor direction input 1
#define INA2A 34        // Left motor direction input 2
#define INA1B 30        // Right motor direction input 1
#define INA2B 36        // Right motor direction input 2
#define ENCODER_LEFT 2    // Left motor encoder
#define ENCODER_RIGHT 18   // Right motor encoder

static volatile int16_t count_left = 0;
static volatile int16_t count_right = 0;
float RPM_A = 0, RPM_B = 0, Robot_speed = 0;
float Speed_target = 5;
float error, last_error = 0, total_error = 0, KP = 2, KI = 0, KD = 1;

float rotation = 3.125;
float Left_RPM = 0, Right_RPM = 0;

int total_time = 0;
int PWM;
int tireD = 6.5;

const int TENTH = 100;
const int defaultSpeed = 70;
const int halfSpeed = defaultSpeed;// defaultSpeed / 2;
int speed = defaultSpeed;

double ellapsed_distance = 0;
double distance;

enum direction {
  FORWARD,
  HLEFT,
  LLEFT,
  HRIGHT,
  LRIGHT,
  STOP,
  SLOW,
  ULEFT,
  URIGHT,
};

void ISRMotorLeft()
{
  count_left++;
}

void ISRMotorRight()
{
  count_right++;
}

void PID(){
  error = (long)count_left * rotation - (long)count_right * rotation;
  //error = speed - rpm;
  total_error = total_error + error;
  PWM =  
    KP * error +
    KI * total_error + 
    KD * (error - last_error);
  last_error = error;
}

direction Distance(float r, float s, direction x){
  if (ellapsed_distance <= distance){
    //r = count_right * rotation;
    ellapsed_distance += (r *  (s / 60.0) * tireD);
    count_left = 0;
    return x;
  }
  else{
    return STOP;
  }
}

void speedControler(int s){
  if (s = 0){
    speed = halfSpeed;
  }
  else{
    speed = defaultSpeed;
  }
}

void Forward(int leftSpeed = speed, int rightSpeed = speed)
{
  leftSpeed = constrain(leftSpeed - PWM, 0, 255);
  rightSpeed = constrain(rightSpeed + PWM, 0, 255);

  // Left Motor Direction
  digitalWrite(INA1A, HIGH);
  digitalWrite(INA2A, LOW);

  // Right Motor Direction
  digitalWrite(INA1B, HIGH);
  digitalWrite(INA2B, LOW);
  // Set motor speeds
  analogWrite(MotorPWM_A, leftSpeed);
  analogWrite(MotorPWM_B, rightSpeed);
}

void LightLeft(){
  digitalWrite(INA1A, LOW); 
  digitalWrite(INA2A, HIGH); // Left Backward 

  digitalWrite(INA1B, HIGH); 
  digitalWrite(INA2B, LOW); // Right Foward
  analogWrite(MotorPWM_A, speed);
  analogWrite(MotorPWM_B, speed);
}

void HardRight(){
  digitalWrite(INA1A, LOW); 
  digitalWrite(INA2A, HIGH); // Left Forward

  digitalWrite(INA1B, HIGH); 
  digitalWrite(INA2B, LOW); // Right Backward
  analogWrite(MotorPWM_A, speed);
  analogWrite(MotorPWM_B, speed);
}

void LightRight(){
  digitalWrite(INA1A, HIGH); 
  digitalWrite(INA2A, LOW); // Left Forward

  digitalWrite(INA1B, LOW); 
  digitalWrite(INA2B, HIGH); // Right Backward
  analogWrite(MotorPWM_A, speed);
  analogWrite(MotorPWM_B, speed);
}

void HardLeft(){
  digitalWrite(INA1A, LOW); 
  digitalWrite(INA2A, HIGH); // Left Backward

  digitalWrite(INA1B, HIGH); 
  digitalWrite(INA2B, LOW); // Right Foward
  analogWrite(MotorPWM_A, speed);
  analogWrite(MotorPWM_B, speed);
}

void QuarterTurn(){
  ellapsed_distance = 0;
  distance = 3.14159 * 0.155;
}

void HalfTurn(){
  ellapsed_distance = 0;
  distance = 3.14159 * 0.155;
}

void ThreeFourthsTurn(){
  ellapsed_distance = 0;
  distance = 3.14159 * 0.155 * 3;
}

void Stop() {
  digitalWrite(INA1A, LOW); digitalWrite(INA2A, LOW);
  digitalWrite(INA1B, LOW); digitalWrite(INA2B, LOW);
  analogWrite(MotorPWM_A, 0);
  analogWrite(MotorPWM_B, 0);
}

direction driver(int c){
  count_left = 0;
  count_right = 0;
  int x;
  PID();
  switch(c){
    case FORWARD:
      Forward();
      delay(100);
    break;
    case HLEFT:
      HardLeft();
      delay(100);
      Right_RPM = count_right * rotation;
      x = Distance(Right_RPM, 0.1, HLEFT);
      if (x == STOP){
        return STOP;
      }
    break;
    case LLEFT: // probably won't need these ones
      LightLeft();
      delay(100);
    break;
    case HRIGHT:
      HardRight();
      delay(100);
      Left_RPM = count_left * rotation;
      x = Distance(Left_RPM, 0.1, HRIGHT);
      if (x == STOP){
        return STOP;
      }
    break;
    case LRIGHT: // probably won't need these ones
      LightRight();
      delay(100);
    break;
    case STOP:
      Stop();
      delay(100);
    break;
    case SLOW:
      speed = halfSpeed;
      Forward();
      delay(100);
    case ULEFT:
      Forward(200, 5);
      delay(100);
    break;
    case URIGHT:
      Forward(5, 200);
      delay(100);
    break;
    break;
  }
}