#include <PID_v1.h>

// L298N H-Bridge Connection PINs
#define L298N_enA 9   // PWM
#define L298N_in1 12  // Dir Motor A
#define L298N_in2 13  // Dir Motor A
#define L298N_in3 7   // Dir Motor B
#define L298N_in4 8   // Dir Motor B
#define L298N_enB 11  // PWM

#define right_encoder_phaseA 3
#define right_encoder_phaseB 5
#define left_encoder_phaseA 2
#define left_encoder_phaseB 4

//support variables to count the ticks of the right and the left encoders
unsigned int right_encoder_counter = 0;
unsigned int left_encoder_counter = 0;

String right_encoder_sign = "p";  //p(positive) / clockwise
String left_encoder_sign = "p";   //p(positive) / clockwise

double right_wheel_meas_vel = 0.0;  //rotational velocity of the right wheel in rad/sec
double left_wheel_meas_vel = 0.0;   //rotational velocity of the left wheel in rad/sec

//to keep track of whether the received command is for the right wheel or the left wheel
bool is_right_wheel_cmd = false;
bool is_left_wheel_cmd = false;

//variable to store the received cmd velocity
char value[] = "00.00";
uint8_t value_idx = 0;  //to iterate through the chars

bool is_cmd_complete = false;  //keep track of whether the cmd has been fully completed or not

//keep track of whether the wheels are rotating clockwise (forward) or ccw (reverse)
bool is_right_wheel_forward = true;
bool is_left_wheel_forward = true;

// store the actual command velocities received
double right_wheel_cmd_vel = 0.0;
double left_wheel_cmd_vel = 0.0;


//support variable for dt calculation
unsigned long last_millis = 0;
const unsigned long interval = 100;  //fixed interval in milliseconds


//store the velocities to be sent after PID
double right_wheel_cmd = 0.0;
double left_wheel_cmd = 0.0;

//trial and error
double Kp_r = 11.5;
double Ki_r = 7.5;
double Kd_r = 0.1;
double Kp_l = 11.8;
double Ki_l = 7.5;
double Kd_l = 0.1;


PID rightMotor(&right_wheel_meas_vel, &right_wheel_cmd, &right_wheel_cmd_vel, Kp_r, Ki_r, Kd_r, DIRECT);  //construction takes as input the measured velocity, the command to be sent and the one received from the serial, kp, ki, kd
PID leftMotor(&left_wheel_meas_vel, &left_wheel_cmd, &left_wheel_cmd_vel, Kp_l, Ki_l, Kd_l, DIRECT);




void setup() {
  // Set pin modes for L298N
  pinMode(L298N_enA, OUTPUT);
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);

  pinMode(L298N_enB, OUTPUT);
  pinMode(L298N_in3, OUTPUT);
  pinMode(L298N_in4, OUTPUT);

  //configuration for GA25 encoder motor
  pinMode(right_encoder_phaseB, INPUT);
  attachInterrupt(digitalPinToInterrupt(right_encoder_phaseA), rightEncoderCallback, RISING);  //execute the function when the waveform moves from low to high (rising edge)

  pinMode(left_encoder_phaseB, INPUT);
  attachInterrupt(digitalPinToInterrupt(left_encoder_phaseA), leftEncoderCallback, RISING);  //execute the function when the waveform moves from low to high (rising edge)


  // Set Motor Rotation Direction (Initialization)
  digitalWrite(L298N_in1, HIGH);
  digitalWrite(L298N_in2, LOW);

  digitalWrite(L298N_in3, HIGH);
  digitalWrite(L298N_in4, LOW);


  rightMotor.SetMode(AUTOMATIC);
  leftMotor.SetMode(AUTOMATIC);


  Serial.begin(115200);
}

void loop() {

  if (Serial.available()) {
    char chr = Serial.read();
    if (chr == 'r')  //if the first char is r, its the command for the right wheel
    {
      is_right_wheel_cmd = true;
      is_left_wheel_cmd = false;
      value_idx = 0;
      is_cmd_complete = false;  //reset it
    } else if (chr == 'l') {
      is_right_wheel_cmd = false;
      is_left_wheel_cmd = true;
      value_idx = 0;
      is_cmd_complete = false;
    } else if (chr == 'p') {
      //make the wheels rotate in the positive direction / clockwise
      if (is_right_wheel_cmd && !is_right_wheel_forward)  //if the command is for the right wheel and the right wheel is not rotating clockwise
      {
        //invert the direction of rotation
        digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
        digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
        is_right_wheel_forward = true;
      } else if (is_left_wheel_cmd && !is_left_wheel_forward)  //if the command is for the left wheel and the left wheel is not rotating clockwise
      {
        //invert the direction of rotation
        digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
        digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
        is_left_wheel_forward = true;
      }
    } else if (chr == 'n') {
      //make the wheels rotate in the negative direction / c.clockwise
      if (is_right_wheel_cmd && is_right_wheel_forward)  //if the command is for the right wheel and the right wheel is rotating clockwise / moving forward
      {
        //invert the direction of rotation
        digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
        digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
        is_right_wheel_forward = false;
      } else if (is_left_wheel_cmd && is_left_wheel_forward)  //if the command is for the left wheel and the left wheel is rotating clockwise / moving forward
      {
        //invert the direction of rotation
        digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
        digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
        is_left_wheel_forward = false;
      }
    } else if (chr == ',') {
      if (is_right_wheel_cmd) {
        right_wheel_cmd_vel = atof(value);  //convert the char array to double and assign it to the cmd vel
      } else if (is_left_wheel_cmd) {
        left_wheel_cmd_vel = atof(value);  //convert the char array to double and assign it to the cmd vel
        is_cmd_complete = true;            //since the received string format of e.g. rp11.11,ln8.88,
      }
      //reset
      value_idx = 0;
      value[0] = '0';
      value[1] = '0';
      value[2] = '.';
      value[3] = '0';
      value[4] = '0';
      value[5] = '\0';
    }
    // if none of the above, the received char is actually the velocity command
    else {
      if (value_idx < 5)  //max is 00.00
      {
        value[value_idx] = chr;
        value_idx++;
      }
    }
  }

  unsigned long current_millis = millis();  //store the current

  if (current_millis - last_millis >= interval)  //if dt exceeds 100ms then recalculate the velocities
  {
    right_wheel_meas_vel = 10 * right_encoder_counter * (60.0 / 385.0) * 0.10472;  //   rpm = 60 * (no of counts / 35(gear reudction ratio) * 11(ppr)))     //multiply by 10 cuz of 0.1s delay  angular vel in rad/sec  = rpm * 0.10472
    left_wheel_meas_vel = 10 * left_encoder_counter * (60.0 / 385.0) * 0.10472;


    //compute the commands to be sent
    rightMotor.Compute();  //updates the right_wheel_cmd
    leftMotor.Compute();   //updates the left_wheel_cmd


    //filter for a cleaner behaviour after PID tuning (force 0)
    if (right_wheel_cmd_vel == 0.0) {
      right_wheel_cmd = 0.0;
    }
    if (left_wheel_cmd_vel == 0.0) {
      left_wheel_cmd = 0.0;
    }

    //compose the string to be sent to ROS2 via serial communication
    String encoder_read = "r" + right_encoder_sign + String(right_wheel_meas_vel) + ",l" + left_encoder_sign + String(left_wheel_meas_vel) + ",";
    Serial.println(encoder_read);  //sent to the serial port

    last_millis = current_millis;  //update the last_millis to the current_millis

    right_encoder_counter = 0;  //rest for the next iteration
    left_encoder_counter = 0;   //rest for the next iteration


    //write the tuned PWM commands to the enable pins
    analogWrite(L298N_enA, right_wheel_cmd);
    analogWrite(L298N_enB, left_wheel_cmd);
  }
}


//callback function when phaseA waveform changes from low to high (Right Motor)
void rightEncoderCallback() {

  right_encoder_counter++;                        //increase the encoder count  (ticks)
  if (digitalRead(right_encoder_phaseB) == HIGH)  //if phase B waveform is also high, it indicates that the rotation is in clockwise
  {
    right_encoder_sign = "p";
  } else {
    right_encoder_sign = "n";  //counter clock wise rotation
  }
}

//callback function when phaseA waveform changes from low to high (Left Motor)
void leftEncoderCallback() {

  left_encoder_counter++;                        //increase the encoder count  (ticks)
  if (digitalRead(left_encoder_phaseB) == HIGH)  //if phase B waveform is also high, it indicates that the rotation is in clockwise
  {
    left_encoder_sign = "n";
  } else {
    left_encoder_sign = "p";  //counter clock wise rotation
  }
}
