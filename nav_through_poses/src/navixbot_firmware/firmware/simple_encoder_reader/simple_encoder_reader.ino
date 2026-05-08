  // L298N H-Bridge Connection PINs
#define L298N_enA 9  // PWM
#define L298N_in1 12  // Dir Motor A
#define L298N_in2 13  // Dir Motor A
#define right_encoder_phaseA 3
#define right_encoder_phaseB 5


unsigned int right_encoder_counter = 0;
String right_encoder_sign = "p"; //p(positive) / clockwise 
double right_wheel_meas_vel = 0.0; //rotational velocity of the right wheel in rad/sec





void setup() {
  // Set pin modes for L298N
  pinMode(L298N_enA, OUTPUT);
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);

  //configuration for GA25 encoder motor
  pinMode(right_encoder_phaseB, INPUT); 
  attachInterrupt(digitalPinToInterrupt(right_encoder_phaseA), rightEncoderCallback, RISING); //execute the function when the waveform moves from low to high (rising edge)

  
  // Set Motor Rotation Direction
  digitalWrite(L298N_in1, LOW);
  digitalWrite(L298N_in2, HIGH);

  Serial.begin(115200);
}

void loop() {
  right_wheel_meas_vel = 10 * right_encoder_counter * (60.0/385.0) * 0.10472; //   rpm = 60 * (no of counts / 35(gear reudction ratio) * 11(ppr)))     //multiply by 10 cuz of 0.1s delay  angular vel in rad/sec  = rpm * 0.10472 
  String encoder_read = "r" + right_encoder_sign + String(right_wheel_meas_vel);  //r +  p/n + angul ar velocity
  Serial.println(encoder_read);
  right_encoder_counter = 0; //rest for the next iteration 
  analogWrite(L298N_enA, 100);
  delay(100); //0.1 second delay 
}


//callback functino when phaseA waveform changes from low to high
void rightEncoderCallback() 
{
  
  right_encoder_counter++; //increase the encoder count  (ticks)
  if(digitalRead(right_encoder_phaseB) == HIGH) //if phase B waveform is also high, it indicates that the rotation is in clockwise
  {
    right_encoder_sign = "p";
  }
  else
  {
    right_encoder_sign = "n"; //counter clock wise rotation
  }
}




