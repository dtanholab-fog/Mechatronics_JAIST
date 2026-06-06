#include<Servo.h>

#define mGripper A0

Servo join[4];

int values[4] = {0,0,0,0};
int raw[4] ;
int master_pin[4] = {A0,A2,A5,A4}; // array of paramater INPUT pin for master 
int slave_pin[4] = {9,6,3,10}; //array of paramater OUTPUT pin for master 

struct TrapProfile {
  float currentPos;  // Current position
  float targetPos;   // Target position receive from Python
  float currentVel;  // Current velocity
  float maxVel;      // Max velocity (rad/period)
  float maxAccel;    // Max acceleration (rad / period^2)
  int lastWritten;   // Angle of past servo
};
TrapProfile motors[4];


int lastBase = 6;
int lastShoulder=8;
int lastElbow = 8;
int lastGripper =8;


      float MAX_VEL[4]   = {2.0,  1.5,  2.0,  4.0};
      float MAX_ACCEL[4] = {0.15, 0.15, 0.08, 0.40};
      float KP[4]        = {0.15, 0.10, 0.12, 0.30};

      unsigned long lastUpdate = 0;
      const int UPDATE_INTERVAL = 12;


//function receive data after filter in angle format from python
void hearPython() {
  if (Serial.available() <= 0) return; //check if received from python 

  String line = Serial.readStringUntil('\n');
  line.trim();

  if (line.length() == 0) return;
  if (line[0] != 'c') return; // check if the string have the right tag 

  sscanf(
    line.c_str() + 1,
    "%d,%d,%d,%d",
    &values[0],
    &values[1],
    &values[2],
    &values[3]
  );
            values[0]=values[0]+115; // calibrate angle to match reality
            values[2]=30-values[2];
            values[3]=180-values[3];
  
}


// show the received data for debbug function
void ECHO(){
    Serial.print("s");
    Serial.print(values[0]);
    Serial.print(",");
    Serial.print(values[1]);
    Serial.print(",");
    Serial.print(values[2]);
    Serial.print(",");
    Serial.println(values[3]);
}

void sendMaster(){
    Serial.print("d"); // inform python know that this is begin of data
    for (int i = 0; i< 4; i ++ ){ // Send to python
    raw[i] = analogRead(master_pin[i]); 
    //join 1 range: 4 - 790
    //join 2 range: 0 - 684 
    //join 3 range: 4-584
    //gripper 4 range: 240 - 786
    if (i <3){
      Serial.print(raw[i]);
      Serial.print(",");
    }
    else { // add the new line for last char
      Serial.println(raw[i]);
    }
  }
}
void updateTrajectories() {
  for (int i = 0; i < 4; i++) {
    float err = motors[i].targetPos - motors[i].currentPos;
    float dir = (err > 0) ? 1.0 : -1.0;

    // distance for deceleration
    float decelDist = (motors[i].currentVel * motors[i].currentVel) / (2.0 * motors[i].maxAccel);

    if (abs(err) <= decelDist) {
      // deceleration
      motors[i].currentVel -= motors[i].maxAccel * dir;
      // overshoot prevent
      if ((dir > 0 && motors[i].currentVel < 0) || (dir < 0 && motors[i].currentVel > 0)) {
        motors[i].currentVel = 0;
      }
    } else {
      // Acceleration & Cruising
      motors[i].currentVel += motors[i].maxAccel * dir;
      // Apply max velocity
      if (abs(motors[i].currentVel) > motors[i].maxVel) {
        motors[i].currentVel = motors[i].maxVel * dir;
      }
    }

    // Update virtual position
    motors[i].currentPos += motors[i].currentVel;

    // Force snap to target if the error is extremely small
    if (abs(motors[i].targetPos - motors[i].currentPos) < 0.5) {
      motors[i].currentPos = motors[i].targetPos;
      motors[i].currentVel = 0.0;
    }

    // Write to the Servo only if the integer angle has changed
    int outPos = round(motors[i].currentPos);
    if (outPos != motors[i].lastWritten) {
      join[i].write(outPos);
      motors[i].lastWritten = outPos;
    }
  }
}

void setup() {
  for (int i = 0; i< 4; i ++ ){
    pinMode(slave_pin[i], OUTPUT);
    join[i].attach(slave_pin[i]);
    motors[i].currentPos = 8; //initAngle
    motors[i].targetPos = 8;
    motors[i].currentVel = 0.0;
    
    motors[i].maxVel = MAX_VEL[i];    // set Max velocity parameter to each motor
    motors[i].maxAccel = MAX_ACCEL[i]; // set Max acceleration parameter to each motor
    motors[i].lastWritten = 8;
  }
  join[0].write(6);
  join[1].write(8);
  join[2].write(8);
  
  join[3].write(8);
  Serial.begin(115200);
}

void loop() {
    sendMaster();
    
  // receive data from Python
    if (Serial.available()) {
    hearPython();
    ECHO();
  }
  

for (int j = 0; j < 4; j++) {motors[j].targetPos = values[j];}     // send signal to slave
  
  unsigned long currentMillis = millis();  // delay 
  if (currentMillis - lastUpdate >= UPDATE_INTERVAL) {
    lastUpdate = currentMillis;
    updateTrajectories();
  }
}
