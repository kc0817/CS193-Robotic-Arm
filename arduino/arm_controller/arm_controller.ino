#include <Servo.h>
#include <Adafruit_INA219.h>
#include <initializer_list>

const int numServos = 7;
const int shoulder1Index = 1;
const int shoulder2Index = 2;
const int grabberI = 6;
bool enabled = true;

// I store data for each servo in parallel lists
Servo servos[numServos];
String names[numServos] {
  String("t"),
  String("s"), 
  String("s2"), 
  String("e"), 
  String("wp"), 
  String("wr"), 
  String("g")
};
int pins[numServos] = {3, 4, 5, 6, 7, 8, 9};

// each list in servoMap is defined as: [pwm1, pwm2, angle1, angle2]
// where pwm1 corresponds with angle1, and pwm2 corresponds with angle2
// where angle1 and angle2 are the min and max angles of the servos
const float servoMap[numServos][4] = {
  {560, 2350, -82, 82}, // turret
  {550, 2350, -76.5, 86.5}, // shoulder 1
  {0, 0, 0, 0}, // shoulder 2 (dont use; we just mirror shoulder 1)
  {2350, 550, -44.5, 118.5}, // elbow
  {550, 2350, -76.5, 86.5}, // wrist pitch
  {550, 2350, -82, 82}, // wrist roll
  {1400, 2150, 0, 1} // grabber
};

// measured in degrees/sec
int servoMaxSpeeds[numServos] = {
  70,
  70,
  70,
  80,
  100,
  -1,
  -1
};
float speedPercentage = 1;

// data regarding grabber current sensor
Adafruit_INA219 currentSensor;
bool currentSensorFound = false;
const float graspCurrentThreshold_mA = 100;
bool grabberClosing = false;
bool sendLiveCurrent = false;
const float grabberClosingSpeed = .5;
float grabberCurrent = 0;

// whether to hold response until joint movements are done or not
bool moveBlocking = false;

int shouldPower[numServos] = {1, 1, 1, 1, 1, 1, 1};
float endTargetAngles[numServos] = {0, 0, 0, 0, 0, 0, 0};
float curTargetAngles[numServos] = {0, 0, 0, 0, 0, 0, 0}; // assumed current angles
float travelDists[numServos] = {0, 0, 0, 0, 0, 0, 0};
float absAngles[numServos] = {0, 0, 0, 0, 0, 0, 0}; 
int locked[numServos] = {0, 0, 0, 0, 0, 0, 0};

unsigned long prevMicros;
const float TIME_STEP = .0083;
float dt;
float timeSinceStart = 0;

void setup() {
  Serial.begin(9600);

  for (int i = 0; i < numServos; i++) {
    servos[i].attach(pins[i]);
  }

  currentSensorFound = currentSensor.begin();
  if (currentSensorFound) {
    currentSensor.setCalibration_32V_1A();
  }

  // initiating servos to zero positions
  prevMicros = micros();
  powerServosRaw(endTargetAngles);
  for (int i = 0; i < numServos; i++) {
    shouldPower[i] = 0;
  }
}

void loop() {
  // standardizing loop times
  unsigned long curMicros = micros();
  dt = (curMicros - prevMicros) / 1e6;
  if (dt < TIME_STEP) {
    return;
  }
  prevMicros = curMicros;
  timeSinceStart += dt;

  // send back fresh current readings if currently constructing current graph
  grabberCurrent = currentSensor.getCurrent_mA();
  if (sendLiveCurrent) {
    writeBack({grabberCurrent + String(",") + timeSinceStart});
  }


  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');

    // checking all valid commands and performing corresponding actions
    if (data == "get_angles") {
      String curTargets = "";
      String endTargets = "";
      for (int i = 0; i < numServos; i++) {
        curTargets += curTargetAngles[i] + String(", ");
        endTargets += (round(endTargetAngles[i]*10)/10.) + String(", ");
      }
      writeBack({curTargets, endTargets});
    }
    
    else if (data == "start") {
      enabled = true;
      writeBack({String("Arm enabled")});
    } 
    
    else if (data == "stop") {
      enabled = false;
      writeBack({String("Arm disabled")});
    } 
    
    else if (!enabled) {
      writeBack({String("Arm current disabled")});
    } 
    
    // I added a change port feature so I wouldn't have to re deploy if a port breaks
    else if (data.substring(0, 7) == "ch_port") {
      int portSeparator = data.indexOf(" ", 8);
      if (portSeparator == -1) {
        writeBack({String("Invalid ch_port command")});
        return;
      }
      int fromPort = data.substring(8, portSeparator).toInt();
      int toPort = data.substring(portSeparator+1).toInt();

      if (fromPort == 0 || toPort == 0) {
        writeBack({String("Invalid port numbers")});
        return;
      }

      bool portTaken = indexOf(toPort, pins, numServos) != -1;
      if (portTaken) {
        writeBack({String("Port ") + toPort + String(" already taken by ") + names[indexOf(toPort, pins, numServos)]});
        return;
      }
      
      int servoI = indexOf(fromPort, pins, numServos);
      if (servoI == -1) {
        writeBack({String("No servo at port ") + fromPort});
        return;
      }
      servos[servoI].detach();
      servos[servoI].attach(toPort);
      pins[servoI] = toPort;
      writeBack({String("Port move successful")});
  
    } 

    else if (data.substring(0, 5) == "speed") {
      speedPercentage = constrain(data.substring(6).toDouble(), 0, 10);
      writeBack({String("Set speed to ") + speedPercentage});
    }
    else if (data == "check_grabber_current") {
      writeBack({String("closing: ") + grabberClosing + String(", current: ") + grabberCurrent + String(" mA")});
    }
    // gc for grabber close in current sensing mode
    else if (data.substring(0, 2) == "gc") {
      if (!currentSensorFound) {
        writeBack({String("no current sensor found")});
      }
      else {
        if (data.substring(3) == "send_current") {
          sendLiveCurrent = true;
        }
        grabberClosing = true;
        endTargetAngles[grabberI] = 0;
        shouldPower[grabberI] = 0;
        writeBack({String("closing grabber")});
      }
    }
    else if (data.substring(0, 4) == "lock") {
      int in = indexOf(data.substring(5), names, numServos);
      locked[in] = 1;
      shouldPower[in] = 1;
      if (in == shoulder1Index) {
        locked[shoulder2Index] = 1;
      shouldPower[shoulder2Index] = 1;
      }
      writeBack({String("locked joint ") + names[in]});
    }
    else if (data.substring(0, 6) == "unlock") {
      int in = indexOf(data.substring(7), names, numServos);
      locked[in] = 0;
      shouldPower[in] = 0;
      if (in == shoulder1Index) {
        locked[shoulder2Index] = 0;
        shouldPower[shoulder2Index] = 0;
      }
      writeBack({String("unlocked joint ") + names[in]});
    }
    else if (data == "get_locks") {
      String lockStr = "";
      for (int i = 0; i < numServos; i++) {
        lockStr += locked[i] + String(",");
      }
      writeBack({lockStr});
    }

    // the data will come in the form: move a1,a2,a3,a4,a5,a6,
    // each a_n is optional; sometimes it will be ommitted
    else if (data.substring(0, 4) == "move") {
      moveBlocking = data.substring(0, 13) == "move_blocking";
      data = data.substring(data.indexOf(" ")+1);

      for (int i = 0; i < numServos; i++) {
        // the shoulder2 servo should mimic the shoulder1 servo, even if cmd says otherwise
        // (so that the servos don't fight each other)
        if (i == shoulder2Index) {
          shouldPower[shoulder2Index] = shouldPower[shoulder1Index];
          if (shouldPower[shoulder1Index]) {
            endTargetAngles[shoulder2Index] = -endTargetAngles[shoulder1Index];
            travelDists[shoulder2Index] = travelDists[shoulder1Index];
          }
        } else {
          int endI = data.indexOf(",");
          if (endI == 0) {
            shouldPower[i] = 0;
          } 
          else if (locked[i]) {
            writeBack({String("cannot move ") + names[i] + String(" because it's locked")});
            return;
          }
          else {
            shouldPower[i] = 1;
            if (endI == -1) {
              endTargetAngles[i] = data.toDouble();
              
            } else {
              endTargetAngles[i] = data.substring(0, endI).toDouble();
            }
            endTargetAngles[i] = constrain(endTargetAngles[i], servoMap[i][2], servoMap[i][3]);
            travelDists[i] = abs(endTargetAngles[i] - curTargetAngles[i]);
          }
          data = data.substring(endI+1);
        }
      }
      
      // immediately send response if moveBlocking is false
      if (!moveBlocking) {
        String angleStr = String("angles: ");
        String powerStr = String("should power: ");
        for (int i = 0; i < numServos; i++) {
          angleStr += endTargetAngles[i] + String(", ");
          powerStr += shouldPower[i] + String(", ");
        }
        writeBack({angleStr, powerStr});
      }
      
    } else {
      writeBack({String("Invalid Serial message: ") + data});
    }
  }

  powerServos();
}

// when a servo is commanded to an angle, I don't immediately set the servo to that angle
// Instead, I interpolate it's target angle from the current angle to the ending angle
// so that I can control the speed the servo moves at (otherwise I can't)
void powerServos() {
  if (endTargetAngles[grabberI] != 0) {
    grabberClosing = false;
  }
  // I want custom logic for the grabber when it is closing with current sensing checks
  if (grabberClosing) {
    float error = endTargetAngles[grabberI] - curTargetAngles[grabberI];

    if (abs(error) < .001) {
      sendLiveCurrent = false;
      grabberClosing = false;
      writeBack({String("done")});
    } 
    else if (grabberCurrent < graspCurrentThreshold_mA) {
      float lookahead = grabberClosingSpeed * dt * speedPercentage;
      curTargetAngles[grabberI] += min(lookahead, abs(error)) * signof(error);

      float t = constrain(calcLerpT(curTargetAngles[grabberI], servoMap[grabberI][2], servoMap[grabberI][3]), 0, 1);
      int pwm = (int)lerp(servoMap[grabberI][0], servoMap[grabberI][1], t);
      servos[grabberI].writeMicroseconds(pwm);
    }
  }
  float lookaheads[numServos] = {0, 0, 0, 0, 0, 0, 0};
  for (int i = 0; i < numServos; i++) {
    // want custom powering logic for locked joints
    if (locked[i]) {
      if (names[i] == "e") {
        endTargetAngles[i] -= lookaheads[shoulder1Index];
        curTargetAngles[i] = endTargetAngles[i];
        lookaheads[i] = -lookaheads[shoulder1Index];
      } else if (names[i] == "wp") {
        endTargetAngles[i] -= lookaheads[shoulder1Index] + lookaheads[i-1];
        curTargetAngles[i] = endTargetAngles[i];
      }
    }
    
    // don't want to normally power the grabber when its in the current sensing closing mode
    else if (shouldPower[i] && (!grabberClosing || grabberI != i)) {

      // negative values for max speeds are sentinal values
      // they signal to not interpolate at all
      if (servoMaxSpeeds[i] <= 0) {
        curTargetAngles[i] = endTargetAngles[i];
      }
      else {
        float error = endTargetAngles[i] - curTargetAngles[i];
        if (error == 0) {
          continue;
        }
        float t = constrain(abs(error) / travelDists[i], 0, 1);
        float lookahead = servoMaxSpeeds[i] * speedPercentage * dt * get_lookahead_scale(t);
        if (abs(error) <= lookahead) {
          curTargetAngles[i] = endTargetAngles[i];
          lookaheads[i] = error;
        } else {
          curTargetAngles[i] += signof(error) * lookahead;
          lookaheads[i] = lookahead * signof(error);
        }
      }
      
    }
  }

  powerServosRaw(curTargetAngles);

  bool allDone = true; // will stay true if all joint movements finished
  for (int i = 0; i < numServos; i++) {
    if (shouldPower[i]) {
      if (abs(endTargetAngles[i] - curTargetAngles[i]) < .001) {
        shouldPower[i] = 0;
      }
      else {
        allDone = false;
      }
    }
  }
  if (moveBlocking && allDone) {
    moveBlocking = false;
    writeBack({String("movement done")});
  }
  
}
void powerServosRaw(const float angles[]) {
  int pwms[numServos];
  mapAnglesToPwms(angles, pwms);
  for (int i = 0; i < numServos; i++) {
    // I only write fresh positions to not excessively send hardware writes to the servo
    // (they are relatively time expensive)
    if (shouldPower[i] || locked[i]) {
      servos[i].writeMicroseconds(pwms[i]);
    }
  }
}

void writeBack(std::initializer_list<String> data) {
  // first send number of messages, then send actual messages
  Serial.println(data.size()); 
  for (const String& d : data) {
    Serial.println(d);
  }
}

void mapAnglesToPwms(const float angles[], int pwms[]) {
  for (int i = 0; i < numServos; i++) {
    if (i == shoulder2Index) {
      pwms[shoulder2Index] = 2900 - pwms[shoulder1Index] - 10;
      pwms[shoulder2Index] = constrain(pwms[shoulder2Index], 550, 2350);
    }
    else {
      float a = servoMap[i][0];
      float b = servoMap[i][1];
      float t = calcLerpT(angles[i], servoMap[i][2], servoMap[i][3]);
      t = constrain(t, 0, 1);
      pwms[i] = (int)lerp(a, b, t);
      if (i == shoulder1Index)
        pwms[i] = constrain(pwms[i], 570, 2330);
    }
  }
}

float lerp(const float a, const float b, const float t) {
  return a + (b - a) * t;
}

// normally, a lerp is: f(t) = a + (b-a)*t
// this function solves for t when given f(t)
float calcLerpT(const float n, const float a, const float b) {
  return (n - a) / (b - a);
}
int signof(const float n) {
  if (n > 0) {
    return 1;
  }
  if (n < 0) {
    return -1;
  }
  return 0;
}

// sinusoidal motion profiling I talked abt in the video
// the interpolation step size of the servo movement is scaled by a sin curve
// to smoothen the start and end of the movement
float get_lookahead_scale(float t) {
  float a = .5;
  return (1-a) * sin(PI * t) + a;
}

int indexOf(const int n, const int list[], const int size) {
  for (int i = 0; i < size; i++) {
    if (list[i] == n) {
      return i;
    }
  }
  return -1;
}
int indexOf(const String s, const String list[], const int size) {
  for (int i = 0; i < size; i++) {
    if (list[i] == s) {
      return i;
    }
  }
  return -1;
}