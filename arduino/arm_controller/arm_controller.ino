#include <Servo.h>
#include <Adafruit_INA219.h>
#include <initializer_list>

int signof(const float n)
{
  if (n > 0)
  {
    return 1;
  }
  if (n < 0)
  {
    return -1;
  }
  return 0;
}

// anything that can drive a joint to an angle
struct Actuator
{
  virtual ~Actuator() {}
  virtual void begin() = 0;
  virtual void powerToTarget(float t) = 0;
  virtual float getMinAngle() const = 0;
  virtual float getMaxAngle() const = 0;
  virtual bool usesPin(int p) const = 0;
  virtual void changePin(int fromPin, int toPin) = 0;
};

struct SingleServo : Actuator
{
  private:
    int pin;
    int minPwm;
    int maxPwm;
    float minAngle;
    float maxAngle;
    Servo s;

  public:
    // minPwm corresponds with minAngle, and maxPwm with maxAngle
    // (minPwm can be greater than maxPwm for servos mounted in reverse)
    SingleServo(int pin, int minPwm, int maxPwm, float minAngle, float maxAngle)
        : pin(pin), minPwm(minPwm), maxPwm(maxPwm), minAngle(minAngle), maxAngle(maxAngle) {}

    void begin() override
    {
      s.attach(pin);
    }

    void powerToTarget(float t) override
    {
      float lerpT = (constrain(t, minAngle, maxAngle) - minAngle) / (maxAngle - minAngle);
      lerpT = constrain(lerpT, 0, 1);
      s.writeMicroseconds((int)(minPwm + lerpT * (maxPwm - minPwm)));
    }

    float getMinAngle() const override { return minAngle; }
    float getMaxAngle() const override { return maxAngle; }

    bool usesPin(int p) const override
    {
      return p == pin;
    }

    void changePin(int fromPin, int toPin) override
    {
      if (fromPin != pin)
        return;
      s.detach();
      pin = toPin;
      s.attach(pin);
    }
};

// two servos driving the same joint (ex: the shoulder)
// s2 is driven from s1's pwm through s2Map so they don't fight each other
struct DoubleServo : Actuator
{
  private:
    int pin1;
    int pin2;
    int minPwm;
    int maxPwm;
    float minAngle;
    float maxAngle;
    float (*s2Map)(float &) = nullptr; // maps a servo microsecond from s1 to s2
    Servo s1;
    Servo s2;

  public:
    DoubleServo(int pin1, int pin2, int minPwm, int maxPwm, float minAngle, float maxAngle, float (*s2Map)(float &))
        : pin1(pin1), pin2(pin2), minPwm(minPwm), maxPwm(maxPwm), minAngle(minAngle), maxAngle(maxAngle), s2Map(s2Map) {}

    void begin() override
    {
      s1.attach(pin1);
      s2.attach(pin2);
    }

    void powerToTarget(float t) override
    {
      float lerpT = (constrain(t, minAngle, maxAngle) - minAngle) / (maxAngle - minAngle);
      lerpT = constrain(lerpT, 0, 1);
      float us = (int)(minPwm + lerpT * (maxPwm - minPwm));
      s1.writeMicroseconds((int)us);
      s2.writeMicroseconds((int)s2Map(us));
    }

    float getMinAngle() const override { return minAngle; }
    float getMaxAngle() const override { return maxAngle; }

    bool usesPin(int p) const override
    {
      return p == pin1 || p == pin2;
    }

    void changePin(int fromPin, int toPin) override
    {
      if (fromPin == pin1)
      {
        s1.detach();
        pin1 = toPin;
        s1.attach(pin1);
      }
      else if (fromPin == pin2)
      {
        s2.detach();
        pin2 = toPin;
        s2.attach(pin2);
      }
    }
};

// when a joint is commanded to an angle, I don't immediately set the servo to that angle
// Instead, I interpolate its target angle from the current angle to the ending angle
// so that I can control the speed the servo moves at (otherwise I can't)
struct Joint
{
  private:
    const char *name;
    Actuator *actuator;
    float curTargetAngle = 0; // assumed current angle
    float endTargetAngle = 0;
    float travelDist = 0;
    float speed = 0; // degrees/sec; <= 0 means jump straight to the target
    float speedMult = 1;
    float lastStep = 0; // how far curTargetAngle moved during the last tick
    bool locked = false;

    // sinusoidal motion profiling I talked abt in the video
    // the interpolation step size of the servo movement is scaled by a sin curve
    // to smoothen the start and end of the movement
    float get_lookahead_scale(float t)
    {
      float a = .5;
      return (1 - a) * sin(PI * t) + a;
    }

    void moveBy(float step)
    {
      curTargetAngle += step;
      lastStep = step;
      actuator->powerToTarget(curTargetAngle);
    }

  public:
    Joint(const char *name, Actuator *a, float s) : name(name), actuator(a), speed(s) {}

    void begin()
    {
      actuator->begin();
      actuator->powerToTarget(curTargetAngle);
    }

    void setTarget(float t)
    {
      endTargetAngle = constrain(t, actuator->getMinAngle(), actuator->getMaxAngle());
      travelDist = abs(endTargetAngle - curTargetAngle);
    }
    void setSpeedMult(float mult)
    {
      speedMult = mult;
    }

    // normal interpolated movement; call once per tick
    void update(float dt)
    {
      lastStep = 0;
      float error = endTargetAngle - curTargetAngle;
      if (error == 0)
        return;

      if (speed <= 0)
      {
        moveBy(error);
        return;
      }
      float scaleT = travelDist > 0 ? constrain(abs(error) / travelDist, 0, 1) : 1;
      float lookahead = dt * speed * speedMult * get_lookahead_scale(scaleT);
      if (abs(error) <= lookahead)
        moveBy(error);
      else if (lookahead > 0)
        moveBy(lookahead * signof(error));
    }

    // moves both the current and end target by delta immediately (used to compensate locked joints)
    void shift(float delta)
    {
      endTargetAngle += delta;
      lastStep = 0;
      if (delta != 0)
        moveBy(delta);
    }

    // sets the end target and steps toward it by at most maxStep, ignoring speed and easing
    void stepToward(float target, float maxStep)
    {
      endTargetAngle = target;
      float error = endTargetAngle - curTargetAngle;
      if (abs(error) <= maxStep)
        moveBy(error);
      else
        moveBy(maxStep * signof(error));
    }

    // stops any interpolated movement where it is
    void hold()
    {
      endTargetAngle = curTargetAngle;
      lastStep = 0;
    }

    void changePin(int fromPin, int toPin)
    {
      actuator->changePin(fromPin, toPin);
      actuator->powerToTarget(curTargetAngle);
    }

    bool usesPin(int p) const { return actuator->usesPin(p); }
    bool isMoving() const { return abs(endTargetAngle - curTargetAngle) >= .001; }
    bool isLocked() const { return locked; }
    void setLocked(bool l) { locked = l; }
    const char *getName() const { return name; }
    float getCurTarget() const { return curTargetAngle; }
    float getEndTarget() const { return endTargetAngle; }
    float getLastStep() const { return lastStep; }
    float getSpeedMult() const { return speedMult; }
};

// shoulder 2 is mounted mirrored to shoulder 1, so its pwm is reflected around 1445us
float mirrorShoulderPwm(float &us)
{
  return constrain(2900 - us - 10, 550, 2350);
}

// pwm values correspond with the min and max angles respectively
SingleServo turretServo(3, 560, 2350, -82, 82);
// calibrated as 550us = -76.5 deg and 2350us = 86.5 deg, but limited to 570-2330us,
// so the angle limits are shrunk by 20us * (163 deg / 1800us) = 1.81 deg to keep the same scale
DoubleServo shoulderServos(4, 5, 570, 2330, -74.69, 84.69, mirrorShoulderPwm);
SingleServo elbowServo(6, 2350, 550, -44.5, 118.5);
SingleServo wristPitchServo(7, 550, 2350, -76.5, 86.5);
SingleServo wristRollServo(8, 550, 2350, -82, 82);
SingleServo grabberServo(9, 1400, 2150, 0, 1);

// speeds measured in degrees/sec
Joint turret("t", &turretServo, 70);
Joint shoulder("s", &shoulderServos, 70);
Joint elbow("e", &elbowServo, 80);
Joint wristPitch("wp", &wristPitchServo, 100);
Joint wristRoll("wr", &wristRollServo, -1);
Joint grabber("g", &grabberServo, -1);

// order matters: it matches the order of angles in the move command,
// and locked joint compensation relies on shoulder updating before elbow before wrist pitch
const int numJoints = 6;
Joint *joints[numJoints] = {&turret, &shoulder, &elbow, &wristPitch, &wristRoll, &grabber};

bool enabled = true;

// data regarding grabber current sensor
Adafruit_INA219 currentSensor;
bool currentSensorFound = false;
const float graspCurrentThreshold_mA = 100;
bool grabberClosing = false;
bool sendLiveCurrent = false;
const float grabberClosingSpeed = .5;
float grabberCurrent = 0;

// "gc blocking" holds its response until the grabber has grasped something, closed fully, or timed out
bool grabberCloseBlocking = false;
const float graspConfirmTime = .25; // seconds the current must stay high, so brief spikes don't count
const float grabberCloseTimeout = 4;
float grabberCloseTime = 0;
float grabberContactTime = 0;

// whether to hold response until joint movements are done or not
bool moveBlocking = false;

unsigned long prevMicros;
const float TIME_STEP = .0083;
float dt;
float timeSinceStart = 0;

void setup()
{
  Serial.begin(9600);

  // attaches each servo and initiates it to its zero position
  for (int i = 0; i < numJoints; i++)
  {
    joints[i]->begin();
  }

  currentSensorFound = currentSensor.begin();
  if (currentSensorFound)
  {
    currentSensor.setCalibration_32V_1A();
  }

  prevMicros = micros();
}

void loop()
{
  // standardizing loop times
  unsigned long curMicros = micros();
  dt = (curMicros - prevMicros) / 1e6;
  if (dt < TIME_STEP)
  {
    return;
  }
  prevMicros = curMicros;
  timeSinceStart += dt;

  // send back fresh current readings if currently constructing current graph
  grabberCurrent = currentSensor.getCurrent_mA();
  if (sendLiveCurrent)
  {
    writeBack({grabberCurrent + String(",") + timeSinceStart});
  }

  if (Serial.available() > 0)
  {
    handleCommand(Serial.readStringUntil('\n'));
  }

  updateJoints();
}

// checking all valid commands and performing corresponding actions
void handleCommand(String data)
{
  if (data == "get_angles")
  {
    String curTargets = "";
    String endTargets = "";
    for (int i = 0; i < numJoints; i++)
    {
      curTargets += joints[i]->getCurTarget() + String(", ");
      endTargets += (round(joints[i]->getEndTarget() * 10) / 10.) + String(", ");
    }
    writeBack({curTargets, endTargets});
  }

  else if (data == "start")
  {
    enabled = true;
    writeBack({String("Arm enabled")});
  }

  else if (data == "stop")
  {
    enabled = false;
    writeBack({String("Arm disabled")});
  }

  else if (!enabled)
  {
    writeBack({String("Arm current disabled")});
  }

  // I added a change port feature so I wouldn't have to re deploy if a port breaks
  else if (data.substring(0, 7) == "ch_port")
  {
    int portSeparator = data.indexOf(" ", 8);
    if (portSeparator == -1)
    {
      writeBack({String("Invalid ch_port command")});
      return;
    }
    int fromPort = data.substring(8, portSeparator).toInt();
    int toPort = data.substring(portSeparator + 1).toInt();

    if (fromPort == 0 || toPort == 0)
    {
      writeBack({String("Invalid port numbers")});
      return;
    }

    int takenBy = jointIndexByPin(toPort);
    if (takenBy != -1)
    {
      writeBack({String("Port ") + toPort + String(" already taken by ") + joints[takenBy]->getName()});
      return;
    }

    int jointI = jointIndexByPin(fromPort);
    if (jointI == -1)
    {
      writeBack({String("No servo at port ") + fromPort});
      return;
    }
    joints[jointI]->changePin(fromPort, toPort);
    writeBack({String("Port move successful")});
  }

  // speed <joint_name> <mult>
  else if (data.substring(0, 5) == "speed")
  {
    int multSeparator = data.indexOf(" ", 6);
    if (multSeparator == -1)
    {
      writeBack({String("Invalid speed command")});
      return;
    }
    String name = data.substring(6, multSeparator);
    int in = jointIndexByName(name);
    if (in == -1)
    {
      writeBack({String("No joint named ") + name});
      return;
    }
    float mult = constrain(data.substring(multSeparator + 1).toDouble(), 0, 10);
    joints[in]->setSpeedMult(mult);
    writeBack({String("Set ") + joints[in]->getName() + String(" speed to ") + mult});
  }
  else if (data == "check_grabber_current")
  {
    writeBack({String("closing: ") + grabberClosing + String(", current: ") + grabberCurrent + String(" mA")});
  }
  // gc for grabber close in current sensing mode
  else if (data.substring(0, 2) == "gc")
  {
    if (!currentSensorFound)
    {
      writeBack({String("no current sensor found")});
    }
    else
    {
      if (data.substring(3) == "send_current")
      {
        sendLiveCurrent = true;
      }
      grabberClosing = true;
      grabber.stepToward(0, 0); // sets the end target without moving yet

      grabberCloseBlocking = data.substring(3) == "blocking";
      if (grabberCloseBlocking)
      {
        sendLiveCurrent = false; // live readings would get mixed up with the result
        grabberCloseTime = 0;
        grabberContactTime = 0;
      }
      else
      {
        writeBack({String("closing grabber")});
      }
    }
  }
  else if (data.substring(0, 4) == "lock")
  {
    int in = jointIndexByName(data.substring(5));
    if (in == -1)
    {
      writeBack({String("No joint named ") + data.substring(5)});
      return;
    }
    joints[in]->hold();
    joints[in]->setLocked(true);
    writeBack({String("locked joint ") + joints[in]->getName()});
  }
  else if (data.substring(0, 6) == "unlock")
  {
    int in = jointIndexByName(data.substring(7));
    if (in == -1)
    {
      writeBack({String("No joint named ") + data.substring(7)});
      return;
    }
    joints[in]->setLocked(false);
    writeBack({String("unlocked joint ") + joints[in]->getName()});
  }
  else if (data == "get_locks")
  {
    String lockStr = "";
    for (int i = 0; i < numJoints; i++)
    {
      lockStr += joints[i]->isLocked() + String(",");
    }
    writeBack({lockStr});
  }

  // the data will come in the form: move a1,a2,a3,a4,a5,a6,
  // each a_n is optional; sometimes it will be ommitted
  else if (data.substring(0, 4) == "move")
  {
    handleMove(data);
  }
  else
  {
    writeBack({String("Invalid Serial message: ") + data});
  }
}

void handleMove(String data)
{
  bool blocking = data.substring(0, 13) == "move_blocking";
  data = data.substring(data.indexOf(" ") + 1);

  // parse every angle first so a locked joint rejects the whole command
  float angles[numJoints];
  bool given[numJoints];
  for (int i = 0; i < numJoints; i++)
  {
    int endI = data.indexOf(",");
    String token = endI == -1 ? data : data.substring(0, endI);
    data = endI == -1 ? String("") : data.substring(endI + 1);

    token.trim();
    given[i] = token.length() > 0;
    angles[i] = given[i] ? token.toDouble() : 0;

    if (given[i] && joints[i]->isLocked())
    {
      writeBack({String("cannot move ") + joints[i]->getName() + String(" because it's locked")});
      return;
    }
  }

  for (int i = 0; i < numJoints; i++)
  {
    if (!given[i])
      continue;

    // opening the grabber cancels a current sensing close,
    // but closing it again while it's already closing shouldn't interrupt it
    if (joints[i] == &grabber && grabberClosing)
    {
      if (angles[i] == 0)
        continue;
      grabberClosing = false;
      sendLiveCurrent = false;
      grabberCloseBlocking = false;
    }
    joints[i]->setTarget(angles[i]);
  }

  moveBlocking = blocking;

  // immediately send response if moveBlocking is false
  if (!moveBlocking)
  {
    String angleStr = String("angles: ");
    String movingStr = String("moving: ");
    for (int i = 0; i < numJoints; i++)
    {
      angleStr += joints[i]->getEndTarget() + String(", ");
      movingStr += joints[i]->isMoving() + String(", ");
    }
    writeBack({angleStr, movingStr});
  }
}

// sends the result of "gc blocking" once it is known
// the grabber keeps gripping after "grasped" and "timeout" since grabberClosing stays true
void checkGrabberClose()
{
  grabberCloseTime += dt;
  if (grabberCurrent >= graspCurrentThreshold_mA)
    grabberContactTime += dt;
  else
    grabberContactTime = 0;

  String result = "";
  if (!grabber.isMoving())
    result = "empty";
  else if (grabberContactTime >= graspConfirmTime)
    result = "grasped";
  else if (grabberCloseTime >= grabberCloseTimeout)
    result = "timeout";

  if (result.length() > 0)
  {
    grabberCloseBlocking = false;
    writeBack({result});
  }
}

void updateJoints()
{
  if (grabberCloseBlocking)
    checkGrabberClose();

  // I want custom logic for the grabber when it is closing with current sensing checks
  if (grabberClosing)
  {
    if (!grabber.isMoving())
    {
      grabberClosing = false;
      if (sendLiveCurrent)
        writeBack({String("done")});
      sendLiveCurrent = false;
    }
    else if (grabberCurrent < graspCurrentThreshold_mA)
    {
      grabber.stepToward(0, grabberClosingSpeed * dt * grabber.getSpeedMult());
    }
  }

  for (int i = 0; i < numJoints; i++)
  {
    Joint *j = joints[i];

    // don't want to normally power the grabber when its in the current sensing closing mode
    if (j == &grabber && grabberClosing)
      continue;

    // locked joints counter the movement of the joints before them
    // so that they hold their absolute angle
    if (j->isLocked())
    {
      if (j == &elbow)
        j->shift(-shoulder.getLastStep());
      else if (j == &wristPitch)
        j->shift(-(shoulder.getLastStep() + elbow.getLastStep()));
      else
        j->shift(0);
    }
    else
    {
      j->update(dt);
    }
  }

  if (moveBlocking)
  {
    bool allDone = true; // will stay true if all joint movements finished
    for (int i = 0; i < numJoints; i++)
    {
      if (joints[i]->isMoving() && !(joints[i] == &grabber && grabberClosing))
      {
        allDone = false;
      }
    }
    if (allDone)
    {
      moveBlocking = false;
      writeBack({String("movement done")});
    }
  }
}

void writeBack(std::initializer_list<String> data)
{
  // first send number of messages, then send actual messages
  Serial.println(data.size());
  for (const String &d : data)
  {
    Serial.println(d);
  }
}

int jointIndexByPin(const int pin)
{
  for (int i = 0; i < numJoints; i++)
  {
    if (joints[i]->usesPin(pin))
    {
      return i;
    }
  }
  return -1;
}
int jointIndexByName(const String &name)
{
  for (int i = 0; i < numJoints; i++)
  {
    if (name == joints[i]->getName())
    {
      return i;
    }
  }
  return -1;
}
