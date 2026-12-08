#pragma region VEXcode Generated Robot Configuration
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "vex.h"
using namespace vex;
brain Brain;
#define waitUntil(condition) \
  do { \
    wait(5,msec); \
  } while(!(condition))
#define repeat(iterations) \
  for(int iterator = 0; iterator < iterations; iterator++)
inertial BrainInertial =inertial();
// random seed
void initializeRandomSeed() {
  wait(100,msec);
  double xAxis = BrainInertial.acceleration(xaxis) * 1000;
  double yAxis = BrainInertial.acceleration(yaxis) * 1000;
  double zAxis = BrainInertial.acceleration(zaxis) * 1000;
  int seed = int(
    xAxis + yAxis + zAxis
  );
  srand(seed);
}
void vexcodeInit() {
  initializeRandomSeed();
}
#pragma endregion VEXcode Generated Robot Configuration
#include "iq_cpp.h"
using namespace vex;
// motion limits
const double BASE_RATIO =112.0 / 12.0;
const double ELBOW_RATIO = 48.0;
const double CM_PER_DEG = 0.0144;
const double BASE_MIN_DEG = -90.0;
const double BASE_MAX_DEG = 90.0;
const double ELBOW_MIN_DEG =0.0;
const double ELBOW_MAX_DEG = 60.0;
const double CARRIAGE_MIN_CM = 0.0;
const double CARRIAGE_MAX_CM =18.8;
const double NUDGER_MIN_DEG = 0.0;
const double NUDGER_MAX_DEG = 104.0;
const double RANGE_OVERRUN_DEG = 10.0;
const double SENSOR_TO_TIP_CM = 10.0;
const double NUDGE_ANGLE =40.0;
const double NUDGE_EXTRA_DEG =20.0;
// alarm and game settings
const bool DEMO_ALARM = true;
const double MAX_CURRENT_AMP =1.0;
const int CURRENT_IGNORE_MS =200;
const bool USE_GYRO_FOR_BASE = true;
const double BASE_TOLERANCE_DEG =2.0;
const double BASE_TIMEOUT_SEC = 12.0;
const double BASE_SLOW_ZONE_DEG = 10.0;
const int BASE_SLOW_SPEED = 10;
const int SCAN_DEG =90;
const int SCAN_STEP_DEG = 5;
const int SCAN_STEPS = 2 * SCAN_DEG / SCAN_STEP_DEG + 1;
const int MIN_HEAD_MM =50;
const int MAX_HEAD_MM = 400;
const int NOT_FOUND = -999;
const double PUSH_HOLD_SEC =3.0;
const double PUSH_ANGLE_TOL_DEG =5.0;
const double PUSH_ELBOW_TOL_DEG = 2.0;
const int PUSH_RESCAN_MM =50;
const double MOTOR_DEG_PER_SEC_AT_100 = 720.0;
const int SCREEN_W =160;
const int SCREEN_H =108;
const int NUM_LANES =6;
const int LANE_W =26;
const int LANE_X0 =2;
const int PLAYER_SIZE =10;
const int PLAYER_START_Y = 49;
const int PLAYER_STEP =12;
const int CAR_W = 18;
const int CAR_H =20;
const int NUM_CARS =8;
const int FRAME_MS = 40;
const double IDLE_LIMIT_SEC =20.0;
const double SPEEDUP = 1.15;
const int GRASS_RGB = 0x2E7D32;
// device setup
motor BaseMotor(PORT1,bool(forward));
motor ElbowMotor(PORT2,bool(forward));
motor CarriageMotor(PORT3,bool(forward));
motor NudgerMotor(PORT4,bool(forward));
distance HeadSensor(PORT5);
bumper NudgeBumper(PORT6);
// game state
struct Car {
  double y;
  int lane;
  int height;
  double speed;
};
// clamp helper
double clampD(double value,double low,double high) {
  if(value < low) return low;
  if(value > high) return high;
  return value;
}
bool anyButtonPressed() {
  return Brain.buttonLeft.pressing()||Brain.buttonRight.pressing()||
         Brain.buttonCheck.pressing();
}
void waitForRelease() {
  timer releaseTimer;
  releaseTimer.clear();
  while(anyButtonPressed()&&releaseTimer.time(seconds) < 3){}
}
void showMessage(const char *line1,const char * line2) {
  Brain.Screen.setFillColor(black);
  Brain.Screen.setPenColor(white);
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(4,35,false,"%s",line1);
  Brain.Screen.printAt(4,65,false,"%s",line2);
  Brain.Screen.render();
}
void reportJam(const char *part,bool &jammed) {
  jammed = true;
  showMessage(part,"jammed!");
}
// get base angle
double baseAngle() {
  if(USE_GYRO_FOR_BASE) {
    return BrainInertial.rotation(degrees);
  }
  return BaseMotor.position(degrees) / BASE_RATIO;
}
// motor safety
bool motorOk(motor &m,timer &moveTimer,double timeoutSec) {
  if(moveTimer.time(seconds) > timeoutSec) return false;
  if(moveTimer.time(msec) > CURRENT_IGNORE_MS&&m.current(amp)>=MAX_CURRENT_AMP) return false;
  return true;
}
bool baseOutOfRange() {
  double angle = baseAngle();
  return angle < BASE_MIN_DEG - RANGE_OVERRUN_DEG||angle > BASE_MAX_DEG + RANGE_OVERRUN_DEG;
}
bool baseOk(timer &moveTimer) {
  return !baseOutOfRange()&&motorOk(BaseMotor,moveTimer,BASE_TIMEOUT_SEC);
}
// motor move helper
bool moveMotorTo(motor &m,double targetMotorDeg,int speed,const char *name,bool &jammed) {
  double start = m.position(degrees);
  if(fabs(targetMotorDeg - start) < 1) {
    return true;
  }
  double expectedSec = fabs(targetMotorDeg - start) / (MOTOR_DEG_PER_SEC_AT_100 * speed / 100.0);
  double timeoutSec =2.0 * expectedSec + 1.5;
  timer moveTimer;
  moveTimer.clear();
  bool reached =false;
  if(targetMotorDeg > start) {
    m.spin(forward,speed,percent);
    while(m.position(degrees) < targetMotorDeg&&motorOk(m,moveTimer,timeoutSec)){}
    reached = m.position(degrees)>=targetMotorDeg;
  } else {
    m.spin(reverse,speed,percent);
    while(m.position(degrees) > targetMotorDeg&&motorOk(m,moveTimer,timeoutSec)){}
    reached = m.position(degrees)<=targetMotorDeg;
  }
  m.stop(hold);
  if(!reached) {
    reportJam(name,jammed);
  }
  return reached;
}
// rotate base
void rotateBase(double targetDeg,int speed,bool &jammed) {
  targetDeg = clampD(targetDeg,BASE_MIN_DEG,BASE_MAX_DEG);
  double start = baseAngle();
  if(fabs(targetDeg - start) < BASE_TOLERANCE_DEG) {
    return;
  }
  timer moveTimer;
  moveTimer.clear();
  bool reached =false;
  if(targetDeg > start) {
    BaseMotor.spin(forward,speed,percent);
    while(baseAngle() < targetDeg - BASE_SLOW_ZONE_DEG&&baseOk(moveTimer)){}
    BaseMotor.spin(forward,BASE_SLOW_SPEED,percent);
    while(baseAngle() < targetDeg&&baseOk(moveTimer)){}
    reached = baseAngle()>=targetDeg;
  } else {
    BaseMotor.spin(reverse,speed,percent);
    while(baseAngle() > targetDeg + BASE_SLOW_ZONE_DEG&&baseOk(moveTimer)){}
    BaseMotor.spin(reverse,BASE_SLOW_SPEED,percent);
    while(baseAngle() > targetDeg&&baseOk(moveTimer)){}
    reached = baseAngle()<=targetDeg;
  }
  BaseMotor.stop(hold);
  if(!reached) {
    if(baseOutOfRange()) {
      reportJam("Base dir?",jammed);
    } else {
      reportJam("Base",jammed);
    }
  }
}
// move elbow
void tiltElbow(double targetDeg,int speed,bool &jammed) {
  targetDeg =clampD(targetDeg,ELBOW_MIN_DEG,ELBOW_MAX_DEG);
  moveMotorTo(ElbowMotor,targetDeg * ELBOW_RATIO,speed,"Elbow",jammed);
}
// extend carriage
void extendCarriage(double cm,int speed,bool &jammed) {
  if(CM_PER_DEG<=0) {
    showMessage("Set","CM_PER_DEG");
    jammed = true;
    return;
  }
  cm = clampD(cm,CARRIAGE_MIN_CM,CARRIAGE_MAX_CM);
  moveMotorTo(CarriageMotor,cm / CM_PER_DEG,speed,"Carriage",jammed);
}
// nudger action
int nudge(int times,int speed,bool &buttonRequested,bool &pushDetected) {
  int hits =0;
  int pokes =0;
  bool stopRound =false;
  if(anyButtonPressed()) {
    buttonRequested =true;
    stopRound =true;
  }
  while(pokes < times&&!stopRound) {
    pokes++;
    timer pokeTimer;
    pokeTimer.clear();
    NudgerMotor.spin(forward,speed,percent);
    while(!NudgeBumper.pressing()&&NudgerMotor.position(degrees) < NUDGER_MAX_DEG&&
           !anyButtonPressed()&&motorOk(NudgerMotor,pokeTimer,2)){}
    bool touched = NudgeBumper.pressing();
    if(touched) {
      double pushTo = clampD(NudgerMotor.position(degrees) + NUDGE_EXTRA_DEG,
                             NUDGER_MIN_DEG,NUDGER_MAX_DEG);
      pokeTimer.clear();
      while(NudgerMotor.position(degrees) < pushTo&&motorOk(NudgerMotor,pokeTimer,1)){}
      hits++;
    }
    NudgerMotor.stop(brake);
    if(anyButtonPressed()) {
      buttonRequested = true;
    }
    pokeTimer.clear();
    NudgerMotor.spin(reverse,speed,percent);
    while(NudgerMotor.position(degrees) > NUDGER_MIN_DEG&&motorOk(NudgerMotor,pokeTimer,2)){}
    NudgerMotor.stop(brake);
    timer holdTimer;
    holdTimer.clear();
    while(NudgeBumper.pressing()&&holdTimer.time(seconds) < PUSH_HOLD_SEC){}
    if(NudgeBumper.pressing()) {
      pushDetected =true;
    }
    stopRound = pushDetected||buttonRequested||!touched;
    if(!stopRound&&pokes < times) {
      timer pauseTimer;
      pauseTimer.clear();
      while(pauseTimer.time(msec) < 500&&!anyButtonPressed()){}
      if(anyButtonPressed()) {
        buttonRequested =true;
        stopRound = true;
      }
    }
  }
  return hits;
}
// bed scan
int scanBed(int &closestMm,bool &jammed) {
  int scanDist[SCAN_STEPS];
  for(int i = 0; i < SCAN_STEPS; i++) {
    scanDist[i] = -1;
  }
  showMessage("Scanning","");
  int step =0;
  while(step < SCAN_STEPS&&!jammed) {
    int angle = - SCAN_DEG + step * SCAN_STEP_DEG;
    rotateBase(angle,30,jammed);
    if(!jammed) {
      wait(100,msec);
      if(HeadSensor.isObjectDetected()) {
        scanDist[step] =(int)HeadSensor.objectDistance(mm);
      }
      Brain.Screen.setFillColor(black);
      Brain.Screen.setPenColor(white);
      Brain.Screen.clearScreen();
      Brain.Screen.printAt(4,25,"Scanning");
      Brain.Screen.printAt(4,55,"ang %d",angle);
      if(scanDist[step]==-1) {
        Brain.Screen.printAt(4,85,"mm none");
      } else {
        Brain.Screen.printAt(4,85,"mm %d",scanDist[step]);
      }
      Brain.Screen.render();
    }
    step++;
  }
  int bestIndex = -1;
  if(!jammed) {
    for(int i =0; i < SCAN_STEPS; i++) {
      int d = scanDist[i];
      if(d>=MIN_HEAD_MM&&d<=MAX_HEAD_MM) {
        if(bestIndex==-1||d < scanDist[bestIndex]) {
          bestIndex =i;
        }
      }
    }
  }
  int headAngle = NOT_FOUND;
  closestMm =-1;
  if(bestIndex!=-1) {
    closestMm =scanDist[bestIndex];
    headAngle = -SCAN_DEG + bestIndex * SCAN_STEP_DEG;
  }
  return headAngle;
}
void waitForScanCheck() {
  while(!Brain.buttonCheck.pressing()){}
  while(Brain.buttonCheck.pressing()){}
}
void showScanTestResult(const char *name,int angleDeg,
                        int distanceMm,bool passed) {
  Brain.Screen.setFillColor(black);
  Brain.Screen.setPenColor(white);
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(4,20,false,"%s",name);
  Brain.Screen.printAt(4,45,"ang %d",angleDeg);
  Brain.Screen.printAt(4,70,"mm %d",distanceMm);
  Brain.Screen.printAt(4,95,passed ? "PASS" : "FAIL");
  Brain.Screen.render();
}
bool runScanBedTest(const char * prompt1,const char * prompt2,
                    const char *testName,
                    int expectedAngleDeg,int expectedDistanceMm,
                    bool expectNoObject,bool &jammed) {
  showMessage(prompt1,prompt2);
  waitForScanCheck();
  int closestMm =-1;
  int angleDeg = scanBed(closestMm,jammed);
  if(jammed) {
    return false;
  }
  bool passed;
  if(expectNoObject) {
    passed =angleDeg==NOT_FOUND&&closestMm==-1;
  } else {
    passed = angleDeg!=NOT_FOUND&&
             abs(angleDeg - expectedAngleDeg)<=5&&
             abs(closestMm - expectedDistanceMm)<=10;
  }
  showScanTestResult(testName,angleDeg,closestMm,passed);
  waitForScanCheck();
  return passed;
}
// lane position
int laneX(int lane) {
  return LANE_X0 + lane * LANE_W;
}
// game screen
void drawGame(Car cars[],int playerLane,int playerY,int score,int rounds) {
  Brain.Screen.setFillColor(black);
  Brain.Screen.clearScreen();
  Brain.Screen.setFillColor(color(GRASS_RGB));
  Brain.Screen.setPenColor(color(GRASS_RGB));
  Brain.Screen.drawRectangle(0,0,laneX(1),SCREEN_H);
  Brain.Screen.drawRectangle(laneX(NUM_LANES -1),0,SCREEN_W - laneX(NUM_LANES -1),SCREEN_H);
  Brain.Screen.setPenColor(white);
  for(int lane =2; lane < NUM_LANES -1; lane++) {
    Brain.Screen.drawLine(laneX(lane),0,laneX(lane),SCREEN_H);
  }
  Brain.Screen.setFillColor(red);
  Brain.Screen.setPenColor(red);
  for(int i = 0; i < NUM_CARS; i++) {
    Brain.Screen.drawRectangle(laneX(cars[i].lane) + (LANE_W - CAR_W) / 2,
                               (int)cars[i].y,CAR_W,cars[i].height);
  }
  Brain.Screen.setFillColor(cyan);
  Brain.Screen.setPenColor(cyan);
  Brain.Screen.drawRectangle(laneX(playerLane) + (LANE_W - PLAYER_SIZE) / 2,playerY,
                             PLAYER_SIZE,PLAYER_SIZE);
  Brain.Screen.setFillColor(color(GRASS_RGB));
  Brain.Screen.setPenColor(black);
  Brain.Screen.printAt(laneX(0) + 4,18,"%d",score);
  Brain.Screen.printAt(laneX(NUM_LANES -1) + 4,18,"%d",rounds);
  Brain.Screen.render();
}
// wake game
bool awakeCheck(int rounds) {
  waitForRelease();
  for(int n =3; n>=1; n--) {
    Brain.Screen.setFillColor(black);
    Brain.Screen.setPenColor(white);
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(4,25,"Cross the");
    Brain.Screen.printAt(4,45,"road!");
    Brain.Screen.printAt(75,85,"%d",n);
    Brain.Screen.render();
    wait(1,seconds);
  }
  Car cars[NUM_CARS];
  for(int lane =1; lane<=4; lane++) {
    double dir =(lane % 2==0) ? 1.0 : -1.0;
    double laneSpeed = dir * (0.8 + (rand() % 9) / 10.0);
    int firstY =rand() % (SCREEN_H / 2);
    for(int k = 0; k < 2; k++) {
      int i =(lane -1) * 2 + k;
      cars[i].lane = lane;
      cars[i].height = CAR_H;
      cars[i].speed = laneSpeed;
      cars[i].y = firstY + k * (SCREEN_H / 2 + CAR_H / 2);
    }
  }
  int playerLane = 0;
  int playerY =PLAYER_START_Y;
  int score = 0;
  bool prevLeft =Brain.buttonLeft.pressing();
  bool prevRight = Brain.buttonRight.pressing();
  bool prevCheck =Brain.buttonCheck.pressing();
  timer idleTimer;
  idleTimer.clear();
  bool gameOver =false;
  bool won = false;
  while(!gameOver) {
    bool left =Brain.buttonLeft.pressing();
    bool right =Brain.buttonRight.pressing();
    bool check =Brain.buttonCheck.pressing();
    if(check&&!prevCheck) {
      playerLane++;
      idleTimer.clear();
    }
    if(left&&!prevLeft) {
      playerY =(int)clampD(playerY - PLAYER_STEP,0,SCREEN_H - PLAYER_SIZE);
      idleTimer.clear();
    }
    if(right&&!prevRight) {
      playerY =(int)clampD(playerY + PLAYER_STEP,0,SCREEN_H - PLAYER_SIZE);
      idleTimer.clear();
    }
    prevLeft =left;
    prevRight = right;
    prevCheck =check;
    if(playerLane>=NUM_LANES -1) {
      score++;
      if(score>=rounds) {
        won =true;
        gameOver =true;
      } else {
        playerLane = 0;
        for(int i =0; i < NUM_CARS; i++) {
          cars[i].speed *= SPEEDUP;
        }
      }
    }
    if(!gameOver) {
      for(int i =0; i < NUM_CARS; i++) {
        cars[i].y += cars[i].speed;
        if(cars[i].y > SCREEN_H) {
          cars[i].y =-cars[i].height;
        } else if(cars[i].y < - cars[i].height) {
          cars[i].y = SCREEN_H;
        }
      }
    }
    bool hit =false;
    for(int i =0; i < NUM_CARS; i++) {
      if(cars[i].lane==playerLane&&
          cars[i].y < playerY + PLAYER_SIZE&&
          cars[i].y + cars[i].height > playerY) {
        hit =true;
      }
    }
    if(hit&&!won) {
      gameOver = true;
    }
    if(!gameOver&&idleTimer.time(seconds) > IDLE_LIMIT_SEC) {
      gameOver =true;
    }
    drawGame(cars,playerLane,playerY,score,rounds);
    if(gameOver) {
      wait(500,msec);
    } else {
      wait(FRAME_MS,msec);
    }
  }
  return won;
}
// startup
void startUp() {
  Brain.Screen.render();
  showMessage("Keep still","Calibrate");
  BrainInertial.calibrate();
  while(BrainInertial.isCalibrating()){}
  BrainInertial.setRotation(0,degrees);
  BaseMotor.setPosition(0,degrees);
  ElbowMotor.setPosition(0,degrees);
  CarriageMotor.setPosition(0,degrees);
  NudgerMotor.setPosition(0,degrees);
  BaseMotor.setStopping(hold);
  ElbowMotor.setStopping(hold);
  CarriageMotor.setStopping(hold);
  NudgerMotor.setStopping(brake);
  BaseMotor.setMaxTorque(50,percent);
  ElbowMotor.setMaxTorque(50,percent);
  CarriageMotor.setMaxTorque(50,percent);
  NudgerMotor.setMaxTorque(40,percent);
}
// alarm controls
int setAlarm() {
  int hours = 0;
  int minutes =DEMO_ALARM ? 30 : 1;
  bool confirmed =false;
  waitForRelease();
  while(!confirmed) {
    Brain.Screen.setFillColor(black);
    Brain.Screen.setPenColor(white);
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(4,20,"Set alarm");
    Brain.Screen.printAt(4,50,"%02d:%02d",hours,minutes);
    Brain.Screen.printAt(4,80,"< > chk");
    Brain.Screen.render();
    while(!anyButtonPressed()){}
    if(Brain.buttonLeft.pressing()) {
      hours = (hours + 1) % 24;
    } else if(Brain.buttonRight.pressing()) {
      minutes =(minutes + 1) % 60;
    } else if(Brain.buttonCheck.pressing()) {
      confirmed = true;
    }
    while(anyButtonPressed()){}
  }
  if(DEMO_ALARM) {
    return hours * 60 + minutes;
  }
  return hours * 3600 + minutes * 60;
}
// wait for alarm
void waitForAlarm(int seconds) {
  timer alarmTimer;
  alarmTimer.clear();
  int left = seconds;
  while(left > 0) {
    Brain.Screen.setFillColor(black);
    Brain.Screen.setPenColor(white);
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(4,35,"Alarm in");
    if(DEMO_ALARM) {
      Brain.Screen.printAt(4,65,"%02d:%02d",left / 60,left % 60);
    } else {
      Brain.Screen.printAt(4,65,"%02d:%02d:%02d",left / 3600,(left / 60) % 60,left % 60);
    }
    Brain.Screen.render();
    wait(200,msec);
    left =seconds - (int)(alarmTimer.time(msec) / 1000);
  }
  showMessage("WAKE UP!","");
}
// carriage distance
double reachFor(int distanceMm) {
  double cm =distanceMm / 10.0 - SENSOR_TO_TIP_CM -2;
// clamp helper
  return clampD(cm,CARRIAGE_MIN_CM,CARRIAGE_MAX_CM);
}
// return home
void homeAll(bool &jammed) {
  extendCarriage(0,40,jammed);
  tiltElbow(0,50,jammed);
  rotateBase(0,30,jammed);
}
// jam stop
void stopForJam() {
  bool retractJammed = false;
  NudgerMotor.stop(brake);
  extendCarriage(0,30,retractJammed);
  tiltElbow(0,40,retractJammed);
}
// reach and nudge
void reachHead(int headAngle,int headMm,double &reachCm,bool &jammed) {
  rotateBase(headAngle,30,jammed);
  if(jammed) return;
  reachCm = reachFor(headMm);
  extendCarriage(reachCm,40,jammed);
  if(jammed) return;
  tiltElbow(NUDGE_ANGLE,50,jammed);
}
// push recovery
bool recoverFromPush(int &headAngle,int &headMm,double &reachCm,
                     bool &pushDetected,bool &jammed) {
  showMessage("Pushed!","Backing up");
  pushDetected =false;
  extendCarriage(reachCm -3,30,jammed);
  if(jammed) return true;
  timer letGo;
  letGo.clear();
  while(NudgeBumper.pressing()&&letGo.time(seconds) < 10){}
  if(fabs(baseAngle() - headAngle) > PUSH_ANGLE_TOL_DEG) {
    rotateBase(headAngle,20,jammed);
    if(jammed) return true;
  }
  double elbowDeg = ElbowMotor.position(degrees) / ELBOW_RATIO;
  if(fabs(elbowDeg - NUDGE_ANGLE) > PUSH_ELBOW_TOL_DEG) {
    tiltElbow(NUDGE_ANGLE,40,jammed);
    if(jammed) return true;
  }
  bool seen = HeadSensor.isObjectDetected();
  int nowMm =seen ? (int)HeadSensor.objectDistance(mm) : -1;
  if(!seen||abs(nowMm - headMm) > PUSH_RESCAN_MM) {
    extendCarriage(0,40,jammed);
    tiltElbow(0,50,jammed);
    if(jammed) return true;
    int newMm = 0;
    int newAngle =scanBed(newMm,jammed);
    if(jammed) return true;
    if(newAngle==NOT_FOUND) {
      return false;
    }
    headAngle = newAngle;
    headMm =newMm;
    reachHead(headAngle,headMm,reachCm,jammed);
  } else {
    extendCarriage(reachCm,30,jammed);
  }
  showMessage("WAKE UP!","");
  return true;
}
// main flow
int main() {
  vexcodeInit();
  bool jammed = false;
  bool allPassed = true;
  startUp();
  if(!runScanBedTest("Box +30deg","at 250mm",
                      "Found box",30,250,false,jammed)) {
    allPassed =false;
  }
  if(!jammed&&
      !runScanBedTest("Empty bed","No boxes",
                      "Empty bed",0,0,true,jammed)) {
    allPassed =false;
  }
  if(!jammed&&
      !runScanBedTest("-30 150mm","+35 300mm",
                      "Closest",-30,150,false,jammed)) {
    allPassed =false;
  }
  if(!jammed&&
      !runScanBedTest("Box only","at 50cm",
                      "Far ignore",0,0,true,jammed)) {
    allPassed =false;
  }
  if(jammed) {
    waitForScanCheck();
  } else {
    showMessage(allPassed ? "All PASS" : "Some FAIL","chk: stop");
    waitForScanCheck();
  }
  Brain.programStop();
  return EXIT_SUCCESS;
}