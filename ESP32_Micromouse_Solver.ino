#include <Arduino.h>
#include "HardwareAPI.h"
#include "Solver.h"

void setup() {
  Serial.begin(115200);
  delay(200);
  API_initializeHardware();
  delay(200);
  solver_initialize();
  Serial.println(F("Micromouse started."));
}

void loop() {
  Action a = solver_run_one_step(); 
  switch (a) {
    case FORWARD:
      API_moveForward();

      if (API_wallFront()) { 
        API_alignFront(150); 
      }
      break;
    case RIGHT:
      API_turnRight();
      break;
    case LEFT:
      API_turnLeft();
      break;
    case IDLE:
    default:
      API_halt();
      while (true) { delay(1000); }
  }
  delay(10);
}