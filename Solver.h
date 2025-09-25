#ifndef SOLVER_H
#define SOLVER_H

typedef enum {
  NORTH=0,
  EAST=1,
  SOUTH=2,
   WEST=3 } Heading;
typedef enum { LEFT, FORWARD, RIGHT, IDLE } Action;

void solver_initialize();
Action solver_run_one_step();

#endif