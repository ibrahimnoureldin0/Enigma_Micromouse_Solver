#include "Solver.h"
#include "HardwareAPI.h"
#include <Arduino.h>
#include <stdbool.h>

#define MAZE_WIDTH  16
#define MAZE_HEIGHT 16
#define GOAL_X1 7
#define GOAL_Y1 7
#define GOAL_X2 8
#define GOAL_Y2 8

int mouseX, mouseY;
Heading mouseHeading;
int distance[MAZE_WIDTH][MAZE_HEIGHT];
unsigned char walls[MAZE_HEIGHT][MAZE_WIDTH];

typedef struct { int x; int y; } Cell;
Cell queue[MAZE_WIDTH * MAZE_HEIGHT];
int head = 0, tail = 0;

// طابور بسيط
void push(int x, int y){ queue[tail] = {x,y}; tail = (tail + 1) % (MAZE_WIDTH * MAZE_HEIGHT); }
Cell pop(){ Cell c = queue[head]; head = (head + 1) % (MAZE_WIDTH * MAZE_HEIGHT); return c; }
bool isQueueEmpty(){ return head == tail; }

void setWall(int x, int y, Heading heading);
bool hasWall(int x, int y, Heading heading);
void floodfill();
Heading findBestNeighbor(int x, int y);

void solver_initialize() {
  mouseX = 0;
  mouseY = MAZE_HEIGHT - 1; // (0,15) كبداية
  mouseHeading = NORTH;

  // تفريغ الجدران
  for (int y=0; y<MAZE_HEIGHT; y++)
    for (int x=0; x<MAZE_WIDTH; x++)
      walls[y][x] = 0;

  // جدران الإطار الخارجي (مهم جدًا)
  for (int x=0; x<MAZE_WIDTH; x++){ setWall(x, 0, NORTH); setWall(x, MAZE_HEIGHT-1, SOUTH); }
  for (int y=0; y<MAZE_HEIGHT; y++){ setWall(0, y, WEST); setWall(MAZE_WIDTH-1, y, EAST); }

  floodfill();
}

// تحديث الجدران من الحساسات (نسبيًا لاتجاه الفأرة)
static inline Heading leftOf(Heading h){ return (Heading)((h+3)%4); }
static inline Heading rightOf(Heading h){ return (Heading)((h+1)%4); }

void updateWalls(){
  if (API_wallFront()) setWall(mouseX, mouseY, mouseHeading);
  if (API_wallLeft())  setWall(mouseX, mouseY, leftOf(mouseHeading));
  if (API_wallRight()) setWall(mouseX, mouseY, rightOf(mouseHeading));
}

Action solver_run_one_step() {
  updateWalls();
  floodfill();

  if (distance[mouseX][mouseY] == 0) return IDLE; // وصل الهدف

  Heading targetHeading = findBestNeighbor(mouseX, mouseY);
  if ((int)targetHeading > 4) return IDLE; // لا يوجد جار أفضل (لا يفترض حصوله)

  if (mouseHeading == targetHeading) {
    if (mouseHeading == NORTH) mouseY--;
    else if (mouseHeading == EAST)  mouseX++;
    else if (mouseHeading == SOUTH) mouseY++;
    else if (mouseHeading == WEST)  mouseX--;
    return FORWARD;
  } else {
    int diff = (targetHeading - mouseHeading + 4) % 4;
    if (diff == 1) { // يمين
      mouseHeading = (Heading)((mouseHeading + 1) % 4);
      return RIGHT;
    } else {         // يسار (يشمل 180° كمرتين يسار عبر خطوتين)
      mouseHeading = (Heading)((mouseHeading + 3) % 4);
      return LEFT;
    }
  }
}

void setWall(int x, int y, Heading heading) {
  walls[y][x] |= (1 << heading);
  if (heading == NORTH && y > 0)                 walls[y-1][x] |= (1 << SOUTH);
  if (heading == EAST  && x < MAZE_WIDTH-1)      walls[y][x+1] |= (1 << WEST);
  if (heading == SOUTH && y < MAZE_HEIGHT-1)     walls[y+1][x] |= (1 << NORTH);
  if (heading == WEST  && x > 0)                 walls[y][x-1] |= (1 << EAST);
}

bool hasWall(int x, int y, Heading heading) {
  return (walls[y][x] & (1 << heading));
}

void floodfill() {
  for (int y=0; y<MAZE_HEIGHT; y++)
    for (int x=0; x<MAZE_WIDTH; x++)
      distance[x][y] = 255;

  head = tail = 0;

  distance[GOAL_X1][GOAL_Y1] = 0; push(GOAL_X1, GOAL_Y1);
  distance[GOAL_X2][GOAL_Y1] = 0; push(GOAL_X2, GOAL_Y1);
  distance[GOAL_X1][GOAL_Y2] = 0; push(GOAL_X1, GOAL_Y2);
  distance[GOAL_X2][GOAL_Y2] = 0; push(GOAL_X2, GOAL_Y2);

  while (!isQueueEmpty()){
    Cell c = pop();
    int d = distance[c.x][c.y];

    if (c.y > 0             && !hasWall(c.x,c.y,NORTH) && distance[c.x][c.y-1] == 255) { distance[c.x][c.y-1] = d+1; push(c.x,c.y-1); }
    if (c.x < MAZE_WIDTH-1  && !hasWall(c.x,c.y,EAST)  && distance[c.x+1][c.y] == 255) { distance[c.x+1][c.y] = d+1; push(c.x+1,c.y); }
    if (c.y < MAZE_HEIGHT-1 && !hasWall(c.x,c.y,SOUTH) && distance[c.x][c.y+1] == 255) { distance[c.x][c.y+1] = d+1; push(c.x,c.y+1); }
    if (c.x > 0             && !hasWall(c.x,c.y,WEST)  && distance[c.x-1][c.y] == 255) { distance[c.x-1][c.y] = d+1; push(c.x-1,c.y); }
  }
}

// الإصلاح الهام: فحوص حدود قبل الوصول إلى distance الجيران
Heading findBestNeighbor(int x, int y) {
  int min_dist = distance[x][y];
  Heading best_heading = (Heading)5; // غير صالح

  if (y > 0             && !hasWall(x,y,NORTH) && distance[x][y-1] < min_dist) { min_dist = distance[x][y-1]; best_heading = NORTH; }
  if (x < MAZE_WIDTH-1  && !hasWall(x,y,EAST)  && distance[x+1][y] < min_dist) { min_dist = distance[x+1][y]; best_heading = EAST;  }
  if (y < MAZE_HEIGHT-1 && !hasWall(x,y,SOUTH) && distance[x][y+1] < min_dist) { min_dist = distance[x][y+1]; best_heading = SOUTH; }
  if (x > 0             && !hasWall(x,y,WEST)  && distance[x-1][y] < min_dist) { min_dist = distance[x-1][y]; best_heading = WEST;  }

  return best_heading;
}