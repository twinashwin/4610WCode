/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  selector.cpp                                                              */
/*                                                                            */
/*  The pre-match brain touchscreen. See selector.h for the flow and for why   */
/*  none of it blocks.                                                        */
/*                                                                            */
/*  SCREEN GEOMETRY  the V5 brain screen is 480 x 240.                        */
/*    Alliance screen: two 240 x 240 halves.                                  */
/*    Routine screen:  a 40 px header, then a 2-column x 5-row grid of         */
/*                     240 x 40 cells -- 10 cells, which is room for 10        */
/*                     routines. Add an eleventh and it will not be reachable, */
/*                     so grow the grid if that happens (see GRID_ROWS). The   */
/*                     rows have to fit in the 200 px below the header, so     */
/*                     past this point the cells get too short for mono20.     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "selector.h"
#include "autons.h"
#include "subsystems/colorsort.h"

namespace selector {

// ============================================================================
// Screen layout
// ============================================================================

static bool routine_selected = false;
static Routine selected_routine = Routine::TuneCascade;

static bool alliance_selected = false;
static Alliance selected_alliance = Alliance::Blue;

static const int SCREEN_W = 480;
static const int SCREEN_H = 240;

static const int HEADER_H = 40;
static const int GRID_COLS = 2;
static const int GRID_ROWS = 5;
static const int CELL_W = SCREEN_W / GRID_COLS;                 // 240
static const int CELL_H = (SCREEN_H - HEADER_H) / GRID_ROWS;    // 40

// ============================================================================
// State
//
// Both selections start unset, and the getters fall through to the configured
// defaults, which is what makes "nobody touched the screen" safe.
// ============================================================================

Routine routine() {
  return routine_selected ? selected_routine : default_routine;
}

Alliance alliance() {
  return alliance_selected ? selected_alliance : default_alliance;
}

bool wasSelected() { return routine_selected; }

// ============================================================================
// Touch helpers
// ============================================================================

// Block until the operator lifts their finger. Every tap is handled on release
// so that resting a finger on the screen does not fire the same cell over and
// over.
static void waitForRelease() {
  while (Brain.Screen.pressing()) {
    wait(20, msec);
  }
}

// True if the current touch is inside this rectangle.
static bool touchedIn(int x, int y, int w, int h) {
  int tx = Brain.Screen.xPosition();
  int ty = Brain.Screen.yPosition();
  return tx >= x && tx < x + w && ty >= y && ty < y + h;
}

// ============================================================================
// Screen 1 -- alliance
// ============================================================================

static void drawAllianceScreen() {
  Brain.Screen.clearScreen(black);

  Brain.Screen.setFillColor(red);
  Brain.Screen.setPenColor(red);
  Brain.Screen.drawRectangle(0, 0, 240, SCREEN_H);

  Brain.Screen.setFillColor(blue);
  Brain.Screen.setPenColor(blue);
  Brain.Screen.drawRectangle(240, 0, 240, SCREEN_H);

  Brain.Screen.setPenColor(white);
  Brain.Screen.setFont(mono40);
  Brain.Screen.printAt(70, 130, "RED");
  Brain.Screen.printAt(300, 130, "BLUE");

  // Show which side is in effect if nobody taps.
  Brain.Screen.setFont(mono20);
  Brain.Screen.printAt(default_alliance == Alliance::Red ? 60 : 295, 180,
                       "(default)");
}

// Runs until a side is tapped.
static void pickAlliance() {
  drawAllianceScreen();

  while (!alliance_selected) {
    if (Brain.Screen.pressing()) {
      if (touchedIn(0, 0, 240, SCREEN_H)) {
        selected_alliance = Alliance::Red;
        alliance_selected = true;
      } else if (touchedIn(240, 0, 240, SCREEN_H)) {
        selected_alliance = Alliance::Blue;
        alliance_selected = true;
      }
      waitForRelease();
    }
    wait(20, msec);
  }

  // Tell the color sorter which pieces to keep.
  colorsort::setAlliance(selected_alliance);
}

// ============================================================================
// Screen 2 -- routine
// ============================================================================

// Top-left corner of the grid cell for routine index i.
static int cellX(int i) { return (i % GRID_COLS) * CELL_W; }
static int cellY(int i) { return HEADER_H + (i / GRID_COLS) * CELL_H; }

static void drawRoutineScreen() {
  Brain.Screen.clearScreen(black);

  // Header: alliance on the left, current pick on the right, so a glance tells
  // you both what will run and whether anyone actually chose it.
  Brain.Screen.setFillColor(alliance() == Alliance::Red ? red : blue);
  Brain.Screen.setPenColor(alliance() == Alliance::Red ? red : blue);
  Brain.Screen.drawRectangle(0, 0, SCREEN_W, HEADER_H);
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFont(mono20);
  // The explicit `false` is the bOpaque argument: printAt has an overload
  // taking it, and without it a call whose first format argument is itself a
  // string is ambiguous. false = draw the text straight over what is already
  // on the screen, which is what we want on top of these colored panels.
  Brain.Screen.printAt(8, 27, false, "%s",
                       alliance() == Alliance::Red ? "RED" : "BLUE");
  Brain.Screen.printAt(80, 27, false, "%s%s", autons::name(routine()),
                       routine_selected ? "" : " (default)");

  // One cell per routine. The selected one is filled; the rest are outlined.
  for (int i = 0; i < autons::count; i++) {
    bool is_current = (autons::table[i].id == routine());
    int x = cellX(i);
    int y = cellY(i);

    Brain.Screen.setPenColor(white);
    Brain.Screen.setFillColor(is_current ? green : black);
    Brain.Screen.drawRectangle(x + 2, y + 2, CELL_W - 4, CELL_H - 4);

    Brain.Screen.setPenColor(white);
    Brain.Screen.setFont(mono20);
    Brain.Screen.printAt(x + 12, y + CELL_H / 2 + 7, false, "%s",
                         autons::table[i].name);
  }
}

// Runs forever: the operator can keep changing their mind until the match
// starts.
static void pickRoutine() {
  drawRoutineScreen();

  while (true) {
    if (Brain.Screen.pressing()) {
      for (int i = 0; i < autons::count; i++) {
        if (touchedIn(cellX(i), cellY(i), CELL_W, CELL_H)) {
          selected_routine = autons::table[i].id;
          routine_selected = true;
          drawRoutineScreen();  // redraw only on a change, so it does not flicker
          break;
        }
      }
      waitForRelease();
    }
    wait(20, msec);
  }
}

// ============================================================================
// Entry point
// ============================================================================

static void selectorTask() {
  pickAlliance();
  pickRoutine();
}

void start() {
  // In debug mode the brain belongs to the telemetry screen instead, and the
  // configured defaults are used for the auton.
  if (debug) return;

  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread selector_thread = thread(selectorTask);
}

}  // namespace selector
