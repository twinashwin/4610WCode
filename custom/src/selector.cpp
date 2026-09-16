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
/*    Sort screen:     reached from the SORT chip in the routine screen's      */
/*                     header, which is why it does NOT cost a grid cell --    */
/*                     the grid is full at 10 and an eleventh would be         */
/*                     unreachable. A 40 px header, then one 50 px row per pin */
/*                     type. Back out with the BACK chip.                      */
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

// Which column of colorsort_policy[] the sort screen edits. Seeded from the
// alliance tap; the sort screen's own header chip changes it from there.
static PieceColor edit_mode = PieceColor::Blue;

static const int SCREEN_W = 480;
static const int SCREEN_H = 240;

static const int HEADER_H = 40;
static const int GRID_COLS = 2;
static const int GRID_ROWS = 5;
static const int CELL_W = SCREEN_W / GRID_COLS;                 // 240
static const int CELL_H = (SCREEN_H - HEADER_H) / GRID_ROWS;    // 40

// The SORT chip in the routine header, and the BACK chip in the sort header.
// Both sit in the same place so the tap that opens the screen and the tap that
// closes it are in the same spot. The routine name is printed from x=80 and the
// longest one ("Tune: Cascade") ends well short of here.
static const int CHIP_X = SCREEN_W - 90;                        // 390
static const int CHIP_W = 90;

// Sort screen: one row per pin type, below the shared 40 px header. Taken from
// the table's own row count so a row added to colorsort_policy[] cannot end up
// off the bottom of the screen unnoticed -- though at five rows of 40 px the
// cells stop fitting mono20, the same limit the routine grid has.
static const int SORT_ROWS = COLORSORT_PIN_TYPES;
static const int SORT_ROW_H = (SCREEN_H - HEADER_H) / SORT_ROWS;  // 50
static const int SORT_VAL_X = 250;   // left edge of a row's value chip
static const int SORT_VAL_W = 210;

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

  // Open the sort screen on the column that actually applies, so the operator
  // is looking at the policy in force rather than at whatever was edited last.
  edit_mode = colorsort::expected();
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

  // Way through to the color-sort policy screen. In the header rather than the
  // grid because the grid holds exactly 10 cells and all 10 are routines.
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);
  Brain.Screen.drawRectangle(CHIP_X, 4, CHIP_W - 4, HEADER_H - 8);
  Brain.Screen.printAt(CHIP_X + 18, 27, false, "SORT");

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

// ============================================================================
// Screen 3 -- color sort policy
//
// One row per pin type, showing which END of that pin the sorter wants LEADING.
// Tapping a row cycles through the values that pin can actually take: its two
// end colors, plus "--" for "leave this type alone". Offering only a pin's own
// ends is what keeps the screen from producing a cell the sorter would have to
// reject as impossible.
//
// Writes land straight in colorsort_policy[] and colorsort::desiredLead()
// re-reads it per pin, so a change takes effect on the very next pin with no
// reboot. Nothing here is persisted, though -- config/tuning.cpp is the durable
// copy, so anything worth keeping has to be typed back in there.
//
// The mode chip picks which COLUMN is being edited. It deliberately does not
// touch colorsort::setExpected(): this screen changes the table, never what the
// robot is currently keeping.
// ============================================================================

static int sortRowY(int i) { return HEADER_H + i * SORT_ROW_H; }

// Read/write one cell of colorsort_policy[] through the column the screen is
// editing, so the row drawing and the row tapping cannot disagree about which
// column that is.
static PieceColor policyCell(int row) {
  switch (edit_mode) {
    case PieceColor::Red:  return colorsort_policy[row].red_alliance;
    case PieceColor::Blue: return colorsort_policy[row].blue_alliance;
    default:               return colorsort_policy[row].neutral;
  }
}

static void setPolicyCell(int row, PieceColor value) {
  switch (edit_mode) {
    case PieceColor::Red:  colorsort_policy[row].red_alliance = value; break;
    case PieceColor::Blue: colorsort_policy[row].blue_alliance = value; break;
    default:               colorsort_policy[row].neutral = value; break;
  }
}

/*
 * nextValueFor
 * The next setting for this pin type, cycling None -> first end -> second end.
 *
 * Only ends this pin actually has are offered, so Yellow-Yellow cycles between
 * None and Yellow and every other type has three states. Deriving the choices
 * from colorsort::pinHasEnd() rather than listing them here means the screen
 * and the sorter cannot end up disagreeing about what a pin is made of.
 */
static PieceColor nextValueFor(PinType type, PieceColor current) {
  static const PieceColor order[] = {PieceColor::None, PieceColor::Red,
                                     PieceColor::Yellow, PieceColor::Blue};
  const int n = 4;

  int at = 0;
  for (int i = 0; i < n; i++) {
    if (order[i] == current) {
      at = i;
      break;
    }
  }

  // Walk forward to the next legal value. Bounded by n, so a cell holding
  // something this pin cannot be still lands somewhere sane.
  for (int step = 1; step <= n; step++) {
    PieceColor candidate = order[(at + step) % n];
    if (candidate == PieceColor::None ||
        colorsort::pinHasEnd(type, candidate)) {
      return candidate;
    }
  }
  return PieceColor::None;
}

static void drawSortScreen() {
  Brain.Screen.clearScreen(black);

  // Header: which column is being edited, and the way out.
  Brain.Screen.setFillColor(edit_mode == PieceColor::Red     ? red
                            : edit_mode == PieceColor::Blue  ? blue
                                                             : yellow);
  Brain.Screen.setPenColor(edit_mode == PieceColor::Red     ? red
                           : edit_mode == PieceColor::Blue  ? blue
                                                            : yellow);
  Brain.Screen.drawRectangle(0, 0, SCREEN_W, HEADER_H);

  Brain.Screen.setPenColor(white);
  Brain.Screen.setFont(mono20);
  Brain.Screen.printAt(8, 27, false, "Keep %s: want leading",
                       colorsort::name(edit_mode));

  Brain.Screen.setFillColor(black);
  Brain.Screen.drawRectangle(CHIP_X, 4, CHIP_W - 4, HEADER_H - 8);
  Brain.Screen.setPenColor(white);
  Brain.Screen.printAt(CHIP_X + 18, 27, false, "BACK");

  for (int i = 0; i < SORT_ROWS; i++) {
    int y = sortRowY(i);
    PieceColor value = policyCell(i);

    Brain.Screen.setPenColor(white);
    Brain.Screen.setFillColor(black);
    Brain.Screen.printAt(8, y + SORT_ROW_H / 2 + 7, false, "%s",
                         colorsort::name(colorsort_policy[i].type));

    // The chip is filled in the color it commands, so the whole column reads at
    // a glance. "--" is the do-nothing state and stays unfilled.
    Brain.Screen.setFillColor(value == PieceColor::Red      ? red
                              : value == PieceColor::Yellow ? yellow
                              : value == PieceColor::Blue   ? blue
                                                            : black);
    Brain.Screen.setPenColor(white);
    Brain.Screen.drawRectangle(SORT_VAL_X, y + 5, SORT_VAL_W, SORT_ROW_H - 10);
    Brain.Screen.setPenColor(value == PieceColor::Yellow ? black : white);
    Brain.Screen.printAt(SORT_VAL_X + 12, y + SORT_ROW_H / 2 + 7, false, "%s",
                         value == PieceColor::None ? "-- (no flip)"
                                                   : colorsort::name(value));
  }
}

// Runs until BACK is tapped.
static void pickSortPolicy() {
  drawSortScreen();

  while (true) {
    if (Brain.Screen.pressing()) {
      if (touchedIn(CHIP_X, 0, CHIP_W, HEADER_H)) {
        waitForRelease();
        return;
      }

      // Anywhere else in the header cycles which column is being edited.
      if (touchedIn(0, 0, CHIP_X, HEADER_H)) {
        edit_mode = (edit_mode == PieceColor::Red)    ? PieceColor::Blue
                    : (edit_mode == PieceColor::Blue) ? PieceColor::Yellow
                                                      : PieceColor::Red;
        drawSortScreen();
      } else {
        for (int i = 0; i < SORT_ROWS; i++) {
          if (touchedIn(0, sortRowY(i), SCREEN_W, SORT_ROW_H)) {
            setPolicyCell(i, nextValueFor(colorsort_policy[i].type,
                                          policyCell(i)));
            drawSortScreen();  // redraw only on a change, so it does not flicker
            break;
          }
        }
      }
      waitForRelease();
    }
    wait(20, msec);
  }
}

// Runs forever: the operator can keep changing their mind until the match
// starts.
static void pickRoutine() {
  drawRoutineScreen();

  while (true) {
    if (Brain.Screen.pressing()) {
      if (touchedIn(CHIP_X, 0, CHIP_W, HEADER_H)) {
        waitForRelease();
        pickSortPolicy();   // blocks until BACK
        drawRoutineScreen();
        continue;
      }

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
