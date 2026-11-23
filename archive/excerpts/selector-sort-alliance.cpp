// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: the alliance picker existed only to feed the color sorter,
// and the SORT policy editor, COLOR SORT debug card and the DEVICES rows for
// the optical / post-flip / lift-lidar sensors all describe removed hardware.
// Also from custom/include/selector.h:
//   Alliance alliance();  // fell back to default_alliance until a side was tapped

// ---- from custom/src/selector.cpp: palette ----
static const color DANGER    = color(0xEF4444);
static const color RED_TEAM  = color(0xE0303C);
static const color BLUE_TEAM = color(0x2E6BE6);
static const color YELLOW_PC = color(0xE8C020);  // the game-piece yellow

// ---- from custom/src/selector.cpp: state + alliance API ----
// Both selections start unset, and the getters fall through to the configured
// defaults, which is what makes "nobody touched the screen" safe.
// ============================================================================

enum class Tab { Autons, Devices, System, Debug };

static Tab tab = Tab::Autons;
static bool sort_open = false;   // the color-sort editor, inside the AUTON tab

static bool routine_selected = false;
static Routine selected_routine = Routine::TuneCascade;

static bool alliance_selected = false;
static Alliance selected_alliance = Alliance::Blue;

// Which column of colorsort_policy[] the sort editor edits. Seeded from the
// alliance tap; the editor's own mode chip changes it from there.
static PieceColor edit_mode = PieceColor::Blue;

Routine routine() {
  return routine_selected ? selected_routine : default_routine;
}

Alliance alliance() {
  return alliance_selected ? selected_alliance : default_alliance;
}

bool wasSelected() { return routine_selected; }

static color allianceColor() {
  return alliance() == Alliance::Red ? RED_TEAM : BLUE_TEAM;
}

static void setAlliance(Alliance a) {
  selected_alliance = a;
  alliance_selected = true;
  // Tell the color sorter which pieces to keep, and open the sort editor on
  // the column that actually applies.
  colorsort::setAlliance(a);
  edit_mode = colorsort::expected();
}

// ---- from custom/src/selector.cpp: fillPill ----
// A rounded pill: two circles and a rectangle. Height should be even-ish.
static void fillPill(int x, int y, int w, int h, const color& c) {
  int r = h / 2;
  Brain.Screen.setPenColor(c);
  Brain.Screen.setFillColor(c);
  Brain.Screen.drawCircle(x + r, y + r, r);
  Brain.Screen.drawCircle(x + w - r, y + r, r);
  Brain.Screen.drawRectangle(x + r, y, w - 2 * r, h);
}

// ---- from custom/src/selector.cpp: alliance pill constants ----
static const int TAB_W = 88;              // 4 tabs, x = 0..352
static const int CHIP_X = 398;            // the alliance pill
static const int CHIP_Y = 5;
static const int CHIP_W = 74;
static const int CHIP_H = 24;

// ---- from custom/src/selector.cpp: alliance pill drawing ----
  // The team logo, if there is one, in the dead space between the last tab
  // (x = 352) and the alliance pill (x = 398). Purely decorative -- it is the
  // one thing on this screen that is allowed to be.
  if (logoArt()) {
    logo_art.drawCentered(4 * TAB_W, 2, CHIP_X - 4 * TAB_W, TAB_H - 4);
  }

  // Alliance pill. Tap to flip sides; hollow until somebody has actually
  // picked, so "still on the default" is visible from across the field.
  color ac = allianceColor();
  if (alliance_selected) {
    fillPill(CHIP_X, CHIP_Y, CHIP_W, CHIP_H, ac);
    Brain.Screen.setFont(prop20);
    textCentered(CHIP_X + CHIP_W / 2, 23, TEXT,
                 alliance() == Alliance::Red ? "RED" : "BLUE");
  } else {
    fillPill(CHIP_X, CHIP_Y, CHIP_W, CHIP_H, SURFACE2);
    Brain.Screen.setFont(prop20);
    textCentered(CHIP_X + CHIP_W / 2, 23, ac,
                 alliance() == Alliance::Red ? "RED?" : "BLUE?");
  }
}

// ---- from custom/src/selector.cpp: SORT button geometry ----
static const int SORT_BTN_X = MAP_X;
static const int SORT_BTN_Y = MAP_Y + MAP_SIZE + 6;   // 206
static const int SORT_BTN_W = 70;
static const int SORT_BTN_H = 28;

static void drawAutonsTab() {
  // The grid. Selected cell fills in the alliance color with an accent edge;
  // the rest are flat cards.

// ---- from custom/src/selector.cpp: SORT button + alliance overlay ----
  drawMinimap();

  // SORT opens the flip-policy editor. Beside it, whether the pick on the
  // screen was actually tapped or is just the configured default.
  fillPill(SORT_BTN_X, SORT_BTN_Y, SORT_BTN_W, SORT_BTN_H, SURFACE2);
  Brain.Screen.setFont(prop20);
  textCentered(SORT_BTN_X + SORT_BTN_W / 2, SORT_BTN_Y + 20, TEXT, "SORT");

  Brain.Screen.setFont(mono12);
  if (routine_selected) {
    text(SORT_BTN_X + SORT_BTN_W + 10, SORT_BTN_Y + 13, OK_GREEN, "SELECTED");
    text(SORT_BTN_X + SORT_BTN_W + 10, SORT_BTN_Y + 25, MUTED,
         "tap to change");
  } else {
    text(SORT_BTN_X + SORT_BTN_W + 10, SORT_BTN_Y + 13, WARN, "DEFAULT");
    text(SORT_BTN_X + SORT_BTN_W + 10, SORT_BTN_Y + 25, MUTED,
         "nothing tapped");
  }
}

// Until an alliance is tapped the AUTON page is the alliance chooser: two big
// halves, impossible to miss and impossible to tap the wrong routine before
// answering. The other tabs stay reachable -- checking motor temps does not
// require answering the alliance question first.
static void drawAllianceOverlay() {
  fillRect(6, TAB_H + 6, 231, SCREEN_H - TAB_H - 12, RED_TEAM);
  fillRect(243, TAB_H + 6, 231, SCREEN_H - TAB_H - 12, BLUE_TEAM);
  Brain.Screen.setFont(prop40);
  textCentered(121, 145, TEXT, "RED");
  textCentered(358, 145, TEXT, "BLUE");
  Brain.Screen.setFont(mono15);
  textCentered(default_alliance == Alliance::Red ? 121 : 358, 180, TEXT,
               "(default)");
}

// ---- from custom/src/selector.cpp: color-sort policy editor ----
// AUTON tab -- the color-sort policy editor
//
// One row per pin type, showing which END of that pin the sorter wants
// LEADING. Tapping a row cycles through the values that pin can actually
// take: its two end colors, plus "--" for "leave this type alone".
//
// Writes land straight in colorsort_policy[] and colorsort::desiredLead()
// re-reads it per pin, so a change takes effect on the very next pin with no
// reboot. Nothing here is persisted, though -- config/tuning.cpp is the
// durable copy, so anything worth keeping has to be typed back in there.
//
// The mode chip picks which COLUMN is being edited. It deliberately does not
// touch colorsort::setExpected(): this screen changes the table, never what
// the robot is currently keeping.
// ============================================================================

static const int SORT_HDR_H = 34;                       // mode chip row
static const int SORT_ROWS = COLORSORT_PIN_TYPES;
static const int SORT_ROW_H = (SCREEN_H - TAB_H - SORT_HDR_H) / SORT_ROWS;
static const int SORT_VAL_X = 260;
static const int SORT_VAL_W = 200;
static const int BACK_BTN_X = SCREEN_W - 80;
static const int BACK_BTN_W = 72;

static int sortRowY(int i) { return TAB_H + SORT_HDR_H + i * SORT_ROW_H; }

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

static color pieceColor(PieceColor c) {
  switch (c) {
    case PieceColor::Red:    return RED_TEAM;
    case PieceColor::Blue:   return BLUE_TEAM;
    case PieceColor::Yellow: return YELLOW_PC;
    default:                 return SURFACE2;
  }
}

static void drawSortView() {
  // Mode chip: which column is being edited. Tapping it (anywhere left of
  // BACK) cycles Red -> Blue -> Yellow.
  fillPill(6, TAB_H + 4, 150, 26, pieceColor(edit_mode));
  Brain.Screen.setFont(prop20);
  textCentered(81, TAB_H + 24, edit_mode == PieceColor::Yellow ? BG : TEXT,
               colorsort::name(edit_mode));
  Brain.Screen.setFont(mono12);
  text(166, TAB_H + 22, MUTED, "tap chip to switch column");

  fillPill(BACK_BTN_X, TAB_H + 4, BACK_BTN_W, 26, SURFACE2);
  Brain.Screen.setFont(prop20);
  textCentered(BACK_BTN_X + BACK_BTN_W / 2, TAB_H + 24, TEXT, "BACK");

  for (int i = 0; i < SORT_ROWS; i++) {
    int y = sortRowY(i);
    PieceColor value = policyCell(i);

    fillRect(6, y + 2, SCREEN_W - 12, SORT_ROW_H - 4, SURFACE);
    Brain.Screen.setFont(prop20);
    text(18, y + SORT_ROW_H / 2 + 7, TEXT,
         colorsort::name(colorsort_policy[i].type));

    // The chip is filled in the color it commands, so the whole column reads
    // at a glance. "--" is the do-nothing state and stays flat.
    fillPill(SORT_VAL_X, y + 5, SORT_VAL_W, SORT_ROW_H - 10, pieceColor(value));
    textCentered(SORT_VAL_X + SORT_VAL_W / 2, y + SORT_ROW_H / 2 + 7,
                 value == PieceColor::Yellow ? BG
                 : value == PieceColor::None ? MUTED : TEXT,
                 value == PieceColor::None ? "-- (no flip)"
                                           : colorsort::name(value));
  }
}

// ============================================================================

// ---- from custom/src/selector.cpp: DEVICES motor rows ----
static MotorRow motor_rows[] = {
  {"Drive L1", 14, &left_chassis1},
  {"Drive L2",  4, &left_chassis2},
  {"Drive L3",  8, &left_chassis3},
  {"Drive R1", 18, &right_chassis1},
  {"Drive R2",  6, &right_chassis2},
  {"Drive R3",  7, &right_chassis3},
  {"Cascade L",  5, &left_cascade},
  {"Cascade M",  6, &mid_cascade},
  {"Cascade R",  7, &right_cascade},
  {"Intake",    1, &intake_motor},
};

// ---- from custom/src/selector.cpp: DEVICES sensor rows for removed sensors ----
  {"Lift lidar", 21, [] { return cascade_height_sensor.installed(); },
   [](char* b, int n) {
     snprintf(b, n, "%.0f mm", cascade_height_sensor.objectDistance(mm)); }},
  {"Pin optical", 3, [] { return pin_color.installed(); },
   [](char* b, int n) { snprintf(b, n, "hue %.0f", pin_color.hue()); }},
  {"Post-flip", 21, [] { return post_flip_sensor.installed(); },
   [](char* b, int n) {
     snprintf(b, n, "%.0f mm", post_flip_sensor.objectDistance(mm)); }},
};

// ---- from custom/src/selector.cpp: SYSTEM Side row ----
  snprintf(buf, sizeof(buf), "Auton   %s", autons::name(routine()));
  text(240, TAB_H + 170, TEXT, buf);
  snprintf(buf, sizeof(buf), "Side    %s%s",
           alliance() == Alliance::Red ? "Red" : "Blue",
           alliance_selected ? "" : " (default)");
  text(240, TAB_H + 190, TEXT, buf);
}

// ---- from custom/src/selector.cpp: DEBUG cascade + color-sort cards ----
  // ---- Cascade ----
  fillRect(160, TAB_H + 4, 154, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(170, TAB_H + 18, MUTED, "CASCADE");
  // The height is only real while the sensor can see the lift -- the first few
  // inches of travel. Above that it is the last in-band reading, so it is shown
  // as "--" rather than as a number nothing is measuring.
  if (cascade::sensorValid()) {
    kv(170, TAB_H + 40, "Lift", TEXT, "%.2f", cascade::height());
  } else {
    kv(170, TAB_H + 40, "Lift", MUTED, "%s", "-- (up)");
  }
  // -1 is the sentinel for a timed move (moveFor), which has no height target.
  if (cascade::targetHeight() < 0) {
    kv(170, TAB_H + 60, "Tgt", TEXT, "%s", "TIMED");
  } else {
    kv(170, TAB_H + 60, "Tgt", TEXT, "%.2f", cascade::targetHeight());
  }
  kv(170, TAB_H + 80, "Out", TEXT, "%.1fV", cascade::lastOutput());
  // Whether the lift is inside the sensor's range at all. "SEES" near the floor,
  // "-" everywhere else, and that is correct: the beam loses the lift after a
  // few inches. The test that matters is that it goes SEES every time the lift
  // comes down, because that is what stops a timed descent.
  kv(170, TAB_H + 100, "Sens", cascade::sensorValid() ? OK_GREEN : MUTED, "%s",
     cascade::sensorValid() ? "SEES" : "-");
  kv(170, TAB_H + 120, "Lidr", TEXT, "%.2f", cascade::lidarInches());
  // "BOTTOM" = the lift is on the floor and down commands are refused.
  kv(170, TAB_H + 180, "Btm", cascade::atBottom() ? OK_GREEN : MUTED, "%s",
     cascade::atBottom() ? "BOTTOM" : "-");

  // ---- Color sort ----
  fillRect(320, TAB_H + 4, 154, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(330, TAB_H + 18, MUTED, "COLOR SORT");
  kv(330, TAB_H + 40, "Keep", TEXT, "%s", colorsort::name(colorsort::expected()));
  kv(330, TAB_H + 60, "Sees", TEXT, "%s",
     colorsort::name(colorsort::detectedColor()));
  kv(330, TAB_H + 80, "Hue", TEXT, "%.0f", colorsort::hue());
  // The last pin the sorter managed to IDENTIFY, and the initial of the end
  // that led. Holds its value between pins on purpose -- staying stale while
  // pins are visibly crossing means the reads are coming back Unknown.
  kv(330, TAB_H + 100, "Pin", TEXT, "%s", colorsort::name(colorsort::lastPin()));
  kv(330, TAB_H + 120, "Lead", TEXT, "%c",
     colorsort::name(colorsort::lastLead())[0]);
  kv(330, TAB_H + 140, "Pwr", TEXT, "%.0f%%", colorsort::intakePower());
}

// ---- from custom/src/selector.cpp: touch: alliance pill, overlay, sort editor, SORT button ----
static void handleTap(int tx, int ty) {
  // Tab bar first: always live, whatever the page is showing.
  if (ty < TAB_H) {
    if (tx < 4 * TAB_W) {
      tab = (Tab)(tx / TAB_W);
      sort_open = false;
      return;
    }
    if (touchIn(tx, ty, CHIP_X - 4, 0, CHIP_W + 8, TAB_H)) {
      setAlliance(alliance() == Alliance::Red ? Alliance::Blue : Alliance::Red);
      return;
    }
    return;
  }

  if (tab != Tab::Autons) return;  // the other pages are read-only

  // Alliance overlay: the whole content area is the two buttons.
  if (!alliance_selected) {
    setAlliance(tx < SCREEN_W / 2 ? Alliance::Red : Alliance::Blue);
    return;
  }

  if (sort_open) {
    if (touchIn(tx, ty, BACK_BTN_X, TAB_H, BACK_BTN_W + 8, SORT_HDR_H)) {
      sort_open = false;
      return;
    }
    if (ty < TAB_H + SORT_HDR_H) {
      // Anywhere else on the header row cycles which column is being edited.
      edit_mode = (edit_mode == PieceColor::Red)    ? PieceColor::Blue
                  : (edit_mode == PieceColor::Blue) ? PieceColor::Yellow
                                                    : PieceColor::Red;
      return;
    }
    for (int i = 0; i < SORT_ROWS; i++) {
      if (touchIn(tx, ty, 0, sortRowY(i), SCREEN_W, SORT_ROW_H)) {
        setPolicyCell(i, nextValueFor(colorsort_policy[i].type, policyCell(i)));
        return;
      }
    }
    return;
  }

  if (touchIn(tx, ty, SORT_BTN_X, SORT_BTN_Y - 4, SORT_BTN_W + 8,
              SORT_BTN_H + 8)) {
    sort_open = true;
    return;
  }

  for (int i = 0; i < autons::count; i++) {
