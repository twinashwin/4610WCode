/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  selector.cpp                                                              */
/*                                                                            */
/*  The brain touchscreen UI. See selector.h for the public API and for why    */
/*  none of it blocks.                                                        */
/*                                                                            */
/*  STRUCTURE  one thread owns the whole 480 x 240 screen and redraws it       */
/*  ~25 times a second into the back buffer (Brain.Screen.render() flips it,  */
/*  which is what keeps it from flickering). A tab bar across the top picks   */
/*  one of four pages:                                                        */
/*                                                                            */
/*    AUTON    routine grid on the left, a minimap of the selected routine's  */
/*             path on the right. Until an alliance is tapped this page       */
/*             shows the big RED / BLUE chooser instead; after that the pill  */
/*             at the right of the tab bar flips sides.                       */
/*    DEVICES  every motor with its port and a live temperature bar, and      */
/*             every sensor with its port, plugged-in status and a live       */
/*             reading. This is the pre-match "is everything plugged in".     */
/*    SYSTEM   brain battery (percent, volts, amps, temp), controller battery */
/*             and link, uptime, VEXos, SD card, and field-control state.     */
/*    DEBUG    the live telemetry that used to need debug = true: pose + MCL, */
/*             the cascade, the claw, and the toggle macro. Now it is one tap */
/*             away at any time, including during a match.                    */
/*                                                                            */
/*  The `debug` flag in config/tuning.cpp no longer chooses what is on the    */
/*  screen -- it still gates the console logs and the debug-only routines,    */
/*  but the screen itself is always this UI and the DEBUG tab replaces the    */
/*  old dedicated debug screen.                                               */
/*                                                                            */
/*  TOUCH  every tap fires on RELEASE, using the last touched point, so       */
/*  resting a finger on the screen does not repeat-fire and a drag off a      */
/*  button acts where the finger ended up, like every other touchscreen.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "selector.h"
#include "autons.h"
#include "motor-control.h"
#include "motion/mcl.h"
#include "sdcard.h"
#include "sdimage.h"
#include "macros.h"
#include "subsystems/cascade.h"
#include "subsystems/claw.h"
#include <math.h>
#include <stdarg.h>

namespace selector {

// ============================================================================
// Palette
//
// One dark theme, defined once. Everything on the screen takes its colors from
// here so the four tabs read as one UI instead of four programs.
// ============================================================================

static const color BG        = color(0x0E1116);  // page background
static const color SURFACE   = color(0x1A2029);  // cards
static const color SURFACE2  = color(0x242D38);  // raised / pressed surfaces
static const color OUTLINE   = color(0x3A4552);  // hairlines
static const color TEXT      = color(0xE9EEF3);  // primary text
static const color MUTED     = color(0x8C97A3);  // labels, secondary text
static const color ACCENT    = color(0x38BDF8);  // selection / route lines
static const color OK_GREEN  = color(0x2BC46B);
static const color WARN      = color(0xF5A623);
static const color DANGER    = color(0xEF4444);
static const color RED_TEAM  = color(0xE0303C);
static const color BLUE_TEAM = color(0x2E6BE6);
static const color YELLOW_PC = color(0xE8C020);  // the game-piece yellow

static const int SCREEN_W = 480;
static const int SCREEN_H = 240;
static const int TAB_H    = 34;   // everything below this belongs to the page

// ============================================================================
// State
//
// Both selections start unset, and the getters fall through to the configured
// defaults, which is what makes "nobody touched the screen" safe.
// ============================================================================

enum class Tab { Autons, Devices, System, Debug };

static Tab tab = Tab::Autons;

static bool routine_selected = false;
static Routine selected_routine = Routine::Skills;

static bool alliance_selected = false;
static Alliance selected_alliance = Alliance::Blue;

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
}

// ============================================================================
// Route previews
//
// Waypoint lists for the minimap, in FIELD INCHES (the same frame the
// routines drive in: +Y far side, +X right, origin at field center). They are
// sketches of each routine's path -- enough to tell at a glance that the right
// auton is selected and which side of the field it wants.
//
// Each list comes from stepping the routine's motion calls through ideal
// kinematics: straight drives and point moves end on their targets, swings
// pivot on the held wheel, wall resets change nothing, and a move into a wall
// stops where the robot's front (4.25 in) or back (10.25 in) meets it. So a
// point move aimed past a wall -- moveToPoint(-70, ...) into the loader --
// draws where the robot actually stops, not the number in the call. When a
// routine changes shape, update its list here.
//
// An empty list draws as "no drive path" (a routine with no preview); a single point
// draws as just the start dot. The ten match routines have none yet -- they are
// empty slots (2026-11-16); the old routines' lists went to the archive with
// them. Add a routine's list here as it is written.
// ============================================================================

struct RoutePt { int8_t x, y; };

static const RoutePt kTracking[]  = {{0, 48}};
static const RoutePt kTuneDrive[] = {{0, 0}, {0, 48}};
static const RoutePt kTuneTurn[]  = {{24, -24}, {48, -48}};

struct RoutePreview { Routine id; const RoutePt* pts; int n; };

static const RoutePreview previews[] = {
  {Routine::TrackingTest,  kTracking,      1},
  {Routine::TuneDrive,     kTuneDrive,     2},
  {Routine::TuneTurn,      kTuneTurn,      2},
};

static const RoutePreview* previewFor(Routine id) {
  for (unsigned i = 0; i < sizeof(previews) / sizeof(previews[0]); i++) {
    if (previews[i].id == id) return &previews[i];
  }
  return nullptr;
}

// ============================================================================
// Drawing helpers
// ============================================================================

static void fillRect(int x, int y, int w, int h, const color& c) {
  Brain.Screen.setPenColor(c);
  Brain.Screen.setFillColor(c);
  Brain.Screen.drawRectangle(x, y, w, h);
}

static void outlineRect(int x, int y, int w, int h, const color& c) {
  Brain.Screen.setPenColor(c);
  Brain.Screen.setFillColor(transparent);
  Brain.Screen.drawRectangle(x, y, w, h);
}

// A rounded pill: two circles and a rectangle. Height should be even-ish.
static void fillPill(int x, int y, int w, int h, const color& c) {
  int r = h / 2;
  Brain.Screen.setPenColor(c);
  Brain.Screen.setFillColor(c);
  Brain.Screen.drawCircle(x + r, y + r, r);
  Brain.Screen.drawCircle(x + w - r, y + r, r);
  Brain.Screen.drawRectangle(x + r, y, w - 2 * r, h);
}

static void text(int x, int baseline, const color& c, const char* s) {
  Brain.Screen.setPenColor(c);
  Brain.Screen.printAt(x, baseline, false, "%s", s);
}

static void textCentered(int cx, int baseline, const color& c, const char* s) {
  int w = Brain.Screen.getStringWidth(s);
  text(cx - w / 2, baseline, c, s);
}

// A horizontal meter. `frac` 0..1, already clamped by the caller's scale.
static void bar(int x, int y, int w, int h, double frac, const color& fill) {
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  fillRect(x, y, w, h, SURFACE2);
  if (frac > 0) fillRect(x, y, (int)(w * frac), h, fill);
}

// Green below 45 C, amber to 55, red past it -- 55 C is where V5 motors start
// throttling themselves, so red here means the motor is already losing power.
static color tempColor(double c) {
  if (c >= 55) return DANGER;
  if (c >= 45) return WARN;
  return OK_GREEN;
}

// ============================================================================
// Artwork from the SD card
//
// Two optional pictures, each loaded ONCE on the first frame that wants it and
// blitted from RAM afterwards -- see sdimage.h for why re-reading the file per
// frame is not an option at 25 fps.
//
// The `tried` flags are the important part. Without them a card with no
// FIELD.BMP on it means a failed file lookup on every single frame, which is a
// missing picture turned into a UI that will not respond to touch.
//
// SIZES ARE CHECKED, not assumed. sdimage draws at the image's own size with
// no clipping, so a 640 px "minimap" would paint over the routine grid, the
// tab bar and everything else. Art that is the wrong size is treated exactly
// like art that is not there.
// ============================================================================

static const int MAP_ART_W = 160;   // must match MAP_SIZE below
static const int MAP_ART_H = 160;
static const int LOGO_MAX_W = 42;   // fits the gap right of the tabs
static const int LOGO_MAX_H = 30;

static sdimage::Image map_art;
static bool map_art_tried = false;
// COPIED, not pointed at: Image::lastError() returns a single static buffer
// shared by every Image, so holding the pointer would leave this reporting
// whatever the logo's load said instead.
static char map_art_why[48] = "not loaded";

static sdimage::Image logo_art;
static bool logo_art_tried = false;

// True if there is usable minimap art. Loads it on the first call.
static bool fieldArt() {
  if (!sd_images) return false;
  if (!map_art_tried) {
    map_art_tried = true;
    if (!map_art.load("FIELD.BMP")) {
      snprintf(map_art_why, sizeof(map_art_why), "%s",
               sdimage::Image::lastError());
    } else if (map_art.width() != MAP_ART_W || map_art.height() != MAP_ART_H) {
      snprintf(map_art_why, sizeof(map_art_why), "wrong size (need %dx%d)",
               MAP_ART_W, MAP_ART_H);
      map_art.unload();
    } else {
      map_art_why[0] = 0;
    }
  }
  return map_art.valid();
}

static bool logoArt() {
  if (!sd_images) return false;
  if (!logo_art_tried) {
    logo_art_tried = true;
    if (logo_art.load("LOGO24.BMP") &&
        (logo_art.width() > LOGO_MAX_W || logo_art.height() > LOGO_MAX_H)) {
      logo_art.unload();
    }
  }
  return logo_art.valid();
}

// What the SYSTEM tab says about the minimap art. "" when it loaded.
static const char* fieldArtError() {
  if (!sd_images) return "sd_images off";
  fieldArt();
  return map_art_why;
}

// ============================================================================
// Tab bar
// ============================================================================

static const int TAB_W = 88;              // 4 tabs, x = 0..352
static const int CHIP_X = 398;            // the alliance pill
static const int CHIP_Y = 5;
static const int CHIP_W = 74;
static const int CHIP_H = 24;

static const char* tab_names[] = {"AUTON", "DEVICES", "SYSTEM", "DEBUG"};

static void drawTabBar() {
  fillRect(0, 0, SCREEN_W, TAB_H, SURFACE);
  Brain.Screen.setPenColor(OUTLINE);
  Brain.Screen.drawLine(0, TAB_H, SCREEN_W, TAB_H);

  Brain.Screen.setFont(prop20);
  for (int i = 0; i < 4; i++) {
    bool active = ((int)tab == i);
    if (active) fillRect(i * TAB_W + 6, TAB_H - 4, TAB_W - 12, 4, ACCENT);
    textCentered(i * TAB_W + TAB_W / 2, 23, active ? TEXT : MUTED,
                 tab_names[i]);
  }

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

// ============================================================================
// AUTON tab -- the minimap
// ============================================================================

static const int MAP_X = 306;
static const int MAP_Y = 40;
static const int MAP_SIZE = 160;   // px for the 144 in field

// FIELD.BMP is blitted at its own size with no scaling, so the art dimensions
// and the map dimensions are the same number in two places. Make the compiler
// hold them together rather than a comment.
static_assert(MAP_SIZE == MAP_ART_W && MAP_SIZE == MAP_ART_H,
              "FIELD.BMP size constants must match MAP_SIZE");

static int mapX(double fx) { return MAP_X + (int)((fx + 72.0) * MAP_SIZE / 144.0); }
static int mapY(double fy) { return MAP_Y + (int)((72.0 - fy) * MAP_SIZE / 144.0); }

static void drawMinimap() {
  // The mat: a picture of the actual field if the card has one, otherwise the
  // flat card and tile grid this drew before there was a card. A real field
  // image makes "is this the right side" answerable at a glance in a way six
  // grey lines never quite manage.
  if (fieldArt()) {
    map_art.draw(MAP_X, MAP_Y);
  } else {
    fillRect(MAP_X, MAP_Y, MAP_SIZE, MAP_SIZE, SURFACE);
    Brain.Screen.setPenColor(color(0x222A34));
    for (int i = 1; i < 6; i++) {
      int p = MAP_X + i * MAP_SIZE / 6;
      Brain.Screen.drawLine(p, MAP_Y, p, MAP_Y + MAP_SIZE);
      int q = MAP_Y + i * MAP_SIZE / 6;
      Brain.Screen.drawLine(MAP_X, q, MAP_X + MAP_SIZE, q);
    }
  }
  outlineRect(MAP_X, MAP_Y, MAP_SIZE, MAP_SIZE, OUTLINE);

  const RoutePreview* rp = previewFor(routine());
  if (!rp || rp->n == 0) {
    Brain.Screen.setFont(mono15);
    textCentered(MAP_X + MAP_SIZE / 2, MAP_Y + MAP_SIZE / 2, MUTED,
                 "no drive path");
    return;
  }

  // The route, 2 px thick in the accent color, oldest segment to newest.
  Brain.Screen.setPenWidth(2);
  Brain.Screen.setPenColor(ACCENT);
  for (int i = 0; i + 1 < rp->n; i++) {
    Brain.Screen.drawLine(mapX(rp->pts[i].x), mapY(rp->pts[i].y),
                          mapX(rp->pts[i + 1].x), mapY(rp->pts[i + 1].y));
  }
  Brain.Screen.setPenWidth(1);

  // Start = filled green dot, end = hollow white ring.
  int sx = mapX(rp->pts[0].x), sy = mapY(rp->pts[0].y);
  Brain.Screen.setPenColor(OK_GREEN);
  Brain.Screen.setFillColor(OK_GREEN);
  Brain.Screen.drawCircle(sx, sy, 4);
  if (rp->n > 1) {
    int ex = mapX(rp->pts[rp->n - 1].x), ey = mapY(rp->pts[rp->n - 1].y);
    Brain.Screen.setPenColor(TEXT);
    Brain.Screen.setFillColor(BG);
    Brain.Screen.drawCircle(ex, ey, 4);
  }
}

// ============================================================================
// AUTON tab -- routine grid, alliance overlay
// ============================================================================

static const int GRID_COLS = 2;
static const int GRID_ROWS = 5;
static const int CELL_W = 149;                       // 2 cols end at x = 298
static const int CELL_H = (SCREEN_H - TAB_H - 6) / GRID_ROWS;  // 40

static int cellX(int i) { return (i % GRID_COLS) * CELL_W; }
static int cellY(int i) { return TAB_H + 4 + (i / GRID_COLS) * CELL_H; }

static const int STATUS_X = MAP_X;
static const int STATUS_Y = MAP_Y + MAP_SIZE + 6;   // 206

static void drawAutonsTab() {
  // The grid. The selected cell is raised with an edge in the alliance color;
  // the rest are flat cards.
  Brain.Screen.setFont(prop20);
  for (int i = 0; i < autons::count; i++) {
    bool sel = (autons::table[i].id == routine());
    int x = cellX(i), y = cellY(i);
    fillRect(x + 3, y + 2, CELL_W - 6, CELL_H - 5, sel ? SURFACE2 : SURFACE);
    if (sel) {
      fillRect(x + 3, y + 2, 4, CELL_H - 5, allianceColor());
      outlineRect(x + 3, y + 2, CELL_W - 6, CELL_H - 5, allianceColor());
    }
    text(x + 14, y + CELL_H / 2 + 7, sel ? TEXT : MUTED,
         autons::table[i].name);
  }

  drawMinimap();

  // Under the minimap: whether the pick on the screen was actually tapped or
  // is just the configured default.
  Brain.Screen.setFont(mono12);
  if (routine_selected) {
    text(STATUS_X, STATUS_Y + 13, OK_GREEN, "SELECTED");
    text(STATUS_X, STATUS_Y + 25, MUTED, "tap to change");
  } else {
    text(STATUS_X, STATUS_Y + 13, WARN, "DEFAULT");
    text(STATUS_X, STATUS_Y + 25, MUTED, "nothing tapped");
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

// ============================================================================
// DEVICES tab
//
// The port map from config/devices.cpp, live. If a port there changes, change
// it here too -- the tables below are what the screen prints.
// ============================================================================

struct MotorRow { const char* label; int port; motor* m; };
static MotorRow motor_rows[] = {
  {"Drive L1",  2, &left_chassis1},
  {"Drive L2",  3, &left_chassis2},
  {"Drive R1",  9, &right_chassis1},
  {"Drive R2", 10, &right_chassis2},
  {"Cascade L", 18, &left_cascade},
  {"Cascade M", 13, &mid_cascade},
  {"Cascade R", 20, &right_cascade},
  {"Cascade H", 12, &half_cascade},
  {"Claw",  8, &claw_motor},
};
static const int MOTOR_ROWS = sizeof(motor_rows) / sizeof(motor_rows[0]);

// Sensors are all different classes, so each row carries little lambdas
// instead of a device pointer.
struct SensorRow {
  const char* label;
  int port;                      // 0 = a three-wire port
  bool (*ok)();
  void (*value)(char* buf, int len);
};

static SensorRow sensor_rows[] = {
  {"IMU", 1, [] { return inertial_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f deg", getInertialHeading()); }},
  {"Rot horiz", 16, [] { return horizontal_tracker.installed(); },
   [](char* b, int n) {
     snprintf(b, n, "%.0f deg", horizontal_tracker.position(degrees)); }},
  {"Rot vert", 17, [] { return vertical_tracker.installed(); },
   [](char* b, int n) {
     snprintf(b, n, "%.0f deg", vertical_tracker.position(degrees)); }},
  {"Claw lidar", 4, [] { return claw_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f mm", claw_sensor.objectDistance(mm)); }},

  {"Dist front", 6, [] { return front_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f mm", front_sensor.objectDistance(mm)); }},
  {"Dist left", 14, [] { return left_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f mm", left_sensor.objectDistance(mm)); }},
  {"Dist right", 7, [] { return right_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f mm", right_sensor.objectDistance(mm)); }},
  {"Dist back", 15, [] { return back_sensor.installed(); },
   [](char* b, int n) { snprintf(b, n, "%.0f mm", back_sensor.objectDistance(mm)); }},
  {"Toggle 1", 11, [] { return toggle_sensor1.installed(); },
   [](char* b, int n) { snprintf(b, n, "hue %.0f", toggle_sensor1.hue()); }},
  {"Toggle 2", 19, [] { return toggle_sensor2.installed(); },
   [](char* b, int n) { snprintf(b, n, "hue %.0f", toggle_sensor2.hue()); }},
};
static const int SENSOR_ROWS = sizeof(sensor_rows) / sizeof(sensor_rows[0]);

static void drawDevicesTab() {
  char buf[24];

  // ---- Motors, left column: temp is the number that matters pre-match ----
  fillRect(6, TAB_H + 4, 244, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(16, TAB_H + 18, MUTED, "MOTORS");
  text(190, TAB_H + 18, MUTED, "TEMP");

  Brain.Screen.setFont(mono15);
  for (int i = 0; i < MOTOR_ROWS; i++) {
    int y = TAB_H + 34 + i * 16;  // 11 rows have to fit above the card's bottom
    snprintf(buf, sizeof(buf), "%-9s %2d", motor_rows[i].label,
             motor_rows[i].port);
    text(16, y, TEXT, buf);

    if (!motor_rows[i].m->installed()) {
      text(146, y, DANGER, "UNPLUGGED");
      continue;
    }
    double t = motor_rows[i].m->temperature(celsius);
    bar(146, y - 10, 36, 9, t / 70.0, tempColor(t));
    snprintf(buf, sizeof(buf), "%.0fC", t);
    text(190, y, tempColor(t), buf);
  }

  // ---- Sensors, right column: plugged in, and a live reading ----
  fillRect(256, TAB_H + 4, 218, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(266, TAB_H + 18, MUTED, "SENSORS");

  Brain.Screen.setFont(mono15);
  for (int i = 0; i < SENSOR_ROWS; i++) {
    int y = TAB_H + 34 + i * 16;  // 11 rows have to fit above the card's bottom
    bool ok = sensor_rows[i].ok();

    // Status dot before the name.
    Brain.Screen.setPenColor(ok ? OK_GREEN : DANGER);
    Brain.Screen.setFillColor(ok ? OK_GREEN : DANGER);
    Brain.Screen.drawCircle(272, y - 5, 3);

    snprintf(buf, sizeof(buf), "%-11s %2d", sensor_rows[i].label,
             sensor_rows[i].port);
    text(282, y, ok ? TEXT : MUTED, buf);

    if (ok) {
      sensor_rows[i].value(buf, sizeof(buf));
      text(404, y, MUTED, buf);
    } else {
      text(404, y, DANGER, "--");
    }
  }
}

// ============================================================================
// SYSTEM tab
// ============================================================================

static color batteryColor(double pct) {
  if (pct < 25) return DANGER;
  if (pct < 50) return WARN;
  return OK_GREEN;
}

static void drawSystemTab() {
  char buf[40];

  // ---- Brain battery ----
  fillRect(6, TAB_H + 4, 232, 118, SURFACE);
  Brain.Screen.setFont(mono12);
  text(16, TAB_H + 18, MUTED, "BRAIN BATTERY");

  double pct = Brain.Battery.capacity(percentUnits::pct);
  Brain.Screen.setFont(prop40);
  snprintf(buf, sizeof(buf), "%.0f%%", pct);
  text(16, TAB_H + 56, batteryColor(pct), buf);
  bar(16, TAB_H + 66, 212, 10, pct / 100.0, batteryColor(pct));

  Brain.Screen.setFont(mono15);
  snprintf(buf, sizeof(buf), "%.2f V   %.1f A   %.0f C",
           Brain.Battery.voltage(volt), Brain.Battery.current(amp),
           Brain.Battery.temperature(temperatureUnits::celsius));
  text(16, TAB_H + 96, TEXT, buf);
  text(16, TAB_H + 112, MUTED, "volts    amps   temp");

  // ---- Controller ----
  fillRect(244, TAB_H + 4, 230, 118, SURFACE);
  Brain.Screen.setFont(mono12);
  text(254, TAB_H + 18, MUTED, "CONTROLLER");

  V5_ControllerStatus link = vexControllerConnectionStatusGet(kControllerMaster);
  if (link == kV5ControllerOffline) {
    Brain.Screen.setFont(prop30);
    text(254, TAB_H + 56, DANGER, "OFFLINE");
  } else {
    double cpct = vexControllerGet(kControllerMaster, BatteryCapacity);
    Brain.Screen.setFont(prop40);
    snprintf(buf, sizeof(buf), "%.0f%%", cpct);
    text(254, TAB_H + 56, batteryColor(cpct), buf);
    bar(254, TAB_H + 66, 210, 10, cpct / 100.0, batteryColor(cpct));
    Brain.Screen.setFont(mono15);
    text(254, TAB_H + 96, TEXT,
         link == kV5ControllerTethered ? "Tethered (USB)" : "VEXnet radio");
  }

  // ---- Bottom strip: session facts ----
  fillRect(6, TAB_H + 128, 468, 72, SURFACE);
  Brain.Screen.setFont(mono15);

  int up = (int)Brain.timer(sec);
  snprintf(buf, sizeof(buf), "Uptime  %d:%02d", up / 60, up % 60);
  text(16, TAB_H + 150, TEXT, buf);

  uint32_t v = vexSystemVersion();
  snprintf(buf, sizeof(buf), "VEXos   %d.%d.%d", (int)(v >> 24) & 0xFF,
           (int)(v >> 16) & 0xFF, (int)(v >> 8) & 0xFF);
  text(16, TAB_H + 170, TEXT, buf);

  // SD line. Three states worth telling apart at a glance before a run:
  // nothing in the slot, a card sitting there doing nothing, and a capture
  // actively being written -- the last one in green, because "did the log
  // actually record" is the question you get asked afterwards.
  //
  // Art problems land here too. A minimap that quietly fell back to the drawn
  // grid looks identical to one that never had a file, and the difference is
  // usually a BMP exported in the wrong format.
  int sd_end = 0;  // where the SD line stops, for the Side row below
  if (!sd::available()) {
    text(16, TAB_H + 190, MUTED, "SD      none");
  } else if (sd::lastFile()[0] == 0) {
    const char* why = fieldArtError();
    if (why && why[0]) {
      snprintf(buf, sizeof(buf), "SD      art: %s", why);
      text(16, TAB_H + 190, WARN, buf);
    } else {
      snprintf(buf, sizeof(buf), "SD      ready (run %d)", sd::runIndex());
      text(16, TAB_H + 190, TEXT, buf);
    }
    sd_end = 16 + Brain.Screen.getStringWidth(buf);
  } else {
    snprintf(buf, sizeof(buf), "SD      %s %ldk", sd::lastFile(),
             (long)(sd::lastBytes() / 1024));
    text(16, TAB_H + 190, sd::logging() ? OK_GREEN : TEXT, buf);
    sd_end = 16 + Brain.Screen.getStringWidth(buf);
  }

  // Field control, decoded from the status bits: what the robot would be
  // doing right now if a match started.
  uint32_t comp = vexCompetitionStatus();
  const char* field = !(comp & V5_COMP_BIT_COMP) ? "not connected"
                      : (comp & V5_COMP_BIT_EBL) ? "DISABLED"
                      : (comp & V5_COMP_BIT_MODE) ? "AUTONOMOUS" : "DRIVER";
  snprintf(buf, sizeof(buf), "Field   %s", field);
  text(240, TAB_H + 150, (comp & V5_COMP_BIT_COMP) ? WARN : MUTED, buf);

  snprintf(buf, sizeof(buf), "Auton   %s%s", autons::name(routine()),
           routine_selected ? "" : " (default)");
  text(240, TAB_H + 170, TEXT, buf);

  // Side shares the SD line's baseline. An SD line long enough to run into it
  // -- an art error, a capture file -- wins, and Side is left out: the pill in
  // the tab bar says the same thing on every tab.
  if (sd_end < 232) {
    snprintf(buf, sizeof(buf), "Side    %s%s",
             alliance() == Alliance::Red ? "Red" : "Blue",
             alliance_selected ? "" : " (default)");
    text(240, TAB_H + 190, TEXT, buf);
  }
}

// ============================================================================
// DEBUG tab
//
// The live telemetry that used to be the dedicated debug screen. Same fields,
// same caveats -- see the originals' comments in the git history of
// telemetry.cpp -- just drawn as cards instead of raw printAt calls.
// ============================================================================

static void kv(int x, int y, const char* label, const color& vc,
               const char* fmt, ...) {
  char buf[32];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Brain.Screen.setFont(mono15);
  text(x, y, MUTED, label);
  text(x + 52, y, vc, buf);
}

// One toggle sensor's row in the CLAW column, T1 or T2. Not near: "far" and
// the proximity reading, which has to beat the threshold in force before any
// hue counts (toggle_near_threshold, or the sensor's own when that is 0 --
// pre-auton prints it). Near: the color it classifies, in that color, or "?"
// for a hue in none of the bands -- then the raw hue, which is what the
// toggle_*_hue values are read off. Read it with the lift at 0: up at 90 the
// flipper covers the sensors.
static void toggleRow(int y, int which) {
  optical& sensor = (which == 2) ? toggle_sensor2 : toggle_sensor1;
  const char* label = (which == 2) ? "T2" : "T1";
  if (!sensor.installed()) {
    kv(330, y, label, DANGER, "%s", "unplugged");
    return;
  }
  if (!sensor.isNearObject()) {
    kv(330, y, label, MUTED, "far %d",
       (int)vexOpticalProximityGet(sensor.index()));
    return;
  }
  macros::ToggleColor seen = macros::toggleSeen(which);
  const char* name = seen == macros::ToggleColor::Red      ? "RED"
                     : seen == macros::ToggleColor::Yellow ? "YELLOW"
                     : seen == macros::ToggleColor::Blue   ? "BLUE"
                                                           : "?";
  color c = seen == macros::ToggleColor::Red      ? RED_TEAM
            : seen == macros::ToggleColor::Yellow ? YELLOW_PC
            : seen == macros::ToggleColor::Blue   ? BLUE_TEAM
                                                  : MUTED;
  kv(330, y, label, c, "%s %.0f", name, sensor.hue());
}

static void drawDebugTab() {
  // ---- Pose + MCL ----
  fillRect(6, TAB_H + 4, 148, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(16, TAB_H + 18, MUTED, "POSE");
  kv(16, TAB_H + 40, "X", TEXT, "%.2f", x_pos);
  kv(16, TAB_H + 60, "Y", TEXT, "%.2f", y_pos);
  kv(16, TAB_H + 80, "Th", TEXT, "%.2f", getInertialHeading());

  // MCL's estimate beside the pose it should be compared against, plus the
  // effective sample size (near mcl_particles = healthy, near 1 = collapsed)
  // and how many wall sensors survived the gates last update.
  if (mcl::isEnabled()) {
    Brain.Screen.setFont(mono12);
    text(16, TAB_H + 106, MUTED, "MCL");
    kv(16, TAB_H + 126, "X", ACCENT, "%+.1f", mcl::estX());
    kv(16, TAB_H + 146, "Y", ACCENT, "%+.1f", mcl::estY());
    kv(16, TAB_H + 166, "n/b", ACCENT, "%.0f/%d", mcl::neff(),
       mcl::beamsUsed());
  } else {
    Brain.Screen.setFont(mono12);
    text(16, TAB_H + 106, MUTED, "MCL off");
  }

  // ---- Cascade ----
  fillRect(160, TAB_H + 4, 154, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(170, TAB_H + 18, MUTED, "CASCADE");
  // "In" is the height: the median of the four cascade motors' encoders, each
  // through its own calibration reading, so only as good as those. "Deg" is the
  // same height in lift degrees (a blue motor's degrees), the unit the toggle
  // macro's numbers are in: 0 with the lift down, rising on L2.
  kv(170, TAB_H + 40, "Deg", TEXT, "%.0f", cascade::heightDeg());
  kv(170, TAB_H + 60, "In", TEXT, "%.2f", cascade::height());
  // A timed move (moveFor) has no height target. Not "target < 0": the toggle
  // macro's stroke aims below the floor.
  if (cascade::isTimedMove()) {
    kv(170, TAB_H + 80, "Tgt", TEXT, "%s", "TIMED");
  } else {
    kv(170, TAB_H + 80, "Tgt", TEXT, "%.2f", cascade::targetHeight());
  }
  kv(170, TAB_H + 100, "Out", TEXT, "%.1fV", cascade::lastOutput());
  kv(170, TAB_H + 120, "Mov", cascade::isMoving() ? ACCENT : MUTED, "%s",
     cascade::isMoving() ? "MOVE" : "-");
  // "BOTTOM" = at or below cascade_bottom_deg: every down command is refused,
  // except the toggle macro's below-floor stroke (Out reads -V through it).
  kv(170, TAB_H + 140, "Btm", cascade::atBottom() ? OK_GREEN : MUTED, "%s",
     cascade::atBottom() ? "BOTTOM" : "-");
  // "TOP" = at or above cascade_top_deg: every up command is refused.
  kv(170, TAB_H + 160, "Top", cascade::atTop() ? OK_GREEN : MUTED, "%s",
     cascade::atTop() ? "TOP" : "-");

  // ---- Claw ----
  fillRect(320, TAB_H + 4, 154, SCREEN_H - TAB_H - 10, SURFACE);
  Brain.Screen.setFont(mono12);
  text(330, TAB_H + 18, MUTED, "CLAW");
  // "Claw" is what the worker is doing: OPEN, OPENED (stopped on the torque
  // stop), CLOSE (still shutting), SHUT (shut and holding), INTAKE (rollers
  // turning), HOLD (stopped on a piece) or - (stopped).
  claw::State cs = claw::state();
  kv(330, TAB_H + 40, "Claw", cs == claw::State::Stopped ? MUTED : ACCENT, "%s",
     cs == claw::State::Open       ? "OPEN"
     : cs == claw::State::Opened   ? "OPENED"
     : cs == claw::State::Closing  ? "CLOSE"
     : cs == claw::State::Closed   ? "SHUT"
     : cs == claw::State::Intaking ? "INTAKE"
     : cs == claw::State::Holding  ? "HOLD"
                                   : "-");
  // "Piece" is the claw lidar in inches. Green = inside claw_stop_in, close
  // enough to stop a close or intake.
  double piece_in = claw::sensorIn();
  if (piece_in < 0) {
    kv(330, TAB_H + 60, "Piece", MUTED, "%s", "-");
  } else {
    kv(330, TAB_H + 60, "Piece", claw::hasPiece() ? OK_GREEN : TEXT, "%.1f in",
       piece_in);
  }
  // "Torq" is the claw motor's torque, the row claw_open_stop_torque_nm is
  // read off: note it while the claw opens freely and once it is pushing open.
  kv(330, TAB_H + 80, "Torq", TEXT, "%.2f Nm", claw_motor.torque(Nm));

  // ---- Toggle macro (B), under the claw ----
  // What the macro is doing, then what each toggle sensor sees (toggleRow).
  Brain.Screen.setFont(mono12);
  text(330, TAB_H + 126, MUTED, "TOGGLE");
  const char* state = macros::toggleState();
  kv(330, TAB_H + 146, "Mode", strcmp(state, "OFF") == 0 ? MUTED : ACCENT, "%s",
     state);
  toggleRow(TAB_H + 166, 1);
  toggleRow(TAB_H + 186, 2);
}

// ============================================================================
// Touch
// ============================================================================

static bool touchIn(int tx, int ty, int x, int y, int w, int h) {
  return tx >= x && tx < x + w && ty >= y && ty < y + h;
}

static void handleTap(int tx, int ty) {
  // Tab bar first: always live, whatever the page is showing.
  if (ty < TAB_H) {
    if (tx < 4 * TAB_W) {
      tab = (Tab)(tx / TAB_W);
      return;
    }
    if (touchIn(tx, ty, CHIP_X - 4, 0, CHIP_W + 8, TAB_H)) {
      setAlliance(alliance() == Alliance::Red ? Alliance::Blue : Alliance::Red);
    }
    return;
  }

  if (tab != Tab::Autons) return;  // the other pages are read-only

  // Alliance overlay: the whole content area is the two buttons.
  if (!alliance_selected) {
    setAlliance(tx < SCREEN_W / 2 ? Alliance::Red : Alliance::Blue);
    return;
  }

  for (int i = 0; i < autons::count; i++) {
    if (touchIn(tx, ty, cellX(i), cellY(i), CELL_W, CELL_H)) {
      selected_routine = autons::table[i].id;
      routine_selected = true;
      return;
    }
  }
}

// ============================================================================
// The UI thread
// ============================================================================

static void uiTask() {
  bool was_pressing = false;
  int tx = 0, ty = 0;

  while (true) {
    // Track the touch while it is down, act when it lifts.
    bool pressing = Brain.Screen.pressing();
    if (pressing) {
      tx = Brain.Screen.xPosition();
      ty = Brain.Screen.yPosition();
    }
    if (was_pressing && !pressing) handleTap(tx, ty);
    was_pressing = pressing;

    // Redraw everything into the back buffer; render() flips it whole, which
    // is what keeps a full-screen redraw from flickering.
    Brain.Screen.clearScreen(BG);
    drawTabBar();
    switch (tab) {
      case Tab::Autons:
        if (!alliance_selected) drawAllianceOverlay();
        else                    drawAutonsTab();
        break;
      case Tab::Devices: drawDevicesTab(); break;
      case Tab::System:  drawSystemTab();  break;
      case Tab::Debug:   drawDebugTab();   break;
    }
    Brain.Screen.render();

    wait(40, msec);
  }
}

void start() {
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread ui_thread = thread(uiTask);
}

}  // namespace selector
