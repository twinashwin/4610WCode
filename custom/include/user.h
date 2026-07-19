#include <string>

void runAutonomous();
void runDriver();
void runPreAutonomous();

// --- Cascade/intake + secondary drive control (snake_case globals, lowerCamelCase functions) ---
void controlNormalized();
void cascadeIntake();

// --- Pre-match driver/no-driver selector screen ---
void selector();
extern bool drive_code;

// --- Debug: live odom pose on the brain, else the auto selector ---
void debugScreen();
extern bool debug;

// --- Color sort: keep expectedColor, flip out everything else ---
double getHue();
bool isNear();
std::string trueColor();
void colorSort();
void colorSort_Timer();
void pinSwapWatchdog();

// --- Pneumatic toggle toggle ---
void toggleToggle();

// --- Cascade lift PID (height in inches from the PORT11 clawHeight sensor) ---
double getCascadeHeight();
void moveCascadeTo(double heightIn, double timeLimitMsec = 3000, double maxVolts = 12);
void moveCascade(double deltaIn, double timeLimitMsec = 3000, double maxVolts = 12);
void cancelCascadeMove();
void dropCascadeToPin(double timeLimitMsec = 1500, double dropVolts = 12);
void startCascadePID(); // spawns the worker thread (once); safe to call repeatedly
extern volatile bool cascade_pid_active;    // true while the PID owns the cascade motors
extern volatile double cascade_target_in;   // telemetry for tuning
extern volatile double cascade_last_output; // telemetry for tuning (volts)