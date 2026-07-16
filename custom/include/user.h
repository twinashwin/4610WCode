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

// --- Brain screen telemetry display ---
void brainDisplay();
void updatePage();

// --- Color sort: keep expectedColor, flip out everything else ---
double getHue();
bool isNear();
std::string trueColor();
void colorSort();
void colorSort_Timer();
void pinSwapWatchdog();

// --- Controller screen readout + pneumatic wing toggle ---
void conDisplay();
void toggleToggle();