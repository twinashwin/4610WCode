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

// --- Pneumatic wing toggle ---
void toggleToggle();