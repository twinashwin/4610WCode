#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>
#include <iostream>

#include "../include/autonomous.h"
#include "motor-control.h"

// IMPORTANT: Remember to add respective function declarations to custom/include/autonomous.h
// Call these functions from custom/include/user.cpp
// Format: returnType functionName() { code }


void printPos(){
    std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading() << ")\n";
}

void trackingAuto(){
    x_pos = 0;
    y_pos = 48;
    inertial_sensor.setHeading(0, deg);
    while(1){
        std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading() << ")\n";
        wait(3,sec);
    }
}

void calibratePID(int mode){
    if(mode == 1){
        driveTo(12,5000);
        printPos();
        driveTo(24,5000);
        printPos();
        driveTo(6,5000);
        printPos();
        driveTo(-40,5000);
        printPos();
    }else if(mode == 2){
        turnToAngle(180,5000);
        printPos();
        turnToAngle(270,5000);
        printPos();
        turnToAngle(315,5000);
        printPos();
        turnToAngle(345,5000);
        printPos();
        turnToAngle(0,5000);
        printPos();
    }else if(mode == 3){

    }
}