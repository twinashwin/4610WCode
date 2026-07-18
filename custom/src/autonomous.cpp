#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>
#include <iostream>

#include "../include/autonomous.h"
#include "../include/robot-config.h"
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

// Prints the current odom pose to the controller screen. Called after a tuning
// move has settled so you can read how far/how much it actually went.
static void printPosController(){
    controller_1.Screen.clearScreen();
    controller_1.Screen.setCursor(1, 1);
    controller_1.Screen.print("X:%.1f Y:%.1f", x_pos, y_pos);
    controller_1.Screen.setCursor(2, 1);
    controller_1.Screen.print("H:%.1f", getInertialHeading());
    int motorEncoder = left_chassis1.position(degrees);
    // TEMP DIAGNOSTIC: V = vertical tracker position in deg (the odom Y source).
    controller_1.Screen.setCursor(3, 1);
    controller_1.Screen.print("M:%d V:%.0f", motorEncoder, vertical_tracker.position(degrees));

    // TEMP DIAGNOSTIC: the two ways to turn drive encoders into inches.
    //   grp = getLeftRotationDegree()/getRightRotationDegree() -> the MOTOR GROUP,
    //         which averages all 3 motors per side. This is exactly what driveTo
    //         uses to decide it arrived.
    //   one = left_chassis1/right_chassis1 -> a single full (0.75-geared) motor.
    // Because the half motor is geared UP ~2.25x, its output shaft spins far
    // slower per inch, so the group average reads LOW. Expect grp ~= 24 (where
    // driveTo stopped) while one ~= odom Y ~= tape ~= 30.5.
    double grp = (fabs((getLeftRotationDegree()  / 360.0) * wheel_distance_in) +
                  fabs((getRightRotationDegree() / 360.0) * wheel_distance_in)) / 2.0;
    double one = (fabs((left_chassis1.position(degrees)  / 360.0) * wheel_distance_in) +
                  fabs((right_chassis1.position(degrees) / 360.0) * wheel_distance_in)) / 2.0;
    std::cout << "grp(driveTo)=" << grp << "  one(full motor)=" << one
              << "  odomY=" << y_pos << "\n";
}

// Simple PID tuning auton. Runs immediately when autonomous starts.
//   mode 1: forward/back PID -> drive forward 48 inches
//   mode 2: turn PID         -> turn to 90 degrees
void calibratePID(int mode){
    // Zero the pose so the readout is relative to the start of the test:
    // a clean 48" drive reads ~(0, 48); a 90 deg turn ends at heading 90.
    // Use setRotation, not setHeading: getInertialHeading() (and the odom /
    // turn code) read inertial_sensor.rotation(), a separate accumulator that
    // setHeading() does not touch.
    x_pos = 0;
    y_pos = 0;
    inertial_sensor.setRotation(0, degrees);
    resetChassis();  // zero drive encoders so grp/one readouts reflect only this move
    if(mode == 1){
        driveTo(48, 5000);
    }else if(mode == 2){
        /**
            turnToAngle(90, 5000);
            wait(1, sec); // let the robot settle before reading the pose
            printPos();           // console log
            turnToAngle(0, 5000); // return to 0 so you can run the test again without moving the bot
            wait(1, sec); // let the robot settle before reading the pose
            printPos();           // console log
            turnToAngle(-90, 5000); // turn to 90 again so you can read the controller screen
            wait(1, sec); // let the robot settle before reading the pose
            printPos();           // console log
            turnToAngle(0, 5000); // return to 0 so you can run the test again without moving the bot
            wait(1, sec); // let the robot settle before reading the pose
            printPos();           // console log
            turnToAngle(180, 5000); // turn to 90 again so you can read the controller screen
            wait(1, sec); // let the robot settle before reading the pose
            printPos();           // console log
            turnToAngle(0, 5000); // return to 0 so you can
        */
        printPos();           // console log
        setPos(24, -24, 180);
        moveToPoint(48, -48, 1, 5000);
        wait(1, sec); // let the robot settle before reading the pose
        printPos();           // console log
        //turnToAngle(90, 1000);
        wait(1, sec); // let the robot settle before reading the pose
        printPos();           // console log
        resetPositionFront();
        resetPositionRight();

        

    }
    wait(1.5, sec);      // let the robot settle before reading the pose
    printPos();           // console log
    printPosController(); // controller screen
}

 
void qual_right(){
    setPos(63, 6.5, 90);
    resetPositionFront();
    correct_angle = 90;
    
    // go to first goal
    moveToPoint(53, 24, -1, 2000);

    // score (placeholder for now)
    resetPositionFront();
    resetPositionLeft();

    // go forward a bit
    driveTo(8, 1000);

    // turn to toggle
    turnToAngle(270, 1000);
    
    // go to toggle
    driveTo(-9, 1000);
    // maybe make this one mvmnt


    // toggle (placeholder for now)
    resetPositionBack();

    


}