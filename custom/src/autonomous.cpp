#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>
#include <iostream>

#include "../include/autonomous.h"
#include "../include/robot-config.h"
#include "../include/user.h"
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

// Watches an active cascade PID move: prints target/height/error/output to
// the brain screen + console every 50 ms until the worker finishes (arrived,
// timed out, or cancelled), then settles 1 s and logs the final error.
static void watchCascadeMove(const char* label){
    double start = Brain.timer(msec);
    while (cascade_pid_active && Brain.timer(msec) - start < 10000) {
        double height = getCascadeHeight();
        double error = cascade_target_in - height;
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.clearLine(1);
        Brain.Screen.print("tgt %.2f  ht %.2f", (double)cascade_target_in, height);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.clearLine(2);
        Brain.Screen.print("err %.2f  out %.1fV", error, (double)cascade_last_output);
        printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f\n",
               label, Brain.timer(msec) - start, (double)cascade_target_in,
               height, error, (double)cascade_last_output);
        wait(50, msec);
    }
    wait(1, sec); // settle on the brake-hold before reading the final error
    printf("%s FINAL tgt=%.2f ht=%.2f err=%.2f\n",
           label, (double)cascade_target_in, getCascadeHeight(),
           cascade_target_in - getCascadeHeight());
}

// Simple PID tuning auton. Runs immediately when autonomous starts.
//   mode 1: forward/back PID -> drive forward 48 inches
//   mode 2: turn PID         -> turn to 90 degrees
//   mode 3: cascade lift PID -> up 6" / down to 2" / relative +3" / home 0"
//           (tuning notes live next to cascade_kp in robot-config.cpp)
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



    }else if(mode == 3){
        // Cascade lift PID tune. Non-blocking moves, so watchCascadeMove
        // polls cascade_pid_active while streaming telemetry.
        startCascadePID();
        moveCascadeTo(6);        // large up-move
        watchCascadeMove("up 6");
        moveCascadeTo(2);        // down-move: exposes gravity asymmetry
        watchCascadeMove("down 2");
        moveCascade(3);          // relative move from wherever it settled
        watchCascadeMove("rel +3");
        moveCascadeTo(28, 6000); // full travel: sensor must stay valid the whole way
        watchCascadeMove("top 28");
        moveCascadeTo(0, 6000);  // full drop back to the bottom
        watchCascadeMove("home 0");
    }
    wait(1.5, sec);      // let the robot settle before reading the pose
    printPos();           // console log
    printPosController(); // controller screen
}

 
void qual_right(){
    setPos(63, 6.5, 90);
    resetPositionFront();
    correct_angle = 90;
    claw.set(false);
    hood.set(true);
    moveCascadeTo(6, 1000);
    // go to first goal
    moveToPoint(49, 19, -1, 1000);
    dropCascadeToPin();
    claw.set(true);
    moveToPoint(45, 12, 1, 2000, false);
    toggle.set(true);
    moveToPoint(63, 15, -1, 1000);
    swing(270, right, -1, 750);
    turnToAngle(320, 1000);
    swing(230, right, 1, 1000);
    driveTo(-4, 750);
    swing(270, right, -1, 500);
    driveTo(-3, 500);
    claw.set(false);
    toggle.set(false);
    moveCascadeTo(9, 1000);
    turnToAngle(200, 1000);
    moveToPoint(50, 5, 1, 1000);
    
    moveToPoint(48, 17, -1, 1000);
    dropCascadeToPin();
    claw.set(true);
    driveTo(12, 1000, false);
    boomerang(27, 19, -1, 135, 0.4, 1000, true, 12, false);
    wait(500, msec);
    driveTo(-6, 1000, true, 5);
    claw.set(false);
    moveCascade(18, 1000);
    boomerang(43, -19, -1, -43, 0.4, 4000, false, 12, true);
    driveTo(-6, 1000);
    dropCascadeToPin();
    


}

void skills_1(){
    setPos(-4, -60, 0);
    printPos();
    moveCascadeTo(6.5,1000);
    driveTo(3.5,500,true,12);
    toggle.set(true);
    wait(1000,msec);
    swing(305,left,-1,250,true,12);
    swing(0,left,1,500,true,12);
    swing(315,left,-1,250,true,12);
    resetPositionBack();
    printPos();
    boomerang(0,-48,1,45,.4,2000,false);
    moveToPoint(-21,-48,-1,2000,true,12);
    // driveTo(-20,1000,true,10);
    moveCascadeTo(3,1000);
    while (cascade_pid_active) wait(10, msec);
    claw.set(true);
    //22, 38
    //
    boomerang(0,-48,1,65,.4,2500,true);
    printPos();
    moveCascadeTo(0,1000);
    driveTo(-30,1000,true,8);
    swing(0,left,1,500,true,12);
    claw.set(false);
    // swing(315,right,1,500,true,12);
    turnToAngle(315,500);
    boomerang(-44,-44,1,90,.3,3000);
    driveTo(-24,1000);
    stopChassis(coast);
}