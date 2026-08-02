/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/intake.h                                                       */
/*                                                                            */
/*  The intake roller. Owns intake_motor and nothing else.                    */
/*                                                                            */
/*  This used to be part of the cascade subsystem, because the intake was     */
/*  mechanically ratcheted to the lift and the two could only ever be         */
/*  commanded together. That ratchet is gone -- the intake now runs           */
/*  independently of lift height, so it is its own subsystem with its own     */
/*  motor and its own buttons.                                                */
/*                                                                            */
/*  It does not decide its own speed. The speed comes from                    */
/*  colorsort::intakePower(), so the color sorter can slow, stop and reverse  */
/*  the roller mid-flip without fighting the driver for the motor. What the   */
/*  driver's buttons choose is which color to KEEP, not how fast to run.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __INTAKE_H__
#define __INTAKE_H__

namespace intake {

// THREAD. The driver's intake loop:
//   R1   -> intake, sorting for our alliance color
//   Y    -> intake, sorting for neutral (yellow) pins
//   Down -> reverse the roller at full power, no sorting
//   none -> stop
// R1 and Y run the roller the same way; they differ only in what the color
// sorter keeps. Holding R1 always means "our color", so it is correct on either
// alliance without the driver thinking about it.
//
// Down wins over both, and does not go through colorsort::intakePower() at all.
// It is the eject/unjam command: the driver is overriding the sorter, so the
// sorter does not get a say in the speed.
void manualControl();

// True while the driver is commanding the roller, in either direction. Says
// nothing about which way it is turning.
bool isRunning();

}  // namespace intake

#endif // __INTAKE_H__
