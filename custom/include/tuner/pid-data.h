/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/pid-data.h                                                          */
/*                                                                            */
/*  "Tune: PID Data" -- records, does not tune. Runs a fixed set of turns and  */
/*  straight drives on the current gains, keeps every 10 ms control tick in  */
/*  RAM during each move, and prints the move once it has ended. With the    */
/*  controller plugged into the Mac by USB:                                   */
/*                                                                            */
/*      python3 tools/capture.py          # start first; saves to logs/        */
/*      python3 tools/piddata.py logs/serial-....txt                          */
/*                                                                            */
/*  At the end it waits: A (or a tap on the brain screen) prints the whole    */
/*  run again, e.g. if lines were lost; B ends.                               */
/*                                                                            */
/*  Two routines, moves all with exit = true and a long time limit so each   */
/*  one ends on its own arrival test (or shows that it can't):                */
/*    Tune: PID Data Turn  -- every angle in piddata_turn_angles_deg, right   */
/*                            and then back left. Needs no space.             */
/*    Tune: PID Data Drive -- every distance in piddata_drive_in, forward     */
/*                            and then back. Needs a clear lane of the        */
/*                            longest + 1 ft straight ahead.                  */
/*  ...repeated piddata_repeats times, about 1-2 minutes each. Button B at a  */
/*  move boundary stops it. Fresh battery: it refuses under 12.0 V.           */
/*                                                                            */
/*  Run through default_routine = Routine::PidDataTurn / PidDataDrive in     */
/*  config/tuning.cpp.                                                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_PID_DATA_H__
#define __TUNER_PID_DATA_H__

namespace tuner {

// turns = true: the turn set; false: the drive set.
void recordPidData(bool turns);

}  // namespace tuner

#endif  // __TUNER_PID_DATA_H__
