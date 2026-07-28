/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/hood.h                                                         */
/*                                                                            */
/*  The intake hood piston. Small enough to be one function, but it has real   */
/*  logic worth keeping separate: the hood must be DOWN to intake, and it has  */
/*  to stay down after the driver lets go of the intake button, so the state   */
/*  is latched rather than following the intake button directly.               */
/*                                                                            */
/*  Owns hood_piston. Reads cascade::height() and cascade::isIntaking().       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __HOOD_H__
#define __HOOD_H__

namespace hood {

// THREAD. Latches the hood down when the driver intakes with the cascade low,
// and releases it only when the cascade rises past the threshold.
void manage();

}  // namespace hood

#endif // __HOOD_H__
