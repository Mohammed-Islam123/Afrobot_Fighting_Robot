#ifndef RC_INPUT_H
#define RC_INPUT_H

#include "config.h"

void rcBegin();

// Returns true when a new valid frame arrived. The three outputs are raw
// channel values in the units of the selected mode (see RC_MIN, RC_MAX).
bool rcRead(int16_t &throttle, int16_t &steering, int16_t &weapon);

#ifdef DEBUG_PLOT
// Last raw value of every channel the mode can read, for the debug printout.
extern int16_t rcRaw[RC_DEBUG_CHANNELS];
#endif

#endif // RC_INPUT_H
