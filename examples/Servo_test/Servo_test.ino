// Select the guided geared-output test or the previous open-loop step test.
#define SERVO_TEST_GEARED_REACH 0
#if SERVO_TEST_GEARED_REACH
#include "GearedReachTest.h"
#else
#include "OpenLoopStepTest.h"
#endif
