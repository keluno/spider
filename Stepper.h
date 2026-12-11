/**
 * @file   Stepper.h
 * @brief  28BYJ-48 stepper on a ULN2003 board, driven from a 4-bit FPGA output PIO
 *
 * PIO bit 0..3 -> ULN2003 IN1..IN4. C++ writes the half-step coil pattern and does
 * the timing. There is no home switch: the position the motor holds at start-up is
 * "home" (0 degrees), so line the sonars up with the body before running.
 * Positive angles = clockwise seen from above (same as Movement::Rotate).
 */

#ifndef STEPPER_H_
#define STEPPER_H_

#include <unistd.h>
#include "MMap.h"

const unsigned int STEPPER_PIO_BASE = 0x1C0;	// pio_stepper: 4-bit output (Platform Designer, owner-confirmed)

// 28BYJ-48: 64 half-steps per motor turn x ~63.68:1 gearbox = ~4076 per output turn.
// 4096 (the 64:1 figure on most datasheets) is off by 0.5%: ~0.1 deg per 15 deg slot.
const int STEPPER_HALF_STEPS_PER_REV = 4096;

// Time per half-step. Below ~1 ms the 28BYJ-48 starts skipping at 5 V.
const useconds_t STEPPER_STEP_US = 2000;

// Flip to -1 if a positive move turns the head counterclockwise (depends on IN1-IN4 order)
const int STEPPER_DIRECTION = 1;

/*
*	Class Stepper
*/
class Stepper {
private:
	MMap *m_mmio;
	unsigned int m_base;
	int m_position;		// half-steps from home, positive = clockwise
	int m_phase;		// index into the half-step sequence, 0-7

	void halfStep(int dir);

public:
	Stepper(MMap *mmio, unsigned int pioBase);
	~Stepper();			// returns home, then releases the coils

	void  MoveSteps(int halfSteps);		// relative, blocking
	void  MoveToDegrees(float degrees);	// absolute from home, blocking
	void  GoHome(void);
	float GetDegrees(void);
	void  Release(void);				// coils off: no holding torque, motor stays cool
};

#endif /* STEPPER_H_ */
