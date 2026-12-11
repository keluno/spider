/**
 * @file   SonarHead.h
 * @brief  Two back-to-back sonars on the stepper: the spider's only sensors
 *
 * Wiring (DE10 GPIO_0 header, Appendix 1 of the sonar handout):
 *
 *   Part               Signal   GPIO_0   Pin   FPGA side
 *   Front sonar        trigger  D0       1     sonar circuit #1 (lab handout)
 *                      echo     D2       3       range -> pio_range      0x180
 *   Back sonar         trigger  D4       5     sonar circuit #2 (copy of #1)
 *                      echo     D6       7       range -> pio_range_back 0x190
 *   Both sonars        Vcc               29    +3.3 V
 *   ULN2003 board      IN1      D1       2     pio_stepper bit 0         0x1A0
 *                      IN2      D3       4     pio_stepper bit 1   (4-bit output PIO)
 *                      IN3      D5       6     pio_stepper bit 2
 *                      IN4      D7       8     pio_stepper bit 3
 *                      +        (5 V)    11    VCC5 (motor supply)
 *   All grounds        GND               12
 *
 * Scan: the stepper sweeps 0..165 deg in 15 deg slots. The front sonar fills slots
 * 0-11 (0..165 deg) and the back sonar, facing 180 deg away, fills 12-23 (180..345).
 * Slot angles are clockwise from the body's front, same sign as Movement::Rotate.
 */

#ifndef SONARHEAD_H_
#define SONARHEAD_H_

#include "MMap.h"
#include "Sonar.h"
#include "Stepper.h"

const int   SCAN_SLOTS    = 24;
const float SCAN_SLOT_DEG = 360.0f / SCAN_SLOTS;	// 15 degrees
const int   SCAN_WINDOW   = 3;						// slots averaged when picking a gap

/*
*	Class SonarHead
*/
class SonarHead {
private:
	Sonar   *m_front;
	Sonar   *m_back;
	Stepper *m_stepper;

public:
	SonarHead(MMap *mmio);
	~SonarHead();		// stepper back home, coils released

	// Latest ranges in cm (SONAR_NO_READING if invalid). Front = the body's front
	// only while the head is at home.
	float ReadFront(void);
	float ReadBack(void);

	// Full 360 deg scan into ranges[SCAN_SLOTS]; the body must stay still.
	// Ends with the head back home and the coils released. Takes ~12 s (11 moves + settles, then ~4 s back).
	void Scan(float ranges[SCAN_SLOTS]);

	Stepper *GetStepper(void);
};

#endif /* SONARHEAD_H_ */
