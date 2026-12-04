/**
 * @file   HCSR04.h
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Forward and reverse HC-SR04 ultrasonic range sensors
 *
 * Contains an HCSR04 class that triggers both sensors at once through a
 * memory-mapped PIO and times their echo pulses to get distances in cm.
 */

#ifndef HCSR04_H_
#define HCSR04_H_

#include "MMap.h"
#include "RegisterMap.h"

const unsigned int SONAR_TRIG_BASE = SONAR_TRIG_PIO_BASE;	// TRIG outputs offset
const unsigned int SONAR_ECHO_BASE = SONAR_ECHO_PIO_BASE;	// ECHO inputs offset

/*
*	Class HCSR04
*/
class HCSR04 {
private:
	MMap* m_map;
	double m_lastPingUs;	// time of the last trigger, used to space pings apart

	int ReadEcho(void);

public:
	static const float MAX_RANGE_CM;	// returned when nothing echoes back

	HCSR04(MMap* mmio);
	~HCSR04();

	// Trigger both sensors and return their distances in cm
	void Gather(float &forwardCm, float &reverseCm);
};

#endif /* HCSR04_H_ */
