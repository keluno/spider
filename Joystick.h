/**
 * @file   Joystick.h
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Analog 2-axis joystick read through the DE10-Nano ADC
 *
 * Contains a Joystick class that reads the X and Y potentiometers of the
 * joystick from the memory-mapped LTC2308 ADC controller.
 */

#ifndef JOYSTICK_H_
#define JOYSTICK_H_

#include "MMap.h"
#include "RegisterMap.h"

const unsigned int ADC_BASE = ADC_LTC2308_BASE;	// ADC controller offset

/*
*	Class Joystick
*/
class Joystick {
private:
	MMap* m_map;
	int m_centerX;		// raw reading at rest, captured by Calibrate()
	int m_centerY;

	int ReadRaw(int channel);
	float Normalize(int raw, int center);

public:
	Joystick(MMap* mmio);
	~Joystick();

	void Calibrate(void);			// call while the stick is centered
	void Read(float &x, float &y);	// each in [-1, 1], 0 inside the deadzone
};

#endif /* JOYSTICK_H_ */
