/**
 * @file   Joystick.cpp
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Analog 2-axis joystick read through the DE10-Nano ADC
 *
 * Implements the Joystick class. Each axis is a potentiometer wired to one
 * channel of the 12-bit LTC2308 ADC, so a reading goes from 0 to 4095 with
 * the center near 2048.
 */

#include <unistd.h>
#include <iostream>
#include "Joystick.h"
using namespace std;

// TODO: set these to the ADC channels the joystick is wired to
static const int   X_CHANNEL   = 0;
static const int   Y_CHANNEL   = 1;
static const bool  INVERT_X    = false;		// flip if right reads as negative
static const bool  INVERT_Y    = false;		// flip if forward reads as negative

static const int   ADC_MAX      = 4095;		// 12-bit converter
static const float DEADZONE     = 0.15f;	// fraction of full scale ignored at center
static const int   ADC_CMD_REG  = 0 * 4;	// word 0: command / status
static const int   ADC_DATA_REG = 1 * 4;	// word 1: sample count / FIFO data
static const int   ADC_TIMEOUT  = 10000;	// polls before giving up on a conversion

/**
 * Constructor assumes the stick is centered until Calibrate() is called
 */
Joystick::Joystick(MMap* mmio)
{
	m_map = mmio;
	m_centerX = ADC_MAX / 2;
	m_centerY = ADC_MAX / 2;
	cout << "Initializing joystick..." << endl;
}

Joystick::~Joystick()
{
	cout << "Closing joystick..." << endl;
}

/**
 * Convert one sample on the given ADC channel
 * @return 12-bit reading, or the mid-scale value if the ADC never finished
 */
int Joystick::ReadRaw(int channel)
{
	m_map->RegisterWrite(ADC_BASE + ADC_DATA_REG, 1);						// one sample
	m_map->RegisterWrite(ADC_BASE + ADC_CMD_REG, (channel << 1) | 0x0);
	m_map->RegisterWrite(ADC_BASE + ADC_CMD_REG, (channel << 1) | 0x1);		// start
	m_map->RegisterWrite(ADC_BASE + ADC_CMD_REG, (channel << 1) | 0x0);

	for (int i = 0; i < ADC_TIMEOUT; i++) {
		if (m_map->RegisterRead(ADC_BASE + ADC_CMD_REG) & 0x1) {			// done
			return m_map->RegisterRead(ADC_BASE + ADC_DATA_REG) & ADC_MAX;
		}
	}
	return ADC_MAX / 2;		// treat a stuck ADC as a centered stick so the robot stays put
}

/**
 * Map a raw reading to [-1, 1] around its center, with a deadzone
 */
float Joystick::Normalize(int raw, int center)
{
	float span = (raw >= center) ? (float)(ADC_MAX - center) : (float)center;
	if (span <= 0) return 0.0f;
	float v = (float)(raw - center) / span;
	if (v > 1.0f) v = 1.0f;
	if (v < -1.0f) v = -1.0f;
	if (v > -DEADZONE && v < DEADZONE) return 0.0f;
	return v;
}

/**
 * Record the resting position of both axes as their centers
 */
void Joystick::Calibrate(void)
{
	m_centerX = ReadRaw(X_CHANNEL);
	m_centerY = ReadRaw(Y_CHANNEL);
	cout << "Joystick center: x=" << m_centerX << " y=" << m_centerY << endl;
}

/**
 * Save joystick x and y
 * @param x	turn command, positive = turn right (clockwise)
 * @param y	drive command, positive = forward
 */
void Joystick::Read(float &x, float &y)
{
	x = Normalize(ReadRaw(X_CHANNEL), m_centerX);
	y = Normalize(ReadRaw(Y_CHANNEL), m_centerY);
	if (INVERT_X) x = -x;
	if (INVERT_Y) y = -y;
}
