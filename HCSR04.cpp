/**
 * @file   HCSR04.cpp
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Forward and reverse HC-SR04 ultrasonic range sensors
 *
 * Implements the HCSR04 class. A 10 us pulse on TRIG starts a ping, and the
 * sensor then holds ECHO high for as long as the sound took to come back.
 * Distance (cm) = high time (us) / 58.
 */

#include <time.h>
#include <unistd.h>
#include <iostream>
#include "HCSR04.h"
using namespace std;

static const int    FORWARD_BIT       = 0x1;		// bit 0 on both PIOs
static const int    REVERSE_BIT       = 0x2;		// bit 1 on both PIOs
static const double TRIG_PULSE_US     = 10.0;		// HC-SR04 needs >= 10 us
static const double ECHO_TIMEOUT_US   = 40000.0;	// sensor gives up after ~38 ms
static const double US_PER_CM         = 58.0;		// round trip at ~343 m/s
static const double PING_INTERVAL_US  = 60000.0;	// datasheet: >= 60 ms between pings

const float HCSR04::MAX_RANGE_CM = 400.0f;			// HC-SR04 rated range

// Microseconds from a monotonic clock
static double nowUs(void) {
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

// Convert a measured echo pulse to cm; a missing edge means no echo
static float pulseToCm(double riseUs, double fallUs) {
	if (riseUs < 0 || fallUs < 0) return HCSR04::MAX_RANGE_CM;
	float cm = (float)((fallUs - riseUs) / US_PER_CM);
	return (cm > HCSR04::MAX_RANGE_CM) ? HCSR04::MAX_RANGE_CM : cm;
}

/**
 * Constructor makes sure both TRIG lines start low
 */
HCSR04::HCSR04(MMap* mmio)
{
	m_map = mmio;
	m_lastPingUs = 0.0;
	m_map->RegisterWrite(SONAR_TRIG_BASE, 0);
	cout << "Initializing HC-SR04 sensors..." << endl;
}

/**
 * Destructor leaves both TRIG lines low
 */
HCSR04::~HCSR04()
{
	m_map->RegisterWrite(SONAR_TRIG_BASE, 0);
	cout << "Closing HC-SR04 sensors..." << endl;
}

/**
 * @return the two ECHO bits (bit 0 forward, bit 1 reverse)
 */
int HCSR04::ReadEcho(void)
{
	return m_map->RegisterRead(SONAR_ECHO_BASE) & (FORWARD_BIT | REVERSE_BIT);
}

/**
 * hcsr04 gather function:
 *  send trig pulse to both, gather echo pulse from both,
 *  convert to distances, return forward and reverse
 *
 * @param forwardCm	distance seen by the forward-facing sensor
 * @param reverseCm	distance seen by the reverse-facing sensor
 */
void HCSR04::Gather(float &forwardCm, float &reverseCm)
{
	// Space pings out so a late echo from the last one is not read as this one
	double sinceLast = nowUs() - m_lastPingUs;
	if (sinceLast < PING_INTERVAL_US) {
		usleep((useconds_t)(PING_INTERVAL_US - sinceLast));
	}

	// Send the trigger pulse to both sensors
	m_map->RegisterWrite(SONAR_TRIG_BASE, FORWARD_BIT | REVERSE_BIT);
	double t = nowUs();
	while (nowUs() - t < TRIG_PULSE_US) { }		// busy wait; usleep is too coarse
	m_map->RegisterWrite(SONAR_TRIG_BASE, 0);
	m_lastPingUs = nowUs();

	// Time the rising and falling edge of each ECHO line
	const int bits[2] = { FORWARD_BIT, REVERSE_BIT };
	double rise[2] = { -1.0, -1.0 };
	double fall[2] = { -1.0, -1.0 };
	double start = m_lastPingUs;
	while (true) {
		double now = nowUs();
		if (now - start > ECHO_TIMEOUT_US) break;

		int echo = ReadEcho();
		for (int k = 0; k < 2; k++) {
			if (rise[k] < 0 && (echo & bits[k])) {
				rise[k] = now;
			} else if (rise[k] >= 0 && fall[k] < 0 && !(echo & bits[k])) {
				fall[k] = now;
			}
		}
		if (fall[0] >= 0 && fall[1] >= 0) break;	// both measured
	}

	forwardCm = pulseToCm(rise[0], fall[0]);
	reverseCm = pulseToCm(rise[1], fall[1]);
}
