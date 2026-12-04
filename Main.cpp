/**
 * @file   Main.cpp
 * @brief  Joystick-driven Spider robot with obstacle scanning
 *
 * Control loop (see example_control_loop):
 *   while true:
 *     while the forward HC-SR04 is not tripped:
 *       read joystick x and y, take one step based on them
 *     scan 360 degrees in 15 degree slices with both sensors,
 *     then turn toward the most open direction.
 *
 * KEY0 starts the loop. Hold KEY1 (or press Ctrl+C) to stop; the robot
 * finishes its current step, returns to neutral and powers down the servos.
 */

#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <signal.h>
#include <iostream>
#include "MMap.h"
#include "LEDControl.h"
#include "Spider.h"
#include "HCSR04.h"
#include "Joystick.h"

using namespace std;

static const float  OBSTACLE_CM    = 20.0f;		// forward sensor "tripped" below this distance
static const float  SCAN_STEP_DEG  = 15.0f;		// rotation between scan readings
static const int    SCAN_STEPS     = 12;		// 12 x 15 = 180 degrees; two sensors cover 360
static const int    SCAN_SIZE      = 2 * SCAN_STEPS;	// 24 slices of 15 degrees
static const useconds_t IDLE_US    = 20000;		// wait when the joystick is centered

// LEDs show what the loop is doing
static const int LED_WALK = 0;
static const int LED_SCAN = 1;

static volatile sig_atomic_t g_stop = 0;
static void onSigint(int) { g_stop = 1; }

static bool stopRequested(LEDControl *pio) {
	return g_stop || pio->ReadButton(1);
}

// Wrap an angle to [-180, 180) so the robot always takes the short way around
static float wrap180(float deg) {
	while (deg >= 180.0f) deg -= 360.0f;
	while (deg < -180.0f) deg += 360.0f;
	return deg;
}

/**
 * Find the set of 3 adjacent values with the highest average.
 * The 24 slices cover a full circle, so the window wraps around the ends.
 * Ties go to the lowest center index.
 * @return the center index of the best window
 */
static int findOpenDirection(const float *dist, int size) {
	int best = 0;
	float bestAvg = -1.0f;
	for (int c = 0; c < size; c++) {
		float avg = (dist[(c + size - 1) % size] + dist[c] + dist[(c + 1) % size]) / 3.0f;
		if (avg > bestAvg) {	// strict > keeps the lowest index on a tie
			bestAvg = avg;
			best = c;
		}
	}
	cout << "Most open direction: slice " << best << " (" << best * SCAN_STEP_DEG
	     << " deg), average " << bestAvg << " cm" << endl;
	return best;
}

/**
 * hcsr04 scanning function:
 *   for i in 0..11: forward reading -> slot i, reverse reading -> slot 12+i, rotate 15 deg
 *   find the most open 3-slice window, then rotate to index * 15 degrees.
 *
 * Slot k is the direction k * 15 degrees clockwise from where the scan started.
 * The reverse sensor points 180 degrees away, so its reading at step i is slot 12+i.
 * The scan itself turns the robot ~180 degrees, so the final turn is measured
 * from the scan's starting heading, not from wherever the robot ended up.
 */
static void scanAndTurn(Spider *spider, HCSR04 *sonar, LEDControl *pio) {
	pio->Write1Led(LED_WALK, 0);
	pio->Write1Led(LED_SCAN, 1);
	cout << "Obstacle ahead, scanning..." << endl;

	float dist[SCAN_SIZE];
	float scanStart = spider->GetHeading();
	spider->Stand();

	for (int i = 0; i < SCAN_STEPS && !stopRequested(pio); i++) {
		float fwd, rev;
		sonar->Gather(fwd, rev);
		dist[i]              = fwd;
		dist[SCAN_STEPS + i] = rev;
		cout << "  " << i * SCAN_STEP_DEG << " deg: " << fwd << " cm, "
		     << (SCAN_STEPS + i) * SCAN_STEP_DEG << " deg: " << rev << " cm" << endl;
		spider->RotateTo(SCAN_STEP_DEG);
	}
	if (stopRequested(pio)) return;

	int index = findOpenDirection(dist, SCAN_SIZE);
	float turn = wrap180(scanStart + index * SCAN_STEP_DEG - spider->GetHeading());
	cout << "Turning " << turn << " deg" << endl;
	spider->RotateTo(turn);

	pio->Write1Led(LED_SCAN, 0);
}

int main(int argc, char *argv[]){

	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; no PWM register is written until Enter is pressed
	cout << "Hold the spider off the table, center the joystick, then press Enter to enable the servos." << endl;
	cin.ignore(10000, '\n');

	signal(SIGINT, onSigint);

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	HCSR04 *sonar = new HCSR04(m_map);
	Joystick *stick = new Joystick(m_map);
	stick->Calibrate();
	Spider *spider = new Spider(m_map);
	spider->Stand();

	cout << "Set the spider down, then press KEY0 to start. Hold KEY1 to stop." << endl;
	while (!pio->ReadButton(0) && !g_stop) {
		usleep(10000);
	}

	while (!stopRequested(pio)) {
		// Drive with the joystick until something is in front of the robot
		pio->Write1Led(LED_WALK, 1);
		while (!stopRequested(pio)) {
			float fwd, rev;
			sonar->Gather(fwd, rev);
			if (fwd < OBSTACLE_CM) break;

			float x, y;
			stick->Read(x, y);
			if (x == 0.0f && y == 0.0f) {
				usleep(IDLE_US);
				continue;
			}
			spider->Step(y, x);
		}
		if (stopRequested(pio)) break;

		scanAndTurn(spider, sonar, pio);
	}

	cout << "Stopping..." << endl;
	pio->WriteAllLeds(0);
	spider->Reset();

	// delete dynamic objects
	delete spider;
	delete stick;
	delete sonar;
	delete pio;
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}
