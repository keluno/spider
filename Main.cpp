/**
 * @file   Main.cpp
 * @brief  Whole-robot movement test for the Terasic Spider
 *
 * No joystick yet, so the board's switches stand in for it:
 *   SW1 SW0   direction
 *    0   0    forward
 *    0   1    backward
 *    1   0    turn left
 *    1   1    turn right
 *   SW2 = 1  reset mode: KEY0 runs Stand() and takes no step
 *   KEY0 = take one step in the selected direction (or reset, see SW2)
 *   KEY1 = stand and quit
 *
 * Board has only KEY0/KEY1, so reset is a switch-selected mode of KEY0.
 *
 * Every step goes through Movement::Step(x, y), the same call the joystick
 * will use, so swapping in the real joystick only replaces readStandInInput().
 */

#include <iostream>
#include "MMap.h"
#include "LEDControl.h"
#include "Movement.h"
#include "SpiderUtils.h"

using namespace std;

static const int KEY_STEP = 0;
static const int KEY_QUIT = 1;
static const int SW_DIR_MASK = 0x3;		// SW1..SW0
static const int SW_RESET = 2;			// SW2 up: KEY0 = Stand (reset)
static const unsigned int BUTTON_POLL_MS = 10;

// Switches -> joystick-style (x, y) in [-1, 1]
static void readStandInInput(LEDControl *pio, float *x, float *y, const char **name) {
	switch (pio->ReadAllSwitches() & SW_DIR_MASK) {
	case 0:  *x =  0.0f; *y =  1.0f; *name = "forward";    break;
	case 1:  *x =  0.0f; *y = -1.0f; *name = "backward";   break;
	case 2:  *x = -1.0f; *y =  0.0f; *name = "turn left";  break;
	default: *x =  1.0f; *y =  0.0f; *name = "turn right"; break;
	}
}

// Block until the key is pressed and released, so one press = one step
static void waitForPress(LEDControl *pio, int key) {
	while (!pio->ReadButton(key)) sleepMs(BUTTON_POLL_MS);
	while (pio->ReadButton(key))  sleepMs(BUTTON_POLL_MS);
}

int main() {
	cout << "\nProgram Starting...!" << endl;

	MMap *m_map = new MMap();
	if (!m_map->isMapped()) {
		cout << "Memory map failed (run as root). Terminating..." << endl;
		delete m_map;
		return 1;
	}
	LEDControl *pio = new LEDControl(m_map);
	Movement *body = new Movement(m_map);

	cout << "Hold the spider, then press KEY0 to stand." << endl;
	waitForPress(pio, KEY_STEP);
	body->Stand();

	cout << "SW1-SW0: 00 fwd, 01 back, 10 left, 11 right.  KEY0 = step, KEY1 = quit." << endl;
	cout << "SW2 up + KEY0 = reset to Stand (no power cycle needed)." << endl;
	int steps = 0;
	while (true) {
		if (pio->ReadButton(KEY_QUIT)) break;

		if (pio->ReadButton(KEY_STEP)) {
			while (pio->ReadButton(KEY_STEP)) sleepMs(BUTTON_POLL_MS);	// act on release

			if (pio->Read1Switch(SW_RESET)) {
				cout << "Reset: Stand" << endl;
				body->Stand();
				sleepMs(BUTTON_POLL_MS);
				continue;
			}

			float x, y;
			const char *name;
			readStandInInput(pio, &x, &y, &name);
			cout << "Step " << ++steps << ": " << name << endl;
			body->Step(x, y);
		}
		sleepMs(BUTTON_POLL_MS);
	}

	body->Stand();
	delete body;	// disables all 18 PWM outputs
	delete pio;
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}
