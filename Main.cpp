/**
 * @file   Main.cpp
 * @brief  Command menu for the Spider robot (input handling from the walk branch)
 *
 * Stands, then reads one-letter commands from the terminal:
 *   f = step forward, b = step backward, l = turn left, r = turn right,
 *   p = walk a square (forward a few steps, turn left, four times), s = stop.
 * Several letters on one line run in order, so "fff" takes three steps.
 */

#include <iostream>
#include "MMap.h"
#include "Movement.h"

using namespace std;

// Square pattern: SQUARE_SIDE_STEPS forward steps, then a 90 degree left turn, per side
static const int   SQUARE_SIDES      = 4;
static const int   SQUARE_SIDE_STEPS = 4;
static const float SQUARE_TURN_DEG   = -90.0f;	// Rotate(): negative = counterclockwise (left)

static void walkSquare(Movement *body)
{
	for (int side = 0; side < SQUARE_SIDES; side++) {
		cout << "  side " << side + 1 << ": " << SQUARE_SIDE_STEPS << " steps forward" << endl;
		for (int i = 0; i < SQUARE_SIDE_STEPS; i++) {
			body->StepForward();
		}
		cout << "  turn left" << endl;
		body->Rotate(SQUARE_TURN_DEG);	// ends in Stand()
	}
}

int main()
{
	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; the servos are enabled when Movement is created
	cout << "Hold the spider, then press Enter to enable the servos and stand." << endl;
	cin.ignore(10000, '\n');

	MMap *m_map = new MMap();
	if (!m_map->isMapped()) {
		cout << "Memory map failed (run as root). Terminating..." << endl;
		delete m_map;
		return 1;
	}
	Movement *body = new Movement(m_map);
	body->Stand();

	bool done = false;
	while (!done) {
		char cmd;
		cout << "Enter command (f=forward, b=back, l=left, r=right, p=square, s=stop): ";
		if (!(cin >> cmd)) break;

		switch (cmd) {
			case 'f': cout << "CMD_FORWARD"  << endl; body->StepForward();  break;
			case 'b': cout << "CMD_BACKWARD" << endl; body->StepBackward(); break;
			case 'l': cout << "CMD_LEFT"     << endl; body->TurnLeft();     break;
			case 'r': cout << "CMD_RIGHT"    << endl; body->TurnRight();    break;
			case 'p': cout << "CMD_SQUARE"   << endl; walkSquare(body);     break;
			case 's': cout << "CMD_STOP"     << endl; done = true;          break;
			default:  cout << "UNKNOWN COMMAND" << endl;                    break;
		}
	}

	body->Stand();
	delete body;	// disables all 18 PWM outputs
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}
