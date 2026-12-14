/**
 * @file   Main.cpp
 * @brief  Drive up to the wall with the front sonar, then stop
 *
 * Stands, waits for Enter, then steps forward until the front sonar reads closer
 * than OBSTACLE_CM, and stands still.
 *
 * The stepper scan head (SonarHead / Stepper) is commented out below: only the
 * front sonar is read, straight from its FPGA PIO. The old command menu
 * (f/b/l/r/p/c/a/s) is kept, commented out, at the bottom of this file.
 */

#include <iostream>
#include <iomanip>
#include <math.h>
#include "MMap.h"
#include "Movement.h"
#include "Sonar.h"
// #include "SonarHead.h"	// stepper scan head disabled
#include "SpiderUtils.h"

using namespace std;

static const float OBSTACLE_CM = 20.0f;	// handout: no forward steps inside 20 cm

// Wall approach
static const int MAX_STEPS       = 60;	// safety cap so it can't walk forever
static const int INVALID_RETRIES = 3;	// re-reads before giving up on a bad reading

static void printRange(const char *name, float cm)
{
	cout << name << ": ";
	if (cm < 0.0f) cout << "--";
	else           cout << (int)cm << " cm";
}

// Front range, re-read up to INVALID_RETRIES times if the reading is invalid.
// Returns SONAR_NO_READING if it never gets a valid one.
static float readFrontCm(Sonar *front)
{
	float cm = front->ReadCm();
	for (int i = 0; i < INVALID_RETRIES && cm < 0.0f; i++) {
		sleepMs(SONAR_PERIOD_MS);
		cm = front->ReadCm();
	}
	return cm;
}

// Step forward until the front sonar sees the wall inside OBSTACLE_CM
static void driveToWall(Movement *body, Sonar *front)
{
	for (int step = 0; step < MAX_STEPS; step++) {
		sleepMs(SONAR_SETTLE_MS);	// body just moved: wait for a fresh measurement
		float cm = readFrontCm(front);
		printRange("front", cm);
		cout << endl;

		if (cm < 0.0f) {
			cout << "No valid sonar reading, stopping." << endl;
			return;
		}
		if (cm < OBSTACLE_CM) {
			cout << "Wall at " << (int)cm << " cm, stopping after " << step << " steps." << endl;
			return;
		}
		body->StepForward();
	}
	cout << "Reached MAX_STEPS (" << MAX_STEPS << ") without seeing a wall, stopping." << endl;
}

int main()
{
	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; the servos are enabled when Movement is created
	cout << "Point the front sonar at the spider's front." << endl;
	cout << "Hold the spider, then press Enter to enable the servos and stand." << endl;
	cin.ignore(10000, '\n');

	MMap *m_map = new MMap();
	if (!m_map->isMapped()) {
		cout << "Memory map failed (run as root). Terminating..." << endl;
		delete m_map;
		return 1;
	}
	Movement *body  = new Movement(m_map);
	Sonar    *front = new Sonar(m_map, SONAR_FRONT_PIO_BASE);
	body->Stand();

	cout << "Set the spider down facing the wall, then press Enter to walk." << endl;
	cin.ignore(10000, '\n');

	driveToWall(body, front);

	body->Stand();
	delete front;
	delete body;	// disables all 18 PWM outputs
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}

/* ===================== Disabled: stepper scan head + command menu =====================

// Closed-loop turn without a gyro (example_control_loop: turn_to)
static const int   TURN_MAX_TRIES = 3;

// Square pattern: SQUARE_SIDE_STEPS forward steps, then a 90 degree left turn, per side
static const int   SQUARE_SIDES      = 4;
static const int   SQUARE_SIDE_STEPS = 4;
static const float SQUARE_TURN_DEG   = -90.0f;	// Rotate(): negative = counterclockwise (left)

static void printRange(const char *name, float cm)
{
	cout << name << ": ";
	if (cm < 0.0f) cout << "--";
	else           cout << (int)cm << " cm";
}

// True (and prints a warning) if the front sonar sees an obstacle inside OBSTACLE_CM
static bool frontBlocked(SonarHead *head)
{
	float cm = head->ReadFront();
	if (cm >= 0.0f && cm < OBSTACLE_CM) {
		cout << "  WARNING: obstacle " << (int)cm << " cm ahead, not stepping forward" << endl;
		return true;
	}
	return false;
}

static bool safeStepForward(Movement *body, SonarHead *head)
{
	if (frontBlocked(head)) return false;
	body->StepForward();
	return true;
}

static void printScan(const float ranges[SCAN_SLOTS])
{
	for (int i = 0; i < SCAN_SLOTS; i++) {
		cout << "  " << setw(4) << (int)scanIndexToDegrees(i, SCAN_SLOT_DEG) << " deg: ";
		if (ranges[i] < 0.0f) cout << "--" << endl;
		else                  cout << (int)ranges[i] << " cm" << endl;
	}
}

// Turn the body by `degrees` (positive = clockwise), using scans to measure the turn.
// `before` is the scan taken at the current heading; it is overwritten.
static void turnTo(Movement *body, SonarHead *head, float degrees, float before[SCAN_SLOTS])
{
	float remaining = degrees;
	for (int t = 0; t < TURN_MAX_TRIES; t++) {
		if (fabsf(remaining) < SCAN_SLOT_DEG) break;	// within one slot: done

		float commanded = body->Rotate(remaining);
		float after[SCAN_SLOTS];
		head->Scan(after);

		float err;
		int k = scanShift(before, after, SCAN_SLOTS, &err);
		if (err < 0.0f) {
			cout << "  too few echoes to measure the turn, trusting open-loop" << endl;
			break;
		}
		float turned = scanIndexToDegrees(k, SCAN_SLOT_DEG);
		cout << "  commanded " << (int)commanded << " deg, measured " << (int)turned
		     << " deg (match error " << (int)err << " cm)" << endl;
		remaining = wrap180(remaining - turned);
		for (int i = 0; i < SCAN_SLOTS; i++) before[i] = after[i];
	}
}

// Scan, pick the most open direction, turn to face it
static void avoid(Movement *body, SonarHead *head)
{
	float ranges[SCAN_SLOTS];
	head->Scan(ranges);
	int best = bestWindowCenter(ranges, SCAN_SLOTS, SCAN_WINDOW);
	float deg = scanIndexToDegrees(best, SCAN_SLOT_DEG);
	cout << "  most open: " << (int)deg << " deg" << endl;
	turnTo(body, head, deg, ranges);
}

static void walkSquare(Movement *body, SonarHead *head)
{
	for (int side = 0; side < SQUARE_SIDES; side++) {
		cout << "  side " << side + 1 << ": " << SQUARE_SIDE_STEPS << " steps forward" << endl;
		for (int i = 0; i < SQUARE_SIDE_STEPS; i++) {
			if (!safeStepForward(body, head)) {
				cout << "  square aborted" << endl;
				body->Stand();
				return;
			}
		}
		cout << "  turn left" << endl;
		body->Rotate(SQUARE_TURN_DEG);	// ends in Stand()
	}
}

int main_menu()
{
	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; the servos are enabled when Movement is created
	cout << "Turn the sonar head so the front sonar faces the spider's front (that is home)." << endl;
	cout << "Hold the spider, then press Enter to enable the servos and stand." << endl;
	cin.ignore(10000, '\n');

	MMap *m_map = new MMap();
	if (!m_map->isMapped()) {
		cout << "Memory map failed (run as root). Terminating..." << endl;
		delete m_map;
		return 1;
	}
	Movement *body = new Movement(m_map);
	SonarHead *head = new SonarHead(m_map);	// same memory map: all PIOs sit on the LW bridge
	body->Stand();

	bool done = false;
	while (!done) {
		char cmd;
		printRange("front", head->ReadFront());
		printRange("   back", head->ReadBack());
		cout << endl;
		cout << "Enter command (f=forward, b=back, l=left, r=right, p=square, c=scan, a=avoid, s=stop): ";
		if (!(cin >> cmd)) break;

		switch (cmd) {
			case 'f': cout << "CMD_FORWARD"  << endl; safeStepForward(body, head); break;
			case 'b': cout << "CMD_BACKWARD" << endl; body->StepBackward(); break;
			case 'l': cout << "CMD_LEFT"     << endl; body->TurnLeft();     break;
			case 'r': cout << "CMD_RIGHT"    << endl; body->TurnRight();    break;
			case 'p': cout << "CMD_SQUARE"   << endl; walkSquare(body, head); break;
			case 'c': {
				cout << "CMD_SCAN" << endl;
				float ranges[SCAN_SLOTS];
				head->Scan(ranges);
				printScan(ranges);
				break;
			}
			case 'a': cout << "CMD_AVOID"    << endl; avoid(body, head);    break;
			case 's': cout << "CMD_STOP"     << endl; done = true;          break;
			default:  cout << "UNKNOWN COMMAND" << endl;                    break;
		}
	}

	body->Stand();
	delete head;	// sonar head back home, stepper coils off
	delete body;	// disables all 18 PWM outputs
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}

===================== end of disabled code ===================== */
