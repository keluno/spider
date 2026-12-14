/**
 * @file   Main.cpp
 * @brief  Command menu for the Spider robot (input handling from the walk branch)
 *
 * Stands, then reads one-letter commands from the terminal:
 *   f = step forward, b = step backward, l = turn left, r = turn right,
 *   p = walk a square (forward a few steps, turn left, four times),
 *   c = sonar scan (print all 24 ranges), a = avoid (scan, turn toward open space),
 *   w = wander: walk forward on its own; on an obstacle inside OBSTACLE_CM stop,
 *       back up, scan, turn toward open space and keep going (KEY0 ends it),
 *   s = stop.
 * Several letters on one line run in order, so "fff" takes three steps.
 * Both ranges print before every prompt; forward steps are refused when the front
 * sonar sees something closer than OBSTACLE_CM.
 */

#include <iostream>
#include <iomanip>
#include <math.h>
#include "MMap.h"
#include "Movement.h"
#include "SonarHead.h"
#include "SpiderUtils.h"

using namespace std;

static const float OBSTACLE_CM = 20.0f;	// handout: no forward steps inside 20 cm

// Closed-loop turn without a gyro (example_control_loop: turn_to)
static const int   TURN_MAX_TRIES = 3;

// Square pattern: SQUARE_SIDE_STEPS forward steps, then a 90 degree left turn, per side
static const int   SQUARE_SIDES      = 4;
static const int   SQUARE_SIDE_STEPS = 4;
static const float SQUARE_TURN_DEG   = -90.0f;	// Rotate(): negative = counterclockwise (left)

// Wander mode (handout example 2)
static const int   WANDER_MAX_STEPS   = 100;	// safety stop if KEY0 is never pressed
static const int   WANDER_BACKUP_STEPS = 2;		// steps backward after seeing an obstacle
static const float WANDER_BLOCKED_DEG = 45.0f;	// never pick a new heading within this of the blocked front

// KEY0 edge-capture register of button_pio (Altera PIO register 3). A press during a
// step is remembered here, so the button does not have to be held until the step ends.
static const unsigned int KEY_EDGE_OFST = BUTTON_PIO_BASE + 3 * 4;
static const int          KEY0_MASK     = 0x1;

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

// Clear any KEY0 press captured before now
static void clearKey0(MMap *mmio)
{
	mmio->RegisterWrite(KEY_EDGE_OFST, KEY0_MASK);
}

// True if KEY0 was pressed since the last clearKey0()
static bool key0Pressed(MMap *mmio)
{
	return (mmio->RegisterRead(KEY_EDGE_OFST) & KEY0_MASK) != 0;
}

// Back up, but not into something the back sonar can see
static void backUp(Movement *body, SonarHead *head)
{
	for (int i = 0; i < WANDER_BACKUP_STEPS; i++) {
		float back = head->ReadBack();
		if (back >= 0.0f && back < OBSTACLE_CM) {
			cout << "  back sonar: " << (int)back << " cm behind, not backing up further" << endl;
			return;
		}
		cout << "  backing up" << endl;
		body->StepBackward();
	}
}

// Scan and turn toward the most open direction that is not the blocked front
static void turnAwayFromObstacle(Movement *body, SonarHead *head)
{
	float ranges[SCAN_SLOTS];
	head->Scan(ranges);

	// Hide the slots around the front so the pick is a real change of heading
	float candidates[SCAN_SLOTS];
	for (int i = 0; i < SCAN_SLOTS; i++) {
		float deg = scanIndexToDegrees(i, SCAN_SLOT_DEG);
		candidates[i] = (fabsf(deg) <= WANDER_BLOCKED_DEG) ? 0.0f : ranges[i];
	}
	int best = bestWindowCenter(candidates, SCAN_SLOTS, SCAN_WINDOW);
	float deg = scanIndexToDegrees(best, SCAN_SLOT_DEG);
	if (fabsf(deg) <= WANDER_BLOCKED_DEG) deg = 180.0f;	// no echoes anywhere: tie fell on the front, turn around
	cout << "  turning toward " << (int)deg << " deg (most open)" << endl;
	turnTo(body, head, deg, ranges);
}

// Handout example 2: walk forward continuously; on an obstacle closer than
// OBSTACLE_CM stop, back up, turn and continue. Ends on KEY0 or WANDER_MAX_STEPS.
static void wander(MMap *mmio, Movement *body, SonarHead *head)
{
	cout << "  wandering: press KEY0 to stop" << endl;
	clearKey0(mmio);
	for (int step = 0; step < WANDER_MAX_STEPS; step++) {
		if (key0Pressed(mmio)) {
			cout << "  KEY0 pressed" << endl;
			break;
		}
		float front = head->ReadFront();
		if (front >= 0.0f && front < OBSTACLE_CM) {
			cout << "  obstacle " << (int)front << " cm ahead: stop" << endl;
			body->Stand();
			backUp(body, head);
			turnAwayFromObstacle(body, head);
			continue;
		}
		body->StepForward();
	}
	clearKey0(mmio);
	body->Stand();
	cout << "  wander finished" << endl;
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

int main()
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
		cout << "Enter command (f=forward, b=back, l=left, r=right, p=square, c=scan, a=avoid, w=wander, s=stop): ";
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
			case 'w': cout << "CMD_WANDER"   << endl; wander(m_map, body, head); break;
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
