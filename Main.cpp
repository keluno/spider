/**
 * @file   Main.cpp
 * @brief  Drive up to the wall with the front sonar, then stop
 *
 * Stands, waits for Enter, then steps forward until the front sonar reads closer
 * than OBSTACLE_CM, and stands still.
 */

#include <iostream>
#include "MMap.h"
#include "Movement.h"
#include "Sonar.h"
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
