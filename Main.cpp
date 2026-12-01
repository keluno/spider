/**
 * @file   Main.cpp
 * @brief  Coordinated movement of one Spider robot leg
 *
 * Asks which leg (0-5) to control, waits for KEY0, then repeats a stepping
 * cycle on that leg: lift, swing forward, lower, sweep back.
 */

#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <string.h>
#include <time.h>
#include <iostream>
#include "MMap.h"
#include "Motor.h"
#include "LEDControl.h"
#include "SpiderLeg.h"

using namespace std;

static const int    LEG_SPEED  = 60;       // abstract speed 0-100; not full power
static const int    NUM_STEPS  = 3;        // stepping cycles to perform
static const float  LIFT_KNEE  = 35.0f;    // degrees to raise the knee
static const float  LIFT_ANKLE = 20.0f;    // degrees to raise the ankle
static const float  HIP_SWING  = 25.0f;    // degrees of hip travel, forward (+) and back (-)
static const useconds_t POLL_US = 1000;

// Block until all 3 joints finish their current move
static void waitForLeg(SpiderLeg *leg) {
	while (!leg->IsReady()) {
		usleep(POLL_US);
	}
}

int main(int argc, char *argv[]){

	cout << "\nProgram Starting...!" << endl; 

	// Select the leg at run time. Table 1 lists each leg's motor IDs consecutively as hip, knee, ankle
	// (leg 0 = right front, 1 = right middle, 2 = right back, 3 = left front, 4 = left middle, 5 = left back)
	int leg_num = -1;
	cout << "Enter leg number (0-5): ";
	if (!(cin >> leg_num) || leg_num < 0 || leg_num > 5) {
		cout << "Invalid leg number. Terminating..." << endl;
		return 1;
	}
	int hipID = leg_num * 3;

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	SpiderLeg *leg = new SpiderLeg(m_map, hipID, hipID + 1, hipID + 2);

	for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
		leg->SetSpeed((SpiderLeg::JOINT_ID)j, LEG_SPEED);
	}

	cout << "Hold the spider, then press KEY0 to start." << endl;
	while (!pio->ReadButton(0)) {
		usleep(10000);
	}

	// Angles use the left-side convention (positive = forward/up); Motor::Move negates for right legs
	for (int step = 0; step < NUM_STEPS; step++) {
		cout << "Step " << step + 1 << " of " << NUM_STEPS << endl;

		// Lift the foot: knee and ankle together
		leg->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
		leg->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
		waitForLeg(leg);

		// Swing forward while the foot is off the ground
		leg->MoveJoint(SpiderLeg::Hip, HIP_SWING);
		waitForLeg(leg);

		// Lower the foot
		leg->MoveJoint(SpiderLeg::Knee, 0.0f);
		leg->MoveJoint(SpiderLeg::Ankle, 0.0f);
		waitForLeg(leg);

		// Sweep back with the foot down
		leg->MoveJoint(SpiderLeg::Hip, -HIP_SWING);
		waitForLeg(leg);
	}

	leg->Reset();
	waitForLeg(leg);

	// delete dynamic objects
	delete leg;
	delete pio;		
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}	