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
static const float  LIFT_KNEE  = 35.0f;    // degrees to raise the knee
static const float  LIFT_ANKLE = 20.0f;    // degrees to raise the ankle
static const float  HIP_SWING  = 25.0f;    // degrees of hip travel, forward (+) and back (-)
static const useconds_t POLL_US = 1000;

// Block until all 3 joints finish their current move
static void waitForLegs(SpiderLeg *leg1, SpiderLeg *leg2, SpiderLeg *leg3) {
	while (!leg1->IsReady() && !leg2->IsReady() && !leg3->IsReady()) {
		usleep(POLL_US);
	}
}

int LegStep(SpiderLeg *leg1, SpiderLeg *leg2, SpiderLeg *leg3) {

	// Lift the foot: knee and ankle together
	leg1->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
	leg2->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
	leg3->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
	leg1->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
	leg2->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
	leg3->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
	waitForLegs(leg1, leg2, leg3);

	// Swing forward while the foot is off the ground
	leg1->MoveJoint(SpiderLeg::Hip, HIP_SWING);
	leg2->MoveJoint(SpiderLeg::Hip, HIP_SWING);
	leg3->MoveJoint(SpiderLeg::Hip, HIP_SWING);
	waitForLegs(leg1, leg2, leg3);

	// Lower the foot
	leg1->MoveJoint(SpiderLeg::Knee, 0.0f);
	leg2->MoveJoint(SpiderLeg::Knee, 0.0f);
	leg3->MoveJoint(SpiderLeg::Knee, 0.0f);
	leg1->MoveJoint(SpiderLeg::Ankle, 0.0f);
	leg2->MoveJoint(SpiderLeg::Ankle, 0.0f);
	leg3->MoveJoint(SpiderLeg::Ankle, 0.0f);
	waitForLegs(leg1, leg2, leg3);

	// Sweep back with the foot down
	leg1->MoveJoint(SpiderLeg::Hip, -HIP_SWING);
	leg2->MoveJoint(SpiderLeg::Hip, -HIP_SWING);
	leg3->MoveJoint(SpiderLeg::Hip, -HIP_SWING);
	waitForLegs(leg1, leg2, leg3);

	return 0;
}

int main(int argc, char *argv[]){

	cout << "\nProgram Starting...!" << endl; 

	// Select the leg at run time. Table 1 lists each leg's motor IDs consecutively as hip, knee, ankle
	// (leg 0 = right front, 1 = right middle, 2 = right back, 3 = left front, 4 = left middle, 5 = left back)
	int step_num = -1;
	cout << "Enter step number (0-5): ";
	if (!(cin >> step_num) || step_num < 0) {
		cout << "Invalid leg number. Terminating..." << endl;
		return 1;
	}

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	SpiderLeg *front_left = new SpiderLeg(m_map, 0, 1, 2);
	front_left->SetSpeed((SpiderLeg::JOINT_ID)0, LEG_SPEED);
	SpiderLeg *middle_left = new SpiderLeg(m_map, 3, 4, 5);
	middle_left->SetSpeed((SpiderLeg::JOINT_ID)1, LEG_SPEED);
	SpiderLeg *back_left = new SpiderLeg(m_map, 6, 7, 8);
	back_left->SetSpeed((SpiderLeg::JOINT_ID)2, LEG_SPEED);
	SpiderLeg *front_right = new SpiderLeg(m_map, 9, 10, 11);
	front_right->SetSpeed((SpiderLeg::JOINT_ID)3, LEG_SPEED);
	SpiderLeg *middle_right = new SpiderLeg(m_map, 12, 13, 14);
	middle_right->SetSpeed((SpiderLeg::JOINT_ID)4, LEG_SPEED);
	SpiderLeg *back_right = new SpiderLeg(m_map, 15, 16, 17);
	back_right->SetSpeed((SpiderLeg::JOINT_ID)5, LEG_SPEED);

	cout << "Hold the spider, then press KEY0 to start." << endl;
	while (!pio->ReadButton(0)) {
		usleep(10000);
	}

	// Angles use the left-side convention (positive = forward/up); Motor::Move negates for right legs
	for (int step = 0; step < step_num; step++) {
		cout << "Step " << step + 1 << " of " << step_num << endl;

		LegStep(front_left, back_left, middle_right);
		waitForLegs(front_left, back_left, middle_right);
		LegStep(front_right, back_right, middle_left);
		waitForLegs(front_right, back_right, middle_left);
	}

	front_left->Reset();
	back_left->Reset();
	middle_right->Reset();
	front_right->Reset();
	back_right->Reset();
	middle_left->Reset();
	waitForLegs(front_left, back_left, middle_right);
	waitForLegs(front_right, back_right, middle_left);

	// delete dynamic objects
	delete front_left;
	delete back_left;
	delete middle_right;
	delete front_right;
	delete back_right;
	delete middle_left;
	delete pio;		
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}	