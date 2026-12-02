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
static const float  STANCE_KNEE = 15.0f;   // resting knee angle once all legs are enabled
static const float  LIFT_KNEE  = 35.0f;    // knee angle with the foot lifted
static const float  LIFT_ANKLE = 20.0f;    // degrees to raise the ankle
static const float  HIP_SWING  = 25.0f;    // degrees of hip travel, forward (+) and back (-)
static const useconds_t POLL_US = 1000;
static const useconds_t LEG_POWERUP_US = 2000000;  // settle time after enabling each leg

// Block until all 3 legs finish their current move
static void waitForLegs(SpiderLeg *leg1, SpiderLeg *leg2, SpiderLeg *leg3) {
	while (!leg1->IsReady() || !leg2->IsReady() || !leg3->IsReady()) {
		usleep(POLL_US);
	}
}

// Set the same speed on all 3 joints of a leg
static void setLegSpeed(SpiderLeg *leg, int speed) {
	for (int joint = 0; joint < SpiderLeg::JOINT_NUM; joint++) {
		leg->SetSpeed((SpiderLeg::JOINT_ID)joint, speed);
	}
}

// Enable one leg, then pause so all 18 servos do not snap to center at the same instant
static SpiderLeg *bringUpLeg(MMap *m_map, const char *name, int hipID) {
	cout << "Enabling " << name << " leg (motors " << hipID << "-" << hipID + 2 << ")..." << endl;
	SpiderLeg *leg = new SpiderLeg(m_map, hipID, hipID + 1, hipID + 2);
	setLegSpeed(leg, LEG_SPEED);
	usleep(LEG_POWERUP_US);
	return leg;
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

	// Lower the foot back to the stance height
	leg1->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
	leg2->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
	leg3->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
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

	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; no PWM register is written until Enter is pressed
	cout << "Hold the spider off the table, then press Enter to enable the servos." << endl;
	cin.ignore(10000, '\n');

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	SpiderLeg *front_left   = bringUpLeg(m_map, "front_left",   0);
	SpiderLeg *middle_left  = bringUpLeg(m_map, "middle_left",  3);
	SpiderLeg *back_left    = bringUpLeg(m_map, "back_left",    6);
	SpiderLeg *front_right  = bringUpLeg(m_map, "front_right",  9);
	SpiderLeg *middle_right = bringUpLeg(m_map, "middle_right", 12);
	SpiderLeg *back_right   = bringUpLeg(m_map, "back_right",   15);

	// With every leg enabled, raise all six knees to the stance angle
	SpiderLeg *legs[] = { front_left, middle_left, back_left, front_right, middle_right, back_right };
	for (int i = 0; i < 6; i++) {
		legs[i]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
	}
	waitForLegs(front_left, middle_left, back_left);
	waitForLegs(front_right, middle_right, back_right);

	int step_num = -1;
	cout << "Enter step number (0-5): ";
	if (!(cin >> step_num) || step_num < 0) {
		cout << "Invalid leg number. Terminating..." << endl;
		return 1;
	}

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