/**
 * @file   Main.cpp
 * @brief  Tripod-gait walking for the Spider robot
 *
 * Crouches into a low stance with the left and right legs spread apart, asks
 * how many steps to take, waits for KEY0, then walks with an alternating
 * tripod gait.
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
static const useconds_t POLL_US = 1000;
static const useconds_t LEG_POWERUP_US = 2000000;  // settle time after enabling each leg

// Angles below come from the professor's reference Spider.cpp, which uses the same
// convention as Motor::Move (all joints on motors 0-8, the right legs, are negated).

// ---- Stance (crouched "spider" posture) ----
// Knee up and ankle folded down puts the knee above the hip and the shin angled down to the
// floor, which lowers the body. Raise STANCE_KNEE a little to sit lower.
static const float  STANCE_KNEE  = 45.0f;  // reference: Knee_Down_Base
static const float  STANCE_ANKLE = 45.0f;  // reference: Ankle_Base

// ---- Starting hip spread ----
// Front legs angle back and back legs angle forward, so each side's three legs bunch toward
// the middle and the left and right sides sit slightly apart instead of evenly spaced.
static const float  HIP_SPREAD   = 20.0f;  // reference: HipF_Base = -20, HipB_Base = +20

// ---- Gait ----
static const float  LIFT_KNEE    = 15.0f;  // extra knee raise in the air (reference Knee_Up_Base = 60)
static const float  LIFT_ANKLE   = 0.0f;   // reference keeps the ankle fixed while stepping
static const float  HIP_SWING    = 20.0f;  // hip travel each side of the leg's neutral angle

// A leg plus its neutral hip angle (front: -HIP_SPREAD, middle: 0, back: +HIP_SPREAD)
struct Leg {
	SpiderLeg *leg;
	float      hipNeutral;
};

// A tripod: front + back of one side and middle of the other side
struct Tripod {
	Leg legs[3];
};

// Block until all 3 legs finish their current move
static void waitForLegs(SpiderLeg *leg1, SpiderLeg *leg2, SpiderLeg *leg3) {
	while (!leg1->IsReady() || !leg2->IsReady() || !leg3->IsReady()) {
		usleep(POLL_US);
	}
}

static void waitForTripod(const Tripod &t) {
	waitForLegs(t.legs[0].leg, t.legs[1].leg, t.legs[2].leg);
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

// Raise (true) or plant (false) every foot of a tripod
static void setTripodFeet(const Tripod &t, bool lifted) {
	float knee  = lifted ? STANCE_KNEE  + LIFT_KNEE  : STANCE_KNEE;
	float ankle = lifted ? STANCE_ANKLE + LIFT_ANKLE : STANCE_ANKLE;
	for (int i = 0; i < 3; i++) {
		t.legs[i].leg->MoveJoint(SpiderLeg::Knee,  knee);
		t.legs[i].leg->MoveJoint(SpiderLeg::Ankle, ankle);
	}
}

// Put every hip of a tripod at neutral + offset (positive = forward)
static void setTripodHips(const Tripod &t, float offset) {
	for (int i = 0; i < 3; i++) {
		t.legs[i].leg->MoveJoint(SpiderLeg::Hip, t.legs[i].hipNeutral + offset);
	}
}

/**
 * One tripod-gait step. The swing tripod lifts, then swings forward in the air WHILE the
 * stance tripod pushes back on the floor (this is what moves the body forward), then the
 * swing tripod plants. The stance tripod never leaves the floor, so the body is always on
 * three feet and nothing drags.
 */
static void TripodStep(const Tripod &swing, const Tripod &stance) {
	// 1. Lift the swing tripod
	setTripodFeet(swing, true);
	waitForTripod(swing);

	// 2. Swing forward in the air and push back on the floor at the same time
	setTripodHips(swing,   +HIP_SWING);
	setTripodHips(stance,  -HIP_SWING);
	waitForTripod(swing);
	waitForTripod(stance);

	// 3. Plant the swing tripod
	setTripodFeet(swing, false);
	waitForTripod(swing);
}

// Lift one tripod, bring its hips back to neutral, and plant it again
static void recenterTripod(const Tripod &t) {
	setTripodFeet(t, true);
	waitForTripod(t);
	setTripodHips(t, 0.0f);
	waitForTripod(t);
	setTripodFeet(t, false);
	waitForTripod(t);
}

int main(int argc, char *argv[]){

	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; no PWM register is written until Enter is pressed
	cout << "Hold the spider off the table, then press Enter to enable the servos." << endl;
	cin.ignore(10000, '\n');

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	// Motors 0-8 are the right legs and 9-17 the left legs (Motor.h and the reference agree)
	SpiderLeg *front_right  = bringUpLeg(m_map, "front_right",  0);
	SpiderLeg *middle_right = bringUpLeg(m_map, "middle_right", 3);
	SpiderLeg *back_right   = bringUpLeg(m_map, "back_right",   6);
	SpiderLeg *front_left   = bringUpLeg(m_map, "front_left",   9);
	SpiderLeg *middle_left  = bringUpLeg(m_map, "middle_left",  12);
	SpiderLeg *back_left    = bringUpLeg(m_map, "back_left",    15);

	// Tripod A: front_right, back_right, middle_left. Tripod B: front_left, back_left, middle_right.
	Tripod tripodA = {{ { front_right, -HIP_SPREAD }, { back_right, +HIP_SPREAD }, { middle_left,  0.0f } }};
	Tripod tripodB = {{ { front_left,  -HIP_SPREAD }, { back_left,  +HIP_SPREAD }, { middle_right, 0.0f } }};

	// With every leg enabled, crouch into the starting stance: hips spread, knees up, ankles down
	setTripodHips(tripodA, 0.0f);
	setTripodHips(tripodB, 0.0f);
	setTripodFeet(tripodA, false);
	setTripodFeet(tripodB, false);
	waitForTripod(tripodA);
	waitForTripod(tripodB);

	int step_num = -1;
	cout << "Enter number of steps: ";
	if (!(cin >> step_num) || step_num < 0) {
		cout << "Invalid step count. Terminating..." << endl;
		return 1;
	}

	cout << "Place the spider on the floor, then press KEY0 to start." << endl;
	while (!pio->ReadButton(0)) {
		usleep(10000);
	}

	// Positive = forward/up on both sides; Motor::Move negates the right legs (motors 0-8).
	// One "step" = both tripods take a turn, so every leg moves once.
	for (int step = 0; step < step_num; step++) {
		cout << "Step " << step + 1 << " of " << step_num << endl;
		TripodStep(tripodA, tripodB);
		TripodStep(tripodB, tripodA);
	}

	// Return to the starting stance one tripod at a time so no foot is dragged back to center
	recenterTripod(tripodA);
	recenterTripod(tripodB);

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