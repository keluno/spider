/**
 * @file   Spider.h
 * @brief  Whole-robot control for the Terasic Spider: stand up, walk, turn, follow a path
 *
 * Builds on SpiderLeg/Motor. All angles use one convention on both sides
 * (positive hip = forward, positive knee = up); Motor::Move negates the
 * right legs (motors 0-8) for the hardware.
 */

#ifndef SPIDER_H_
#define SPIDER_H_

#include "MMap.h"
#include "SpiderLeg.h"

class Spider {
public:
	typedef enum {
		LEG_RF = 0,	// motors 0-2
		LEG_RM,		// motors 3-5
		LEG_RB,		// motors 6-8
		LEG_LF,		// motors 9-11
		LEG_LM,		// motors 12-14
		LEG_LB,		// motors 15-17
		LEG_NUM
	} LEG_ID;

	typedef enum {
		TRIPOD1 = 0,	// RF, LM, RB  (Lecture 21 "Tripod B")
		TRIPOD2,		// LF, RM, LB  (Lecture 21 "Tripod R")
		TRIPOD_NUM
	} TRIPOD_ID;

	Spider(MMap *mmio);
	~Spider();

	void Init(void);		// enable the servos one leg at a time
	void Standup(void);		// crouch smoothly into the walking stance
	void TestLegs(void);	// lift and lower each leg in turn

	void MoveForward(void);
	void MoveBackward(void);
	void LeftTurn(void);
	void RightTurn(void);
	void FollowPath(void);	// walk a square and stop

	void Reset(void);		// recenter every hip without dragging any foot
	bool HasFault(void);	// true if any servo stopped responding (stop the program)
	void Sitdown(void);		// reverse of Standup: lower the body and lay the legs flat

private:
	MMap      *m_mmio;
	SpiderLeg *m_szLeg[LEG_NUM];
	float      m_hipOffset[LEG_NUM];	// current hip angle relative to the leg's neutral

	void  WaitReady(void);
	float HipNeutral(int leg);
	void  SetTripodFeet(TRIPOD_ID t, bool lifted);
	void  HalfStep(TRIPOD_ID swing, const float dir[LEG_NUM]);
	void  Step(const float dir[LEG_NUM]);
	void  MoveTripodHips(TRIPOD_ID t, const float dir[LEG_NUM], float amount);
	void  Rotate(bool clockwise);
	void  RecenterTripod(TRIPOD_ID t);
	void  RampTo(const float target[LEG_NUM][SpiderLeg::JOINT_NUM]);
	void  RampAllLegs(float knee, float ankle);
};

#endif /* SPIDER_H_ */
