/**
 * @file   Spider.h
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Whole-body control of the Terasic Spider: 6 legs, tripod gait
 *
 * Contains a Spider class that owns the 6 SpiderLeg objects and provides the
 * one-step motion algorithm, the smallest turning step, and rotate_to.
 */

#ifndef SPIDER_H_
#define SPIDER_H_

#include "MMap.h"
#include "SpiderLeg.h"

/*
*	Class Spider
*/
class Spider {
public:
	// Legs in motor order: leg i uses motors 3i (hip), 3i+1 (knee), 3i+2 (ankle)
	typedef enum {
		RightFront = 0,
		RightMiddle,
		RightBack,
		LeftFront,
		LeftMiddle,
		LeftBack,
		LEG_NUM
	} LEG_ID;

private:
	SpiderLeg *m_legs[LEG_NUM];
	float m_heading;	// estimated heading in degrees, clockwise positive

	void WaitForLegs(const int *group, int count);
	void TripodStep(const int *group, const float *hipSwing);

public:
	Spider(MMap* mmio);
	~Spider();

	void Stand(void);
	void Reset(void);
	void Step(float forward, float turn);	// one-step motion algorithm
	void TurnStep(int direction);			// smallest possible rotation
	void RotateTo(float degrees);			// rotate_to: turn by degrees relative to now
	float GetHeading(void);
};

#endif /* SPIDER_H_ */
