 /**
 * @file   SpiderLeg.cpp
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   Modified on: 11/23/2026
 * @brief  Process a spider leg with 3 joints: Hip, Knee, and Ankle
 *
 * Contains a SpiderLeg class that provides functions to operate
 * on the various legs on the Terasic Spider robot
 */
#include <cassert>
#include "SpiderLeg.h"

/**
 *  Constructor initializes 3 dynamic motor objects for the Leg
 */
SpiderLeg::SpiderLeg(MMap* mmio, int Joint0_MotorID,int Joint1_MotorID,int Joint2_MotorID,
                     float hipInit, float kneeInit, float ankleInit)
{
	m_szMotor[0] = new Motor(mmio, Joint0_MotorID, hipInit);
	m_szMotor[1] = new Motor(mmio, Joint1_MotorID, kneeInit);
	m_szMotor[2] = new Motor(mmio, Joint2_MotorID, ankleInit);
}

/**
 * Delete the 3 dynamic motor objects for the Leg
 */
SpiderLeg::~SpiderLeg() {
	for(int i=0;i<JOINT_NUM;i++){
		delete m_szMotor[i];
	}
}

/**
 * Reset the 3 joints on the Leg
 */
void SpiderLeg::Reset(void) {
	for (int i = 0; i < JOINT_NUM; i++) {
		m_szMotor[i]->Reset();
	}
}

/**
 * Move the specified joint to the specified angle
 */
void SpiderLeg::MoveJoint(JOINT_ID JointID, float fAngle){
	assert(JointID >= 0 && JointID < JOINT_NUM);
	m_szMotor[JointID]->Move(fAngle);
}

/**
 *  Check if all the joints on the Leg are ready
 */
bool SpiderLeg::IsReady(void){
	// A single joint still moving makes the whole leg not ready
	for (int i = 0; i < JOINT_NUM; i++) {
		if (!m_szMotor[i]->IsReady()) return false;
	}
	return true;
}

/**
 *  Turn on the PWM outputs of the 3 joints
 */
void SpiderLeg::Enable(void){
	for (int i = 0; i < JOINT_NUM; i++) {
		m_szMotor[i]->Enable();
	}
}

/**
 *  Wait for all 3 joints to finish (each with a timeout, see Motor::WaitReady)
 */
bool SpiderLeg::WaitReady(void){
	bool ok = true;
	for (int i = 0; i < JOINT_NUM; i++) {
		if (!m_szMotor[i]->WaitReady()) ok = false;
	}
	return ok;
}

/**
 *  True if any joint of this leg has stopped responding
 */
bool SpiderLeg::HasFault(void){
	for (int i = 0; i < JOINT_NUM; i++) {
		if (m_szMotor[i]->HasFault()) return true;
	}
	return false;
}

/**
 *  Get the angle for the specified joint
 */
float SpiderLeg::GetfAngle(JOINT_ID JointID)
{
	assert(JointID >= 0 && JointID < JOINT_NUM);
	return m_szMotor[JointID]->GetfAngle();
}

/**
 *  Set the speed for the specified joint
 */
void SpiderLeg::SetSpeed(JOINT_ID JointID, int Speed)
{
	assert(JointID >= 0 && JointID < JOINT_NUM);
	m_szMotor[JointID]->SetSpeed(Speed);
}

/**
 *  Return the speed for the specified joint
 */
uint32_t SpiderLeg::GetSpeed(JOINT_ID JointID)
{
	assert(JointID >= 0 && JointID < JOINT_NUM);
	return m_szMotor[JointID]->GetSpeed();
}