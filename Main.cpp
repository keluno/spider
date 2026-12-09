/**
 * @file   Main.cpp
 * @brief  Command menu for the Spider robot
 *
 * Enables the servos, stands up, tests each leg, then reads one-letter
 * commands: f = forward, b = backward, l = turn left, r = turn right,
 * p = walk a square, s = stop. Several letters on one line run in order,
 * so "fff" takes three steps.
 */

#include <iostream>
#include "MMap.h"
#include "Spider.h"

using namespace std;

int main(int argc, char *argv[])
{
	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; no PWM register is written until Enter is pressed
	cout << "Set the spider on the floor (any leg position), then press Enter to enable the servos." << endl;
	cout << "It will lay its legs out flat, then push itself up to stand and test each leg." << endl;
	cin.ignore(10000, '\n');

	MMap *m_map = new MMap();
	Spider *spider = new Spider(m_map);

	// If a servo stops responding, stop instead of carrying on with stuck legs.
	// Deleting the Spider turns every servo output off.
	bool fault = false;

	cout << "Spider Init" << endl;
	spider->Init();
	fault = spider->HasFault();

	if (!fault) {
		cout << "Spider Standup" << endl;
		spider->Standup();
		fault = spider->HasFault();
	}

	if (!fault) {
		cout << "Spider TestLegs" << endl;
		spider->TestLegs();
		fault = spider->HasFault();
	}

	bool done = fault;
	while (!done) {
		char cmd;
		cout << "Enter command (f=forward, b=back, l=left, r=right, p=path, s=stop): ";
		if (!(cin >> cmd)) break;

		switch (cmd) {
			case 'f': cout << "CMD_FORWARD"  << endl; spider->MoveForward();  break;
			case 'b': cout << "CMD_BACKWARD" << endl; spider->MoveBackward(); break;
			case 'l': cout << "CMD_LEFT"     << endl; spider->LeftTurn();     break;
			case 'r': cout << "CMD_RIGHT"    << endl; spider->RightTurn();    break;
			case 'p': cout << "CMD_PATH"     << endl; spider->FollowPath();   break;
			case 's': cout << "CMD_STOP"     << endl; done = true;            break;
			default:  cout << "UNKNOWN COMMAND" << endl;                      break;
		}
		if (spider->HasFault()) {
			fault = true;
			done = true;
		}
	}

	if (fault) {
		cout << "STOPPING: a servo stopped responding (see the ERROR above), so the legs may be" << endl;
		cout << "in the wrong position. Turn the 12 V power off and on, then run the program again." << endl;
	} else {
		cout << "Sitting down" << endl;
		spider->Sitdown();
	}

	delete spider;
	delete m_map;
	cout << "Terminating..." << endl;
	return fault ? 1 : 0;
}
