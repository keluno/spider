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
	cout << "Set the spider on the floor resting on its body. If any legs are folded under it," << endl;
	cout << "spread them out by hand so it lies flat, then press Enter to enable the servos." << endl;
	cout << "It will spread its legs out flat, then push itself up to stand." << endl;
	cin.ignore(10000, '\n');

	MMap *m_map = new MMap();
	Spider *spider = new Spider(m_map);

	cout << "Spider Init" << endl;
	spider->Init();

	cout << "Spider Standup" << endl;
	spider->Standup();

	cout << "Press Enter to test each leg." << endl;
	cin.ignore(10000, '\n');
	spider->TestLegs();

	bool done = false;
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
	}

	cout << "Sitting down" << endl;
	spider->Sitdown();

	delete spider;
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}
