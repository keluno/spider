/**
 * @file   RangeTest.cpp
 * @brief  Demo part 4: read the FPGA sonar range PIOs through /dev/mem (memory mapping)
 *
 * Standalone, in the style of LedNumber.cpp (Lab 6). Builds on the board with
 *     g++ RangeTest.cpp -o rangetest      then      sudo ./rangetest
 * or from the Makefile with `make rangetest`.
 *
 * How the address is formed:
 *   The lightweight HPS-to-FPGA bridge appears in physical memory at 0xFF200000.
 *   mmap() maps the 64 MB window that starts at LW_BRIDGE_BASE (0xFC000000), so the
 *   bridge is at pBase + (0xFF200000 - 0xFC000000) = pBase + 0x03200000, and each
 *   Platform Designer slave sits at its base address on top of that.
 *
 * Menu: r = read both ranges, c = 5 s of continuous reads, s = stop.
 */

#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <iostream>

using namespace std;

// Same as LedNumber.cpp (and MMap.h)
const unsigned int LW_BRIDGE_BASE    = 0xFC000000;	// physical start of the mapped window
const unsigned int LW_BRIDGE_SPAN    = 0x04000000;	// 64 MB window
const unsigned int LW_REGS_MASK      = 0x03FFFFFF;
const unsigned int LW_FPGASLVS_OFST  = 0xFF200000;	// lightweight bridge

// Platform Designer base addresses of the range PIOs (offsets from the LW bridge)
const unsigned int PIO_RANGE_OFST      = 0x00000180;	// pio_range       (front sonar, handout)
const unsigned int PIO_RANGE_BACK_OFST = 0x000001A0;	// pio_range_back  (back sonar)

const int CONTINUOUS_READS    = 25;
const int CONTINUOUS_GAP_US   = 200000;	// 0.2 s between reads -> 5 s total

/**
 * Read a 32-bit register on the lightweight bridge.
 * @param pBase  address returned by mmap()
 * @param ofst   slave base address from Platform Designer
 */
int RegisterRead(char *pBase, unsigned int ofst)
{
	volatile unsigned int *reg =
		(volatile unsigned int *)(pBase + ((LW_FPGASLVS_OFST + ofst) & LW_REGS_MASK));
	return *reg;
}

/**
 * Range of the front sonar in cm, as the FPGA circuit computed it
 * (echo clock cycles / 2915). Handout signature: int ReadRange(char *pBase).
 */
int ReadRange(char *pBase)
{
	return RegisterRead(pBase, PIO_RANGE_OFST);
}

// Same for the back sonar
int ReadRangeBack(char *pBase)
{
	return RegisterRead(pBase, PIO_RANGE_BACK_OFST);
}

// Open /dev/mem and map the bridge window; returns NULL on failure
char *Initialize(int *fd)
{
	*fd = open("/dev/mem", (O_RDWR | O_SYNC));
	if (*fd == -1) {
		cout << "ERROR: could not open /dev/mem (run with sudo)" << endl;
		return NULL;
	}
	void *virtualBase = mmap(NULL, LW_BRIDGE_SPAN, (PROT_READ | PROT_WRITE),
	                         MAP_SHARED, *fd, LW_BRIDGE_BASE);
	if (virtualBase == MAP_FAILED) {
		cout << "ERROR: mmap() failed" << endl;
		close(*fd);
		return NULL;
	}
	return (char *)virtualBase;
}

void Finalize(char *pBase, int fd)
{
	if (munmap(pBase, LW_BRIDGE_SPAN) != 0) {
		cout << "ERROR: munmap() failed" << endl;
	}
	close(fd);
}

// One line: raw register values. A 0 means the read landed in the 1 ms trigger
// pulse; a few hundred means no echo came back (nothing in range).
void PrintRanges(char *pBase)
{
	cout << "front: " << ReadRange(pBase) << " cm    back: " << ReadRangeBack(pBase) << " cm" << endl;
}

int main()
{
	int fd;
	char *pBase = Initialize(&fd);
	if (pBase == NULL) return 1;

	char cmd = ' ';
	while (cmd != 's') {
		cout << "Enter r = read range, c = continuous (5 s), s = stop: ";
		if (!(cin >> cmd)) break;

		switch (cmd) {
			case 'r':
				PrintRanges(pBase);
				break;
			case 'c':
				for (int i = 0; i < CONTINUOUS_READS; i++) {
					PrintRanges(pBase);
					usleep(CONTINUOUS_GAP_US);
				}
				break;
			case 's':
				break;
			default:
				cout << "Unknown command" << endl;
				break;
		}
	}

	Finalize(pBase, fd);
	cout << "Terminating..." << endl;
	return 0;
}
