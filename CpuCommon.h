#pragma once

//  Copyright 2015 by Joseph Forgion
//  This file is part of VCC (Virtual Color Computer).
//
//  VCC (Virtual Color Computer) is free software: you can redistribute it and/or
//  modify it under the terms of the GNU General Public License as published by
//  the Free Software Foundation, either version 3 of the License, or
//  (at your option) any later version.
//
//  VCC (Virtual Color Computer) is distributed in the hope that it will be
//  useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License along
//  with VCC. If not, see <http://www.gnu.org/licenses/>.
//
//  2025/05/22 - Craig Allsop - Interrupt handling.
//

// no includes here, included by 6809.c, 6309.c

//
// Access cc flags as boolean
//
static inline bool CC(char flag) 
{
	return cc[flag] ? true : false; 
}

//
// Interrupt lines reading from output of the latch
//
static inline bool FIRQ() { return InterruptLatch & Bit(INT_FIRQ) ? true : false; }
static inline bool IRQ() { return InterruptLatch & Bit(INT_IRQ) ? true : false; }
static inline bool NMI() { return InterruptLatch & Bit(INT_NMI) ? true : false; }

//
// The OR of all interrupt lines, maintained incrementally: asserts OR
// their bit in, deasserts recompute (rare). The block dispatch loop
// latches per block, so the reduction loop was hot; this makes the
// latch one store-pair and gives the loop a one-compare quiet gate.
//
static inline void RecomputeInterruptOR()
{
	uint8_t OR = 0;
	for (int is = 0; is < IS_MAX; ++is)
		OR |= InterruptLine[is];
	InterruptLineOR = OR;
}

//
// The CPU acts on an interrupt line two cycles after the start of the cycle the
// edge is in, or three if it comes after the line is sampled, see GimeTiming.h.
// Waking from SYNC takes two more: 4 in all on real 6809s, at both speeds (Luc
// Dion). A line asserted by the program itself is seen at once.
//
extern int CoCoInterruptDelay();
extern bool CoCoInCpuSlice();
static int gLineSeenAt = 0;		// CycleCounter value, this slice
static int gNextLineSeenAt = 0;	// the same for the slice to come

// A line the program clears with the last cycle of a load has already been
// looked at for the end of that instruction: if it was seen by then, the
// interrupt still comes. For the next look only.
static unsigned char InterruptClearedLate = 0;
static int gClearedSeenAt = 0;		// CycleCounter value

static inline void SeeLineLater()
{
	// What was latched and has been cleared since is not this edge. Compiled
	// blocks can follow each other without a new look in between.
	InterruptLatch &= InterruptLineOR;
	const int delay = CoCoInterruptDelay();
	if (CoCoInCpuSlice())
	{
		if (gLineSeenAt < CycleCounter + delay)
			gLineSeenAt = CycleCounter + delay;
	}
	else
		gNextLineSeenAt = delay;
}

// Call before CycleCounter starts again for a new slice.
static inline void BeginInterruptSlice()
{
	gClearedSeenAt -= CycleCounter;
	const int left = gLineSeenAt - CycleCounter;
	gLineSeenAt = left > gNextLineSeenAt ? left : gNextLineSeenAt;
	gNextLineSeenAt = 0;
}

//
// Latch the interrupt lines
// This done per instruction top of state A (see figure 15, 6809 spec) and also waiting in SYNC
//
static inline void LatchInterrupts()
{
	// A line just asserted is not seen yet, see SeeLineLater
	InterruptLatch = CycleCounter < gLineSeenAt ? InterruptLatch & InterruptLineOR : InterruptLineOR;
	if (InterruptClearedLate)
	{
		if (CycleCounter >= gClearedSeenAt)
			InterruptLatch |= InterruptClearedLate;
		InterruptClearedLate = 0;
	}
}

//
// Nothing asserted, now or when last latched: the dispatch loop can skip
// the latch and all interrupt checks.
//
static inline bool InterruptsQuiet()
{
	return (InterruptLineOR | InterruptLatch | InterruptClearedLate) == 0;
}

//
// An asserted line that the condition codes let through.
//
static inline bool InterruptDeliverable()
{
	return InterruptClearedLate || (InterruptLineOR & Bit(INT_NMI)) ||
	       ((InterruptLineOR & Bit(INT_FIRQ)) && !cc[F]) ||
	       ((InterruptLineOR & Bit(INT_IRQ)) && !cc[I]);
}

//
// Cycles the next Exec owes for waking from SYNC or CWAI: two, once the
// line is seen.
//
static int WakeCycles = 0;
static inline void ChargeWake()
{
	WakeCycles = CoCoInterruptDelay() + 2;
}

//
// Clear the nmi interrupt
//
static inline void ClearNMI()
{
	InterruptLine[IS_NMI] &= BitMask(INT_NMI);
	RecomputeInterruptOR();
	LatchInterrupts();
}

//
// Clear state of all interrupt lines
//
static inline void ClearInterrupts()
{
	for (int is = 0; is < IS_MAX; ++is)
		InterruptLine[is] = 0;
	InterruptLineOR = 0;
	InterruptLatch = 0;
	InterruptClearedLate = 0;
}

