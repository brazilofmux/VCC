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
// Latch the interrupt lines
// This done per instruction top of state A (see figure 15, 6809 spec) and also waiting in SYNC
//
static inline void LatchInterrupts()
{
	// One stage: an interrupt is taken after the instruction it arrives
	// in. Slices end on that boundary (coco3.cpp), so no further delay.
	InterruptLatch = InterruptLineOR;
}

//
// Nothing asserted, now or when last latched: the dispatch loop can skip
// the latch and all interrupt checks.
//
static inline bool InterruptsQuiet()
{
	return (InterruptLineOR | InterruptLatch) == 0;
}

//
// An asserted line that the condition codes let through.
//
static inline bool InterruptDeliverable()
{
	return (InterruptLineOR & Bit(INT_NMI)) ||
	       ((InterruptLineOR & Bit(INT_FIRQ)) && !cc[F]) ||
	       ((InterruptLineOR & Bit(INT_IRQ)) && !cc[I]);
}

//
// Cycles the next Exec owes for waking from SYNC or CWAI: two, counted
// from the first cycle boundary after the line was asserted. The sleeping
// CPU gave up its slice at the whole cycle before that.
//
extern bool CoCoPartialCycle();
static int WakeCycles = 0;
static inline void ChargeWake()
{
	WakeCycles = CoCoPartialCycle() ? 3 : 2;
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
}

