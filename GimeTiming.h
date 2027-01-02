#pragma once
/*
Copyright 2025 by the VCC Project Contributors.
This file is part of VCC (Virtual Color Computer).

    VCC (Virtual Color Computer) is free software: you can redistribute it
    and/or modify it under the terms of the GNU General Public License as
    published by the Free Software Foundation, either version 3 of the
    License, or (at your option) any later version.

    VCC (Virtual Color Computer) is distributed in the hope that it will be
    useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License along
    with VCC (Virtual Color Computer). If not, see
    <http://www.gnu.org/licenses/>.
*/

// When things happen inside the GIME: where on a line, on which line of a
// frame. Nothing here runs or draws anything, or reads a register: the event
// code in coco3.cpp and the renderer ask it, with the settings of the moment.
//
// Sources: "die" is the 1986 chip read from Sean Riddle, Erik Gavriluk and
// Roger Taylor's photographs, "measured" is upstream's work on real machines.
// tests/gimetiming.sh checks the frame against the gates of the die.

#include <initializer_list>

namespace GimeTiming
{

// ---- Along a line ----
//
// Clocks of 14.318 MHz, one per pixel of a 640 wide mode, from the hsync
// fall. The GIME counts in eights of them, 114 to a line (die).
constexpr int CountClocks = 8;
constexpr int LineClocks = 114 * CountClocks;

// Hsync is low for 10 counts on the 1986 (die), 9 on the 1987 (measured).
// Both use 10 here.
constexpr int HsyncRise = 10 * CountClocks;

// The picture: 640 pixels wide, or 512 in the middle (measured).
constexpr int LeftEdge(bool wide) { return wide ? 185 : 247; }
constexpr int RightEdge(bool wide) { return LeftEdge(wide) + (wide ? 640 : 512); }

// The left border ends one count before the picture (measured).
constexpr int LeftBorderEnd(bool wide) { return LeftEdge(wide) - CountClocks; }

// Where in a drawn line, counted in dots of 640 from the left of the window, a
// colour written to a register shows: this long after the middle of the write's
// CPU cycle, where E rises (the 1986 and 1987 dies, both speeds). A palette
// register is a dot later than the border's.
// The GIME sends horizontal sync through two flip-flops on the clock of the
// picture's dots, 1 to 8 of ours. The later the sync, the further left all else
// shows. Luc Dion photographed it on a 1986 and a 1987. (The CPU should see sync
// later too, which is not measured and not done here.)
constexpr int BorderDot(int dotWidth) { return -187 + 4 - 2 * dotWidth; }
constexpr int PaletteDot(int dotWidth) { return BorderDot(dotWidth) + 1; }

// The width of the picture's dots, in dots of 640 (the gates of both dies). In
// CoCo 1/2 modes hres1 is for rows of 32 bytes, not 16, and cres for two bits a dot.
constexpr int DotWidth(bool coco3, bool graphics, bool hres2, bool hres1, int cres)
{
	if (!graphics) return hres2 ? 1 : 2;
	const int bytes = (hres2 ? 4 : 1) * (hres1 ? 2 : 1);	// 1, 2, 4 or 8 times 16 or 20
	if (cres & 2) return hres2 ? (hres1 ? 2 : 4) : 8;
	if (cres) return bytes == 8 ? 1 : bytes == 4 ? 2 : bytes == 2 ? 4 : 8;
	return bytes == 4 ? 1 : bytes == 2 ? 2 : bytes == 1 ? 4 : 8;
}

// ---- What the CPU sees ----
//
// The CPU samples its interrupt pins as Q falls, three quarters into a cycle, and
// acts at the start of the cycle after the next. An edge later in the cycle than
// that is seen a cycle later (the 6809 data sheet; Greg Miller's mc6809).
constexpr double SampleInCycle = 0.75;
constexpr int CyclesToAct = 2;

// So it counts where in a cycle an edge comes. The clocks above are right for the
// picture and for polled flags, but some are up to 14 off the place the edge has
// among the CPU's cycles, counted as here from a line's start. These are what to
// add, from the simulated dies of both chips, all at both speeds. A PIA takes a
// few clocks more to pass its edge on: only 3 (0.2 us) suits GIMESCOR's reads of
// $FF02 and horizontal sync on both chips at both speeds; 2 and 4 don't.
constexpr double PiaDelay = 3;

// Horizontal sync, which clocks the timer too. In the wider dots of some modes it
// comes after Q falls.
constexpr double HsyncAtCpu(int dotWidth, bool gime87) { return 2 * dotWidth - 1.5 + (gime87 ? 8 : 0); }
constexpr double HsyncRiseAtCpu(int dotWidth) { return 2 * dotWidth - 1.5; }

// The horizontal border interrupt, after HborderClock: at the same place on both.
constexpr double HborderAtCpu(bool gime87) { return gime87 ? 8.5 : 3.5; }

// Field sync, as a clock of its line. It does not move with the mode. The vertical
// border is 2 clocks sooner (measured on the 1987, assumed on the 1986).
constexpr double FieldSyncAtCpu(bool wide, bool gime87) { return gime87 ? 147.5 : wide ? 163.5 : 227.5; }
constexpr double VborderAtCpu(bool wide, bool gime87) { return FieldSyncAtCpu(wide, gime87) - 2; }

// The timer on its 3.58 MHz clock: a clock after a multiple of 4. Which multiple
// isn't known here; nothing tested tells them apart.
constexpr double FastTimerAtCpu = 1;

// A horizontal offset counts for the line if its write ends this long before
// the picture: one count (measured on the die).
// The 1987 takes it 10 to 18 before.
constexpr int HoffsetLead = CountClocks;
constexpr int HoffsetLead87 = 12;

// Whether a row of the picture is over is decided in the next line: on the 1986
// by the strobe that starts the picture (die), on the 1987 sooner and at the same
// place in all modes. A write counts if it has ended by then. tests/rowstep.sh on
// the simulated dies of both, at both speeds, leaves 4 clocks either way.
constexpr int RowStepClock(bool wide, bool gime87) { return gime87 ? 140 : wide ? 164 : 228; }

// Where field sync falls and rises, and the vertical border interrupt comes,
// in their lines. Hres is $FF99 bits 4-2, with bit 0 clear in CoCo 1/2 modes
// (measured).
constexpr int FieldSyncClock(int hres, bool graphics)
{
	constexpr int clocks[] = { 225, 221, 161, 157, 227, 227, 163, 163 };
	return clocks[(hres >> 2) * 4 + (hres & 1) * 2 + (graphics ? 1 : 0)];
}

// On the 1987 field sync does not move against the CPU clock, and horizontal
// sync does, with the mode. Here lines start with horizontal sync at 0 and the
// CPU's cycles do too, so it is the horizontal border interrupt that carries
// the difference: 160 clocks before the sync, or 96 when the picture is wide,
// and later by the two flip-flops on the clock of the dots. (Daniel Spears,
// GPHASE and GCOCO; by the width of the dots, not the length of a row, in the
// gates of both dies.) On the 1986 sync itself comes a count sooner, so the
// interrupt is nearer to it. Field sync comes 131 clocks after the CPU cycle
// that horizontal sync falls just before; here that is one cycle on, at 8 or
// 16, so anything from 144 to 151 suits both speeds. Craig Allsop's CT3 expects
// the same: 5 cycles sooner than on a 1986, at 0.89 MHz.
constexpr int FieldSyncClock87 = 147;
constexpr int HborderClock(int dotWidth, bool wide, bool gime87)
{
	return LineClocks - (wide ? 96 : 160) + 2 * dotWidth - 2 + (gime87 ? 0 : 5);
}
constexpr int EarliestFieldSync = 147;	// the 1987, always

// How long before the end of its cycle a read of the PIA must have had the
// field sync to see its flag, and how long to clear it: one that comes later
// stays set, and its interrupt comes after all. A plain load at 0.89 MHz clears
// what it sees. Anything from 8 to 13 and from 24 to 30 gives what Luc Dion's
// GIMESCOR has from a real CoCo 3 with a 6809; why TST and ROL need so much
// longer isn't known.
constexpr int FlagSeenClocks = 10;
constexpr int FlagClearedClocks = 27;

// The same for horizontal sync, but from where it comes at the PIA (HsyncAtCpu and
// PiaDelay): 10 clocks less the 4 that field sync is later than its clock above.
// With the interrupt off, reading clears whatever it could see. On two real 1987s
// at 1.79 MHz a load that ends 24 clocks into the line clears the flag in dots of
// 1, 2 and 4 and not of 8 (tests/guest/edges.asm), so -1 to 6 suits here.
constexpr double HsyncFlagClocks = FlagSeenClocks - 4;

// ---- Down a frame ----
//
// Lines are numbered from the one field sync falls in. That is the last count
// of the GIME's line counter, 261 or 312. Then it is 0 for two lines, so
// everything after that is two lines further on than its count (die).
constexpr int FieldSyncLines = 4;		// field sync is low this long
constexpr int FrameLines(bool hz50) { return hz50 ? 314 : 263; }

// Is this line, counted on past the shortest frame, the first of the next one?
// The gate that ends a frame looks only at the bits set in the last count
// (die). So with 50 Hz switched off below the last line of a 60 Hz frame, the
// frame ends at the next count that has them.
constexpr bool FrameEnds(int line, bool hz50)
{
	const int last = FrameLines(hz50) - 2, count = line - 2;
	return line >= FrameLines(false) && (count & last) == last;
}

// The line after `line` on which the next frame begins.
constexpr int NextFrameEnd(int line, bool hz50)
{
	// No frame ends before the shortest one does.
	if (line < FrameLines(false) - 1)
		line = FrameLines(false) - 1;
	do
		++line;
	while (!FrameEnds(line, hz50));
	return line;
}

// A frame of 50 Hz has 27 more lines above the picture (Daniel Spears, GVPOS).
constexpr int ExtraTopLines(bool hz50) { return hz50 ? 27 : 0; }

struct PictureLines
{
	int first;		// first line of the picture
	int end;		// line after the last
};
constexpr PictureLines NoPictureLines = { -1, -1 };

// The picture for a height setting, $FF99 bits 6-5 (die). Setting 2 is
// decoded but not connected: it starts and ends no picture. The GIME-X makes
// it 210 lines.
constexpr PictureLines PictureFor(int height, bool hz50, bool gimeX)
{
	constexpr PictureLines at60[] = { { 43, 235 }, { 41, 240 }, NoPictureLines, { 26, 251 } };
	constexpr PictureLines at50[] = { { 70, 262 }, { 66, 267 }, NoPictureLines, { 53, 278 } };
	if (height == 2 && gimeX && !hz50)
		return { 34, 244 };
	return hz50 ? at50[height] : at60[height];
}

// The screen's start address is taken on the first line of the picture, where
// the vertical border interrupt would be in that line, on the 1986. The 1987
// takes it as field sync rises. Both take the vertical scroll as the 1986 does
// the address. Measured by Luc Dion, in CPU cycles from waking at field sync:
// the last write in time is at 2960 on the 1986, where the first line is 26
// lines (2964 cycles) on, and at 452 on the 1987, field sync being 456 long.

// The latch that says picture or border. It switches the border colour on,
// makes the vertical border interrupt, and keeps the start address loaded.
//
// It changes only on the very line that the setting of the moment names (die,
// and measured on both chips by Luc Dion). A line missed because the setting
// changed is missed for the whole frame: the picture, or the border, goes on
// through field sync and into the next one.
class GimeFrame
{
public:
	enum class Edge { None, First, End };

	// A line begins, with this picture setting.
	Edge BeginLine(int line, PictureLines setting)
	{
		if (!mPicture && line == setting.first)
		{
			mPicture = true;
			return Edge::First;
		}
		if (mPicture && line == setting.end)
		{
			mPicture = false;
			return Edge::End;
		}
		return Edge::None;
	}

	bool InPicture() const { return mPicture; }

private:
	bool mPicture = false;	// border, after a reset
};

}
