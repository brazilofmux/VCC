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

// The left border ends, and the horizontal offset is read, one count before
// the picture (measured).
constexpr int LeftBorderEnd(bool wide) { return LeftEdge(wide) - CountClocks; }

// Where field sync falls and rises, and the vertical border interrupt comes,
// in their lines. Hres is $FF99 bits 4-2, with bit 0 clear in CoCo 1/2 modes
// (measured).
constexpr int FieldSyncClock(int hres, bool graphics)
{
	constexpr int clocks[] = { 225, 221, 161, 157, 227, 227, 163, 163 };
	return clocks[(hres >> 2) * 4 + (hres & 1) * 2 + (graphics ? 1 : 0)];
}
constexpr int EarliestFieldSync = 157;

// The timer counts lines two counts before each ends. A register write takes
// a count to reach it, and the fast clock two more (measured).
constexpr int TimerLineClock = LineClocks - 2 * CountClocks;
constexpr int TimerWriteDelay = 1 * CountClocks;
constexpr int TimerFastDelay = 2 * CountClocks;

// ---- Down a frame ----
//
// Lines are numbered from the one field sync falls in. That is the last count
// of the GIME's line counter, 261 or 312. Then it is 0 for two lines, so
// everything after that is two lines further on than its count (die).
constexpr int FieldSyncLines = 4;		// field sync is low this long
constexpr int FrameLines(bool hz50) { return hz50 ? 314 : 263; }

struct PictureLines
{
	int first;		// first line of the picture
	int end;		// line after the last
};

// The picture for a height setting, $FF99 bits 6-5 (die). There is no
// decode for setting 2 at all: see GimeFrame. The GIME-X makes it 210 lines.
constexpr PictureLines PictureFor(int height, bool hz50, bool gimeX)
{
	constexpr PictureLines at60[] = { { 43, 235 }, { 41, 240 }, { 26, 251 }, { 26, 251 } };
	constexpr PictureLines at50[] = { { 70, 262 }, { 66, 267 }, { 53, 278 }, { 53, 278 } };
	if (height == 2 && gimeX && !hz50)
		return { 34, 244 };
	return hz50 ? at50[height] : at60[height];
}

// The next line that some height setting starts or ends the picture on, at
// 60 Hz. A run of lines that nobody draws stops there to look at the setting.
constexpr int NextEdgeLine(int line)
{
	for (int edge : { 26, 34, 41, 43, 235, 240, 244, 251 })
		if (edge > line)
			return edge;
	return FrameLines(false);
}

// The latch that says picture or border. It switches the border colour on,
// makes the vertical border interrupt, and keeps the start address loaded.
//
// VCC against the die: the die compares for equality, so a height changed
// past its line is missed and the latch stays as it was, for setting 2 always.
// Here the picture starts and ends no later than the line for the setting of
// the moment, once a frame, and setting 2 is 225 lines.
class GimeFrame
{
public:
	enum class Edge { None, First, End };

	void Begin()
	{
		mPicture = mDone = false;
	}

	// The next line begins, with this picture setting.
	Edge BeginLine(int line, PictureLines setting)
	{
		if (!mPicture && !mDone && line >= setting.first)
		{
			mPicture = true;
			return Edge::First;
		}
		if (mPicture && line >= setting.end)
		{
			mPicture = false;
			mDone = true;
			return Edge::End;
		}
		return Edge::None;
	}

	bool InPicture() const { return mPicture; }
	bool PictureDone() const { return mDone; }

private:
	bool mPicture = false;
	bool mDone = false;		// the picture has been, this frame
};

}
