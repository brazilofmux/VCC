#ifndef __TCC1014GRAPHICS_H__
#define __TCC1014GRAPHICS_H__
/*
Copyright 2015 by Joseph Forgione
This file is part of VCC (Virtual Color Computer).

    VCC (Virtual Color Computer) is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    VCC (Virtual Color Computer) is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with VCC (Virtual Color Computer).  If not, see <http://www.gnu.org/licenses/>.
*/

#include "defines.h"
#include "Event.h"
#include "gimex.h"
#include <vector>

bool CoCoGime87();	// the 1987 GIME, not the 1986 (coco3.cpp)

// Lines above and below the window, by height setting: it is centred on the
// picture. The rest of the frame's geometry is in GimeTiming.h.
static unsigned char TopOffScreenTable[4] = { 11,15,11,11 };
static unsigned char BottomOffScreenTable[4] = { 5,1,5,5 };

struct GimeGpu
{
	using Surface32 = VCC::VideoArray<unsigned int, 640 * 480>;

#if USE_GIME_LINELOG
	template <typename A, typename B> using Pair = std::pair<A, B>;
	template <typename T> using Vector = std::vector<T>;
	using UpdateFunction = std::function<void()>;
#endif
#if USE_NEWTIMING
	using SyncFunction = std::function<void(int)>;

	GimeGpu(SyncFunction hSync, SyncFunction vSync);
	void Close();
#endif
	GimeGpu();

	unsigned int VidMask = 0x1FFFF;
	unsigned char VresIndex = 0;
	unsigned char CC2Offset = 0, CC2VDGMode = 0, CC2VDGPiaMode = 0;
	unsigned short VerticalOffsetRegister = 0;
	unsigned char CompatMode = 0;
	unsigned char MonType = 1;
	unsigned char CC3Vmode = 0, CC3Vres = 0, CC3BoarderColor = 0;
	unsigned char BorderRegister = 0;	// $FF9A, seen in CoCo 3 modes only
	unsigned int StartofVidram = 0, NewStartofVidram = 0;
	unsigned char LinesperScreen = 0;
	unsigned char Bpp = 0;
	unsigned char LinesperRow = 1;
	unsigned short BytesperRow = 32;	// up to 640 with GIME-X extended rows
	unsigned char GraphicsMode = 0;
	unsigned char TextFGColor = 0, TextBGColor = 0;
	unsigned char TextFGPalette = 0, TextBGPalette = 0;
	unsigned char PaletteIndex = 0;
	unsigned short PixelsperLine = 0, VPitch = 32;
	unsigned char Stretch = 0, PixelsperByte = 0;
	unsigned char HorzCenter = 0, VertCenter = 0;
	unsigned char LowerCase = 0, InvertAll = 0, ExtendedText = 1;
	unsigned char HorzOffsetReg = 0;
	unsigned char Hoffset = 0;
	unsigned char NewHoffset = 0;
	unsigned int RowAddress = 0;	// video memory address of the row being drawn
	unsigned int RowLine = 0;		// the GIME's count of lines in that row, 0 to 15
	unsigned char RowCode = 0;		// when a row ends, see RowEnds
	bool RowLowHalf = false;		// this line shows the lower half of blocks
	unsigned char RowScroll = 0;	// $FF9C
	int PictureTop = 0;				// where this frame's picture was begun,
	int PictureLines = 0;			// and its height, once it has ended
	unsigned char UnderlineRow = 0;
	unsigned int BoarderColor32 = 0;
	unsigned short BoarderColor16 = 0;
	unsigned char BoarderColor8 = 0;
	unsigned int DistoOffset = 0;
	bool InVBlank = false;
	bool InHBlank = false;
#if !USE_NEWTIMING
	unsigned char BoarderChange = 3;
#endif
	unsigned char MasterMode = 0;
	unsigned char ColorInvert = 1;
	unsigned char BlinkState = 1;
	unsigned char TopBoarder = 0, BottomBoarder = 0, TopOffScreen = 0, BottomOffScreen = 0;
	bool UserFlipped = false;
	unsigned int last_mmode = 0;
	const char* curr_gmode = "";
	const char* last_gmode = "";
	unsigned char  Palette[16] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };		//Coco 3 6 bit colors
	unsigned char  Palette8Bit[16] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };
	unsigned short Palette16Bit[16] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };	//Color values translated to 16bit 32BIT
	unsigned int   Palette32Bit[16] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };	//Color values translated to 24/32 bits
	// GIME-X: 3 extra (LSB) colour bits per palette entry (R,G,B in bits 2..0)
	unsigned char  PaletteExt[16] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 };
	// GIME-X: 256-colour palette, 9-bit rrrgggbbb and translated 32 bit colours
	unsigned short Palette256[256] = {};
	unsigned int   Palette256_32Bit[256] = {};
	// true while a GIME-X extended graphics mode (256 colour or >160 byte rows) is active
	bool GimeXWideMode = false;

	//This routine gets called every time a software video register get updated.
	void SetupDisplay();
	void ModeUpdate(UpdateFunction func);
	void BeginPictureLine();
	void BeginDrawing();
	void EndDrawing();
	int Pmode4MonType() const;
	void TogBlinkState();

	// Bytes from one row to the next. With HVEN set it is 256 whatever the
	// row holds, attributes included (checked on a real CoCo 3), unless a
	// GIME-X row is longer than that.
	unsigned int RowPitch() const
	{
		return (HorzOffsetReg & 128) && BytesperRow <= 256 ? 256 : VPitch * ExtendedText;
	}

	// To the next row. The GIME's adder isn't exact for every length: rows of 20
	// bytes step by 16, and a carry is lost in rows of 40 on the 1986 and one too
	// many made in rows of 32 on the 1987, both when address bits 3-7 are 11011
	// (dies, and Luc Dion's measurements).
	void NextRow()
	{
		const unsigned int pitch = RowPitch();
		const bool carry = (RowAddress >> 3 & 31) == 27 && !GimeXEnabled();
		RowAddress += pitch == 20 && !GimeXEnabled() ? 16 : pitch;
		if (carry && pitch == 40 && !CoCoGime87())
			RowAddress -= 256;
		if (carry && pitch == 32 && CoCoGime87())
			RowAddress += 256;
	}

	void BeginPicture(int top, unsigned int start, unsigned char scrollReg);

	// The borders need painting, on this frame and the next few.
	void BoarderChanged()
	{
#if !USE_NEWTIMING
		BoarderChange = 3;
#endif
	}

	// Whether a row ends as the count gets here, by the lines per row code of
	// $FF98. The gates look at these bits only (both dies). Code 7 is one row,
	// repeated down the screen.
	bool RowEnds(unsigned int count) const
	{
		switch (RowCode)
		{
		case 0: return true;
		case 1: return (count & 1) != 0;
		case 2: return (count & 2) != 0;
		case 3: return (count & 8) != 0;
		case 4: return (count & 9) == 9;
		case 5: return (count & 10) == 10;
		case 6: return (count & 11) == 11;
		default: return false;
		}
	}

	// Which half of a semigraphics block shows is a latch: a count of 5, 7 or 13
	// sets the lower half and 15 the upper, though the row may end there.
	void CountRowHalf(unsigned int count)
	{
		if (RowCode != 6) return;
		if (count == 15) RowLowHalf = false;
		else if ((count & 5) == 5) RowLowHalf = true;
	}

	// From one line of the picture to the next, as the next one begins: the GIME
	// counts when horizontal sync ends, and looks a little later whether the row is
	// over (GimeTiming::RowStepClock). So a write between the two lines counts, as
	// Sock Master's BOINK needs. Returns whether a new row begins.
	bool NextPictureLine()
	{
		RowLine = (RowLine + 1) & 15;
		CountRowHalf(RowLine);
		// This count alone decides, also after a new code in the middle of a row:
		// so the gates of both dies, and Luc Dion's 1986 and 1987 (ROWTEST's
		// screen 3, 2026-12-24).
		if (!RowEnds(RowLine))
			return false;
		NextRow();
		// A new row starts at 0. In the CoCo 1 and 2 modes it starts at $FF9C, where
		// BASIC leaves 15, so its rows have a line more than the code says.
		RowLine = CompatMode ? RowScroll : 0;
		CountRowHalf(RowLine);
		return true;
	}

	// The same as `count` calls of NextPictureLine, for lines that aren't drawn.
	void NextPictureLines(int count)
	{
		// To the next row, and through one whole row: after that every row is as
		// long, and leaves RowLowHalf the same.
		int lines = 0;		// in the last row
		int rows = 0;
		for (; count > 0 && rows < 2; --count)
		{
			++lines;
			if (NextPictureLine() && ++rows < 2)
				lines = 0;
		}
		if (rows == 2)
		{
			for (int whole = count / lines; whole > 0; --whole)
				NextRow();
			count %= lines;
		}
		while (count-- > 0)
			NextPictureLine();
	}

	void SetVerticalScroll(unsigned char data);

	unsigned int GetYStride(int y, unsigned int pitch)
	{
		return (((y + PictureTop) * 2) * pitch) + HorzCenter - 1;
	}

	unsigned char GetFontRowCC3(unsigned char ch, unsigned int line)
	{
		extern unsigned char cc3Fontdata8x12[];
		if (line > 11) return 0;
		return cc3Fontdata8x12[ch * 12 + line];
	}


	int GetLinesPerScreen() const { return LinesperScreen; }
	int GetBytesPerRow() const;
	int GetGraphicsMode() const;
	unsigned char GetHorizontalBorderSize() const;
	unsigned char SetMonitorType(unsigned char Type);
	unsigned char SetScanLines(unsigned char Lines);
	unsigned int GetStartOfVidram() const;
	unsigned short GetDisplayedPixelsPerLine() const;
	void SetLinesperScreen(unsigned char Lines);
	void FlipArtifacts();
	void GimeInit();
	void GimeReset();
#if !USE_NEWTIMING
	void InvalidateBoarder();
	void SetBoarderChange();
#endif
	void SetCompatMode(unsigned char Register);
	void SetGimeBoarderColor(unsigned char data);
	void LookUpBorder();
	void RepaintBorder();
	void SetGimeHorzOffset(unsigned char data);
	void SetGimePalette(unsigned char palette, unsigned char color);
	// GIME-X palette extensions
	void SetGimePaletteExt(unsigned char palette, unsigned char ext);
	void SetPalette256FromPalette0(unsigned char index);
	void ResetPalette256();
	void SetGimeVdgMode(unsigned char VdgMode);
	void SetGimeVdgMode2(unsigned char Vdgmode2);
	void SetGimeVdgOffset(unsigned char Offset);
	void SetGimeVmode(unsigned char vmode);
	void SetGimeVres(unsigned char vres);
	void SetPaletteType();
	void SetVerticalOffsetRegister(unsigned short Register);
	void SetVideoBank(unsigned char data);
	void SetVidMask(unsigned int data);
	bool CopyPalette(const GimeGpu& other);
	void SetDefaultPalette();

	void DrawTopBoarder8(SystemState* DTState);
	void DrawTopBoarder16(SystemState* DTState);
	void DrawTopBoarder24(SystemState* /*DTState*/);
	void DrawTopBoarder32(SystemState* DTState);

	void DrawBottomBoarder8(SystemState* DTState);
	void DrawBottomBoarder16(SystemState* DTState);
	void DrawBottomBoarder24(SystemState* DTState);
	void DrawBottomBoarder32(SystemState* DTState);

	void UpdateScreen8(SystemState* US8State);
	void UpdateScreen16(SystemState* USState16);
	void UpdateScreen24(SystemState* /*USState24*/);
	void UpdateScreen32(SystemState* USState32);
	void DrawOddLine(unsigned char* buffer, Surface32& surface, unsigned int start, unsigned int YStride, long Xpitch, bool ScanLines);
	void UpdateScreen32To(unsigned char* buffer, unsigned int* surface, int lineCounter, int surfacePitch, bool scanLines);

#if USE_GIME_LINELOG
	void SetupColorSet(unsigned char set);

	// push a change into the line history
	void PushLineUpdate(UpdateFunction func);
	// a change of colour, which shows from an exact dot on
	void PushColorUpdate(int dot, UpdateFunction func);
#endif
#if USE_GIME_LINELOG && !USE_NEWTIMING
	// log changes while lines are drawn, see coco3.cpp
	void BeginLineLog();
	void LatchHoffset();
	void NextLineLog();
	void EndLineLog();
#endif

#if USE_NEWTIMING
	// mark the beginning of a new line ready to capture events
	void BeginCpuLine();

	// finalize the current line
	void EndCpuLine();

	// updates the timer value (on write to $ff94/$ff95)
	void SetTimer(unsigned int time);

	// restart the timer (on write to init1)
	void ResetTimer();

	// true when current frame has completed (for one call, auto resets)
	bool FrameFinished();

	// returns the time from start of the line
	VCC::Event::Clocks GetLineStartClock() { return mCpuLine.LineStartClock; }
#endif

private:
	void RenderNTSCPixel2x2(Surface32 surface32, size_t surfaceDest, int XpitchDest, unsigned int colorIndex, char scanLines);
	void RenderPMODE4NTSC(Surface32 surface32, size_t surfaceDest, int XpitchDest, const unsigned char* cocoSrc, char scanLines);
	// GIME-X extended graphics line (256 colour / wide rows), 32 bit surface
	void RenderGimeXLine32(const unsigned char* buffer, Surface32& surface, unsigned int start, unsigned int yStride, long xpitch, bool scanLines);
	unsigned int PaletteColor32(unsigned char color6, unsigned char ext) const;
	void UpdatePaletteEntry(unsigned char palette);

	static void MakeRGBPalette();
	static void MakeCMPpalette();

#if USE_GIME_LINELOG
	// process changes up to pixel x coordinate
	VCC_FORCEINLINE void ProcessCpuLine(unsigned int pixelx)
	{
#if USE_NEWTIMING
		if (mCpuLine.Index < mCpuLine.Data.size()) ApplyCpuLine(pixelx);
#else
		if (mCpuLine.Pending) ApplyCpuLine(pixelx);
#endif
	}
	void ApplyCpuLine(unsigned int pixelx);

	// true when the borders need painting on this raster
	bool BoarderDue() const
	{
#if USE_NEWTIMING
		return true;
#else
		return BoarderChange > 0 || !mCpuLine.Data.empty();
#endif
	}

	static auto constexpr CLK_LINE = 912;
#endif

#if USE_NEWTIMING
	void TimerRestart();

	// retrigger timer interrupt after reaching zero
	void TimerRetrigger();

	// issue the timer interrupt, retriggers
	void TimerInterrupt(int delay);

	// decrement the timer counter and set interrupt at zero
	void DecrementTimerAndSet();

	// draw regions (top, active, bottom)
	void DrawTopBorder();
	void DrawActiveArea();
	void DrawBottomBorder();

	// draw single raster line
	void DrawRaster();

	// when hsync/vsync falls
	void VSyncFall();
	void HSyncFall();
	void VBlank();

	// issue hsync/vsync interrupts
	void VSYNC(int level);
	void HSYNC(int level);

	// queue next hsync fall/rise event & gime hsync interrupt
	void HSyncQueueEvents(int offset = 0);

	static auto constexpr VIDEO_LINES = 263;
	static auto constexpr VSYNC_RISE = 4;

	static auto constexpr CLK_HSYNC = 80;
	static auto constexpr CLK_TIMER_IRQ_ISSUE_DELAY = 16; // 3.3
	static auto constexpr CLK_TIMER_IRQ_RESET_DELAY = 8; // 3.4
	static auto constexpr CLK_TIMER_DECR_DELAY = 912 - 16;
	static auto constexpr CLK_VSYNC_RISE = CLK_LINE * VSYNC_RISE;

	using UpdateVector = Vector<Pair<VCC::Event::Clocks, UpdateFunction>>;

	struct CpuLineUpdates
	{
		size_t Index;
		UpdateVector Data;
		VCC::Event::Clocks LineStartClock;
	};

	CpuLineUpdates mCpuLine;	// the line history
	int mClockVSyncFall;		// vsync fall time from last hsync fall
	int mClockHSync;			// hsync (gime)
	int mLeftEdge;				// pixels to left screen edge
	int mRightEdge;				// pixels to right screen edge
	int mLeftDraw;				// offset from real pixel to left screen edge
	size_t mLineCount;			// current line globally
	size_t mTimerCount;			// current timer countdown
	size_t mTimer;				// current timer value in lines
	bool mTimerSet;				// flag if timer interrupt is ready to fire
	bool mFrameFinished;		// flag when frame completed
	bool mImmediate;			// flag when instance is immediate mode
	SyncFunction mHSync;		// called on hsync
	SyncFunction mVSync;		// called on vsync
#elif USE_GIME_LINELOG
	// Same log, timestamped in fractional clocks by CoCoRasterClock
	struct CpuLineUpdates
	{
		size_t Index = 0;
		bool Pending = false;	// Index < Data.size(), tested per character
		Vector<Pair<double, UpdateFunction>> Data;
	};

	CpuLineUpdates mCpuLine;	// the line history
	int mClockVSyncFall = 0;	// vsync fall time from last hsync fall
	int mClockHSync = 0;		// hsync (gime)
	int mLeftEdge = 0;			// pixels to left screen edge
	std::vector<std::pair<double, unsigned char>> mHoffsets;	// written, not yet read by the GIME
	int mRightEdge = 0;			// pixels to right screen edge
	int mLeftDraw = 0;			// offset from real pixel to left screen edge
	bool mImmediate = true;		// changes apply as made, not logged
#endif
#if USE_GIME_LINELOG
	bool mDrawing = false;			// a line is being drawn
	unsigned char mVdgPiaWritten = 0;	// CC2VDGPiaMode, before it applies
	std::vector<UpdateFunction> mModeUpdates;	// waiting to be applied
	bool mCanSplit = false;			// the line can be drawn in two modes
	int mSplitAt = -1;				// where on the line the mode changes

	// The row before the step to this line, for a mode written in time for the
	// step but within the window.
	struct { unsigned int address, line; bool lowHalf; } mRowBefore = {};
	double mRowStepClock = 0;		// 0: no step on this line
	bool mSplitBeforeStep = false;

	// A line on which colours change is drawn with a tag for each palette
	// register and the border in place of its colour. Then the tags are
	// replaced from left to right.
	static constexpr unsigned int ColorTag = 0xA5000000;
	static constexpr int ColorCount = 17;	// the palette and the border
	struct ColorChange { int dot, which; unsigned int color; };
	int mColorsLogged = 0;			// colour changes in the line history
	bool mTagged = false;
	std::vector<ColorChange> mColorChanges;
	unsigned int& ColorOf(int which) { return which < 16 ? Palette32Bit[which] : BoarderColor32; }
	bool CanTag() const;
	int DotWidth() const;

	// The GIME's count of the byte pairs it has read for the line goes on when
	// the mode changes. This is how far it is from a line all in the new mode.
	int mPairsAhead = 0;
	int mSplitClock = 0;			// when the mode changed, in dots of the window
	int PairPeriod() const;
	void CountPairs(int oldPeriod);
	void NoteColors(int dot);
	void ReplaceTags(const unsigned int (&before)[ColorCount], unsigned int* line, unsigned int* second);
#endif
};

//
// notes:
// 3.3 - fast timer delay before issued (mpatdemo)
// 3.4 - slow timer delay after reset when crossing hsync

extern GimeGpu gGimeGpu;

#endif
