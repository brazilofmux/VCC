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

#include <vcc/util/host_services.h>
#include "stdio.h"
#include <math.h>
#include <atomic>
#include <algorithm>
#include <climits>
#include "defines.h"
#include "BuildConfig.h"
#include "tcc1014graphics.h"
#include "tcc1014registers.h"
#include "mc6821.h"
#include "hd6309.h"
#include "mc6809.h"
#include "pakinterface.h"
#include "audio.h"
#include "coco3.h"
#include "throttle.h"
#include "Vcc.h"
#include "Cassette.h"
#include "DirectDrawInterface.h"
#include <vcc/util/logger.h>
#include "keyboard.h"
#include <string>
#include <iostream>
#include "config.h"
#include "tcc1014mmu.h"
#include "EventHeap.h"
#include "GimeTiming.h"
#include "gimex.h"
#include "CommandQueue.h"
#include "Event.h"


#if USE_DEBUG_AUDIOTAPE
#include "IDisplayDebug.h"
const int AudioHistorySize = 900;
struct AudioHistory
{
	char motorState;
	char audioState;
	int inputMin;
	int inputMax;
};
AudioHistory gAudioHistory[AudioHistorySize];
int gAudioHistoryCount = 0;
#endif


//****************************************
	static double SoundInterupt=0;
	static double NanosToSoundSample=SoundInterupt;
	static double NanosToAudioSample = SoundInterupt;
	// A line is exactly 57 slow CPU cycles, 912 GIME clocks. Sound is
	// sampled in these nanoseconds, so they have to be real ones or its
	// pitch is off; the host paces frames to match (FRAMERATE).
	static const double NanosPerLine = NANOSECOND * CLOCKSPERLINE / GIMECLOCK;
	static const double CyclesPerLine = 57;
	static const double NanosPerClock = NanosPerLine / CLOCKSPERLINE;
	// Nanos->cycles conversion factor for the CPUCycle slice loop. Only
	// ApplyClockSpeed changes any input, so it refreshes this cache; the
	// slice loop then pays one multiply instead of two multiplies and a
	// divide per slice.
	static double CyclesPerNano = CyclesPerLine / NanosPerLine;
	static double CycleDrift=0;
	static double CyclesThisLine=0;
	static unsigned int StateSwitch=0;
	unsigned int SoundRate=0;
//*****************************************************
static int MasterTimer=0; 
static unsigned int TimerClockRate=0;
static int TimerCycleCount=0;
static unsigned int UnxlatedTickCounter = 0;
static bool sGime87 = false;	// false = 1986 GIME, true = 1987 GIME
bool CoCoGime87() { return sGime87; }
static double NanosThisLine=0;
static unsigned int AudioBuffer[16384];
static unsigned char CassBuffer[8192];
static unsigned int AudioIndex = 0;
static unsigned int CassIndex = 0;
static unsigned int CassBufferSize = 0;
static int SndEnable=1;
static int OverClock=1;	// CPU speed the current slice runs at
static std::atomic<int> gClockSpeed{1};	// speed asked for, see SetClockSpeed
static unsigned char SoundOutputMode=0;	//Default to Speaker 1= Cassette
static double emulatedCycles;
static unsigned char LastMotorState;

static int AudioFreeBlockCount;

static int clipcycle = 1, cyclewait=2000;
bool codepaste, PasteWithNew = false;
void AudioOut();
void CassOut();
void CassIn();
void (*AudioEvent)()=AudioOut;

//--- Event Heap ---
static EventHeap eventHeap;
static int evtTimerInterrupt = -1;
static int evtAudioSample = -1;
static int evtGimeHsync = -1;
static int evtFieldSync = -1;
static int evtGimeVsync = -1;
static int evtStartAddress = -1;
static bool gFieldSyncLow = false;

// True only while CPUExec runs inside CPUCycle, i.e. while the CPU's live
// cycle count is meaningful relative to the current slice.
static bool gInCpuSlice = false;
// The drift folded into the running slice's budget: after a JIT overshoot
// it is negative, meaning the CPU started this slice that many cycles
// ahead of event-heap time.
static double gSliceDriftIn = 0;
static void OnTimerInterrupt();

static void OnAudioSample()
{
	AudioEvent();
}
void (GimeGpu::*DrawTopBoarder[4])(SystemState *) ={ &GimeGpu::DrawTopBoarder8,&GimeGpu::DrawTopBoarder16,&GimeGpu::DrawTopBoarder24,&GimeGpu::DrawTopBoarder32 };
void (GimeGpu::*DrawBottomBoarder[4])(SystemState *) ={ &GimeGpu::DrawBottomBoarder8,&GimeGpu::DrawBottomBoarder16,&GimeGpu::DrawBottomBoarder24,&GimeGpu::DrawBottomBoarder32 };
void (GimeGpu::*UpdateScreen[4])(SystemState *) ={ &GimeGpu::UpdateScreen8,&GimeGpu::UpdateScreen16,&GimeGpu::UpdateScreen24,&GimeGpu::UpdateScreen32 };
std::string GetClipboardText();
void HLINE();
void VSYNC(unsigned char level);
void HSYNC(unsigned char level);
std::string CvtStrToSC(std::string);

using namespace std;

_inline void CPUCycle(double nanoseconds);


void UpdateAudio();
bool PakTickDemandActive();

// ---------------------------------------------------------------------------
// Scanline bursts: when nothing software-visible needs per-line service
// (no PIA hsync IRQ armed, no cartridge hsync-tick demand, and the
// frame's draw calls are being skipped), the CPU runs a whole run of
// lines as ONE CPUCycle call. That gives the
// block-cache dispatcher a budget of thousands of cycles instead of ~57,
// so large trace blocks run as native thunks instead of falling into
// interpreter replay at every slice seam - measured at 28% of dispatch
// entries on compiled-C workloads before this change.
//
// Correctness is preserved by observation, not by hope:
//  - Everything already event-driven (GIME timer, GIME horizontal
//    interrupt, audio sampling) fires at exact nanosecond deadlines
//    inside CPUCycle regardless of slice length.
//  - The PIA hsync flag and cartridge ticks are materialized ON DEMAND:
//    any guest access to PIA0, the GIME control registers, or a
//    cartridge port calls CoCoLineObserve(), which fires the HSYNC edge
//    triples owed up to the current cycle before the access proceeds.
//  - While the PIA hsync IRQ is armed or a cartridge wants ticks, the
//    edges are heap events instead. A mid-burst change that could start
//    that calls CoCoLineObserveAndCut(): owed edges fire and the CPU slice
//    ends with the instruction, so that CPUCycle's loop can arm the event
//    and run the rest of the slice up to it.
//  - Any edges still owed when the burst call returns fire then.
// Hsync falls at the start of a line and rises 80 clocks later. Edges are
// numbered from the start of the burst: even ones fall, odd ones rise.
static struct
{
	bool   active = false;
	int    linesTotal = 0;     // see CoCoPictureObserve
	bool   shortened = false;  // linesTotal came down while a slice ran
	int    edgesFired = 0;     // carries over: a block can run past the end
	double nanosDone = 0;      // completed CPU slices within the burst
	bool   eventArmed = false; // heap event took over the edges
} gBurst;
static int gFrameLines = 0;		// lines run since the frame began
static int gFrameLinesLast = GimeTiming::FrameLines(false);	// lines in the last whole frame

// Frames a second, as the last one went: 59.69, or 50.00 when the program has
// switched the GIME to 50 Hz.
double CoCoFrameRate()
{
	return GIMECLOCK / (CLOCKSPERLINE * gFrameLinesLast);
}
static int evtBurstLine = -1;

static int CPULiveCycles()
{
	return (EmuState.CpuType == 1) ? HD6309LiveCycles() : MC6809LiveCycles();
}
static void CPUCutSlice()
{
	if (EmuState.CpuType == 1) HD6309CutSlice(); else MC6809CutSlice();
}

static double EdgeNanos(int edge)
{
	static const double hsyncNanos = GimeTiming::HsyncRise * NanosPerClock;
	return (edge >> 1) * NanosPerLine + ((edge & 1) ? hsyncNanos : 0.0);
}

static void FireNextEdge()
{
	if (gBurst.edgesFired++ & 1)
		HSYNC(1);
	else
	{
		HSYNC(0);
		PakTimer();
		UpdateAudio();
	}
}

// Fire every edge numbered below `end`.
static void FireEdgesBefore(int end)
{
	if ((gBurst.edgesFired & 1) && gBurst.edgesFired < end)
		FireNextEdge();
	// Whole lines. Repeating an edge only sets the same PIA flag, unless
	// someone is counting them.
	bool needed = true;
	for (; gBurst.edgesFired + 1 < end; gBurst.edgesFired += 2)
	{
		if (needed)
		{
			HSYNC(0);
			PakTimer();
			HSYNC(1);
			needed = PakTickDemandActive() || EmuState.Debugger.IsTracing();
		}
		UpdateAudio();
	}
	if (gBurst.edgesFired < end)
		FireNextEdge();
}

static bool EdgesWantedOnTime();

static void OnBurstLine()
{
	const int edge = gBurst.edgesFired;
	FireNextEdge();
	if (EdgesWantedOnTime())
		eventHeap.SetRearmDelta(evtBurstLine, EdgeNanos(edge + 1) - EdgeNanos(edge));
	else
	{
		// Nobody needs them on time any more: back to firing on demand.
		eventHeap.SetRearmDelta(evtBurstLine, 0);
		gBurst.eventArmed = false;
	}
}

// Cycles from where the CPU stands to where it sees an interrupt line
// asserted now, see CpuCommon.h. Between slices the fraction of a cycle the
// CPU is short of the event is in CycleDrift, or what it has run past it, if
// negative. Zero inside a slice, unless the time of the edge is known.
bool CoCoInCpuSlice() { return gInCpuSlice; }
static double SliceLiveNanos();
static double gEdgeInSlice = -1;	// time in the slice of the edge being fired, or -1
static double gEdgeLate = 0;	// clocks from the event being fired to the edge at the CPU's pin
int CoCoInterruptDelay()
{
	if (gInCpuSlice && gEdgeInSlice < 0)
		return 0;
	const double drift = gInCpuSlice ? (gEdgeInSlice - SliceLiveNanos()) * CyclesPerNano : CycleDrift;
	// An edge on a boundary belongs to the next cycle, as in CPUCycle: also when
	// the CPU stands on it, after a slice too short to run.
	const double at = drift + 0.001 + gEdgeLate * NanosPerClock * CyclesPerNano;
	const double cycle = floor(at);
	const int delay = (int)cycle + GimeTiming::CyclesToAct + (at - cycle >= GimeTiming::SampleInCycle ? 1 : 0);
	return delay > 0 ? delay : 0;
}

// Cycles a block may run past the end of the slice about to start, at most
// `most`: up to the next interrupt or sync edge, which must not arrive
// late. Other events only need the time to come out right on average, and
// a field sync that interrupts nobody is settled by CoCoLineObserve.
static int gSliceSlack = 0;
int CoCoSliceSlack(int most)
{
	return gSliceSlack < most ? gSliceSlack : most;
}
static void SetSliceSlack(double sliceNanos)
{
	double room = 1e9;
	for (int id : { evtGimeHsync, evtTimerInterrupt, evtFieldSync, evtGimeVsync, evtBurstLine })
	{
		if ((id == evtFieldSync && !PiaFieldSyncIrqArmed(gFieldSyncLow ? 1 : 0)) ||
		    (id == evtGimeVsync && !GimeVsyncIrqArmed()) ||
		    (id == evtBurstLine && !PiaHsyncIrqArmed()))
			continue;
		const ScheduledEvent& e = eventHeap.GetEvent(id);
		if (e.enabled && e.deadline - sliceNanos < room)
			room = e.deadline - sliceNanos;
	}
	const double cycles = room * CyclesPerNano;
	gSliceSlack = cycles > 1000 ? 1000 : cycles > 0 ? (int)cycles : 0;
}

// Event-heap nanoseconds elapsed in the running CPU slice: live cycles
// plus whatever overshoot the slice inherited (see gSliceDriftIn).
static double SliceLiveNanos()
{
	return ((double)CPULiveCycles() - gSliceDriftIn) / CyclesPerNano;
}

// Nanoseconds of guest time elapsed inside the current burst, including
// the live position within the CPU slice now executing.
static double BurstLiveNanos()
{
	return gBurst.nanosDone + SliceLiveNanos();
}

// Position of the running line (or burst of lines) since its raster began
// at the hsync fall: completed CPU slices, plus the phase it started at.
static double gRasterNanos = 0;

// The GIME horizontal interrupt fires at the right edge of the picture, as
// a heap event that runs only while $FF92 or $FF93 enables it. It belongs
// to the GIME, not to the hsync edges, so it does not end scanline bursts.
static double gGimeHsyncEdge = 0;	// edge the pending deadline was set for

static double GimeHsyncEdgeNanos()
{
	return GimeHsyncIrqClock() * NanosPerClock;
}

static void OnGimeHsync()
{
	gEdgeLate = GimeTiming::HborderAtCpu(sGime87);
	GimeAssertHorzInterupt();
	gEdgeLate = 0;
	// Next line, following any change of picture width. FireExpired adds
	// the delta after this returns.
	const double edge = GimeHsyncEdgeNanos();
	eventHeap.SetRearmDelta(evtGimeHsync, NanosPerLine + edge - gGimeHsyncEdge);
	gGimeHsyncEdge = edge;
}

// Aim the event at the next right edge from the current raster position,
// or stop it if nothing is enabled.
static void SyncGimeHsync()
{
	if (!GimeHsyncIrqArmed())
	{
		if (eventHeap.GetEvent(evtGimeHsync).enabled)
			eventHeap.SetEnabled(evtGimeHsync, false);
		return;
	}
	const double live = gInCpuSlice ? SliceLiveNanos() : 0.0;
	gGimeHsyncEdge = GimeHsyncEdgeNanos();
	double wait = gGimeHsyncEdge - fmod(gRasterNanos + live, NanosPerLine);
	if (wait <= 0)
		wait += NanosPerLine;
	eventHeap.SetDeadline(evtGimeHsync, live + wait);
	eventHeap.SetEnabled(evtGimeHsync, true);
}

// $FF92 or $FF93 was written. Leave a running event alone: an edge the
// current block has already run past is still owed, and fires after it.
void CoCoGimeHsyncArm()
{
	if (GimeHsyncIrqArmed() == eventHeap.GetEvent(evtGimeHsync).enabled)
		return;
	SyncGimeHsync();
	if (gInCpuSlice)
		CPUCutSlice();
}

static double AccessNanos();

// Call after a guest write that can change the video mode: the edge to come
// moves with it, on this line if that is still ahead. One the current block has
// already run past stays, as above.
void CoCoGimeHsyncMoved()
{
	const auto& event = eventHeap.GetEvent(evtGimeHsync);
	if (!event.enabled)
		return;
	const double edge = GimeHsyncEdgeNanos();
	const double now = AccessNanos();
	if (edge == gGimeHsyncEdge || event.deadline <= now)
		return;
	eventHeap.SetDeadline(evtGimeHsync, (std::max)(now, event.deadline + edge - gGimeHsyncEdge));
	gGimeHsyncEdge = edge;
	if (gInCpuSlice)
		CPUCutSlice();
}

// Nanoseconds into the CPU slice of the guest access now executing. The live
// cycle count excludes the running instruction, whose access is on its last
// cycle: 4 cycles in for an extended LDA or STA, at most one less for the
// direct and short indexed forms. A 16-bit store writes its second byte a cycle
// after the first.
bool gSecondByte = false;
static double AccessNanos()
{
	const int accessOffset = gSecondByte ? 5 : 4;
	return gInCpuSlice ? SliceLiveNanos() + accessOffset / CyclesPerNano : 0.0;
}

// Clocks (14.318 MHz, one per 640-mode pixel) from the hsync fall to the
// guest access now executing.
double CoCoRasterClock()
{
	return (gRasterNanos + AccessNanos()) / NanosPerClock;
}

// The length of a CPU cycle in the same clocks. An access is on the last cycle
// of its instruction, and a write is done at the end of it.
double CoCoCycleClocks()
{
	return 1 / CyclesPerNano / NanosPerClock;
}

void CoCoTimerObserve();

// Clocks before the end of a read that clears the field sync flag, within which
// the flag is set too late for it. Only the 6809 has been measured. The 6309
// clears what came before the cycle of the read, as it did before that.
static double FlagClearClocks()
{
	if (EmuState.CpuType == 1)
		return CoCoCycleClocks();
	const bool longer = OverClock > 1 || MC6809ReadsBeforeLastCycle();
	return longer ? GimeTiming::FlagClearedClocks : GimeTiming::FlagSeenClocks;
}

// Bring the sync state up to date before a guest access to it. `piaPort` is 0 to
// 3 for a read of that PIA register: $FF00 clears the horizontal sync flag, $FF02
// the one of field sync.
static void MeetGimeVsync();
void CoCoLineObserve(int piaPort)
{
	CoCoTimerObserve();
	double hsync = AccessNanos(), rise = hsync;
	if (gInCpuSlice)
	{
		// The access is the last cycle of a load, see AccessNanos.
		const double end = AccessNanos() + 1 / CyclesPerNano;
		gEdgeInSlice = eventHeap.GetEvent(evtFieldSync).deadline;
		eventHeap.FireIfDue(evtFieldSync, end - (piaPort == 2 ? FlagClearClocks() : GimeTiming::FlagSeenClocks) * NanosPerClock);
		gEdgeInSlice = -1;
		MeetGimeVsync();
		eventHeap.FireIfDue(evtGimeVsync, AccessNanos());
		eventHeap.FireIfDue(evtGimeHsync, AccessNanos());
		if (piaPort >= 0)
		{
			// What takes an interrupt that is on away takes longer, see FlagClearClocks.
			const double more = piaPort == 0 && PiaHsyncIrqArmed() ?
				(std::max)(0.0, FlagClearClocks() - GimeTiming::FlagSeenClocks) : 0;
			const double late = GimeTiming::PiaDelay + GimeTiming::HsyncFlagClocks + more;
			hsync = end - (GimeTiming::HsyncAtCpu(GimeDotWidth(), sGime87) + late) * NanosPerClock;
			rise = end - (GimeTiming::HsyncRiseAtCpu(GimeDotWidth()) + late) * NanosPerClock;
		}
	}
	if (!gBurst.active)
		return;
	if (gBurst.eventArmed)
	{
		if (gInCpuSlice && piaPort >= 0)
			eventHeap.FireIfDue(evtBurstLine, ((gBurst.edgesFired & 1) ? rise : hsync) + 0.001 / CyclesPerNano);
		return;
	}
	// The margin is for an access on the very start of an edge, which has come.
	const double now = gBurst.nanosDone + hsync + 0.001 / CyclesPerNano;
	const double nowRise = gBurst.nanosDone + rise + 0.001 / CyclesPerNano;
	if (EdgeNanos(gBurst.edgesFired) <= ((gBurst.edgesFired & 1) ? nowRise : now))
	{
		const int line = (int)((std::max)(now, 0.0) / NanosPerLine);
		FireEdgesBefore(2 * line + (EdgeNanos(2 * line + 1) <= nowRise ? 2 : 1));
	}
}

// Hand the edges to the heap event, from the next one on.
static void ArmEdgeEvent()
{
	const double live = gInCpuSlice ? SliceLiveNanos() : 0.0;
	const double wait = EdgeNanos(gBurst.edgesFired) - gBurst.nanosDone - live;
	eventHeap.SetDeadline(evtBurstLine, live + wait);
	eventHeap.SetEnabled(evtBurstLine, true);
	gBurst.eventArmed = true;
}

// Cartridge ticks only need to come once a line, and the end of a burst of
// one line sees to that.
static bool EdgesWantedOnTime()
{
	return PiaHsyncIrqArmed() || (PakTickDemandActive() && gBurst.linesTotal > 1);
}

void CoCoLineObserveAndCut()
{
	CoCoTimerObserve();
	if (!gBurst.active)
		return;
	CoCoLineObserve(-1);
	CPUCutSlice();
}

static bool CanBurstLines()
{
	// VCC_NO_BURST: kill switch for A/B measurement and refuge.
	static const bool no_burst = getenv("VCC_NO_BURST") != nullptr;
	return !no_burst && !PiaHsyncIrqArmed() &&
	       !PakTickDemandActive();
}

// Run up to `count` lines, less if the program changes where the picture or
// the frame ends. Returns how many.
static int BurstLines(int count)
{
	gBurst.active = true;
	gBurst.linesTotal = count;
	gBurst.shortened = false;
	gBurst.nanosDone = 0;
	gBurst.eventArmed = false;
	gRasterNanos = 0;
	// Unless someone needs it now, a read finds out whether it has come.
	if (gBurst.edgesFired == 0 && (PiaHsyncIrqArmed() || PakTickDemandActive()))
		FireNextEdge();
	SyncGimeHsync();
	CPUCycle(NanosPerLine * count);
	count = gBurst.linesTotal;
	gBurst.active = false;
	if (gBurst.eventArmed)
		eventHeap.SetEnabled(evtBurstLine, false);
	FireEdgesBefore(2 * count);
	gBurst.edgesFired -= 2 * count;
	gFrameLines += count;
	return count;
}

GimeGpu gGimeGpu;

// The PIA's field sync falls partway through the first line of a frame and
// rises four lines later. The GIME's vertical interrupt has the same place
// in the line after the picture. Where that is depends on the mode, so each
// event is aimed as its line starts. Until then it waits at the earliest it
// can be, so that no block runs past it (SetSliceSlack).
static double gFieldSyncNanos = 0;		// position in the line, as last aimed

// What the GIME has taken for the picture, see GimeTiming.h.
static unsigned int gStartAddress = 0;
static unsigned char gVerticalScroll = 0;

static void OnStartAddress()
{
	if (!sGime87)
		gStartAddress = GimeStartAddress();
	gVerticalScroll = GimeVerticalScroll();
}

// Call before a guest write to what they are taken from.
void CoCoStartAddressObserve()
{
	if (!gInCpuSlice)
		return;
	eventHeap.FireIfDue(evtFieldSync, AccessNanos());
	eventHeap.FireIfDue(evtStartAddress, AccessNanos());
}
static bool gGimeVsyncAimed = false;

// From the registers: the renderer gets a write only as its line is drawn.
static bool Hz50() { return Gime50Hz(); }

// The line on which the next frame begins in place of this one's. Set as the
// frame begins, and again when the program writes the 50 Hz bit.
static int gFrameEnd = GimeTiming::FrameLines(false);

static void OnFieldSync()
{
	gFieldSyncLow = !gFieldSyncLow;
	gEdgeLate = GimeTiming::FieldSyncAtCpu(GimeWidePicture(), sGime87) - GimeFieldSyncClock() + GimeTiming::PiaDelay;
	VSYNC(gFieldSyncLow ? 0 : 1);
	gEdgeLate = 0;
	if (sGime87 && !gFieldSyncLow)
		gStartAddress = GimeStartAddress();
	eventHeap.SetRearmDelta(evtFieldSync, gFieldSyncLow ? GimeTiming::FieldSyncLines * NanosPerLine :
		(gFrameEnd - GimeTiming::FieldSyncLines) * NanosPerLine +
		GimeTiming::EarliestFieldSync * NanosPerClock - gFieldSyncNanos);
}

static void OnGimeVsync()
{
	if (!gGimeVsyncAimed)
		return;
	gEdgeLate = GimeTiming::VborderAtCpu(GimeWidePicture(), sGime87) - GimeFieldSyncClock();
	GimeAssertVertInterupt();
	gEdgeLate = 0;
}

static void ScheduleAt(int id, double nanos)
{
	eventHeap.Arm(id, nanos);
}

static GimeTiming::GimeFrame gFrame;		// picture or border
static int gLastLine = 0;		// line of the frame it was last asked about
static int gEdgeLine = -1;		// line it last changed on, this frame
static int gGimeVsyncLine = -1;	// where the vertical interrupt is expected
static int gGimeVsyncMet = -1;	// line it came on before that line was begun

// First and last line of the picture, as the height is set now.
static GimeTiming::PictureLines PictureSetting()
{
	return GimeTiming::PictureFor(GimeHeightSetting(), Hz50(), GimeXEnabled());
}

// The next line after `line` that the picture or the frame can start or end on,
// as things are set now. CoCoPictureObserve sees to a change of them.
static GimeTiming::PictureLines gPlanned;
static GimeTiming::PictureLines gSettingNow;		// as of the last write
static bool gSettingHeld = false;					// the next line begins with this instead:
static GimeTiming::PictureLines gSettingAtLine;
static int gPlannedFrameEnd = 0;
static int NextEdgeLine(int line)
{
	gPlanned = PictureSetting();
	gPlannedFrameEnd = gFrameEnd;
	int next = gFrameEnd;
	for (int edge : { gPlanned.first, gPlanned.end })
		if (edge > line && edge < next)
			next = edge;
	return next > line ? next : line + 1;
}

static void ExpectGimeVsync(int line, double start = 0);

// Call after a guest write that can move the edges. The burst was planned
// without that, so it ends with this line.
void CoCoPictureObserve()
{
	const GimeTiming::PictureLines before = gSettingNow;
	const GimeTiming::PictureLines now = gSettingNow = PictureSetting();
	if (!gInCpuSlice || !gBurst.active)
		return;
	if (!gSettingHeld && BurstLiveNanos() + 0.001 / CyclesPerNano >= gBurst.linesTotal * NanosPerLine)
	{
		// In a line that has not been begun here: that one starts as set before.
		gSettingHeld = true;
		gSettingAtLine = before;
	}
	const int line = (int)((BurstLiveNanos() + 0.001 / CyclesPerNano) / NanosPerLine);
	// Nothing may run past the vertical interrupt where it is now.
	if (now.end != before.end && !(gSettingHeld && gSettingAtLine.end == gFrameLines + line))
	{
		ExpectGimeVsync(gFrameLines + line, line * NanosPerLine - gBurst.nanosDone);
		CPUCutSlice();
	}
	if (gBurst.linesTotal <= 1)
		return;
	if (now.first == gPlanned.first && now.end == gPlanned.end && gFrameEnd == gPlannedFrameEnd)
		return;
	// No edge was passed so far. Those of the new setting count from here on.
	// The line is the one the instruction began in: what runs past the end of a
	// line still counts for the start of the next, as between bursts.
	// The margin is for one that began on the boundary, see CPUCycle.
	gLastLine = gFrameLines + (std::min)(line, gBurst.linesTotal - 1);
	if (line >= gBurst.linesTotal - 1)
		return;
	gBurst.linesTotal = line + 1;
	gBurst.shortened = true;
	CPUCutSlice();
}

// Keep the waiting vertical interrupt on the line the picture will end on, as
// the height is set now, in `line`, which starts in so many nanoseconds.
static void ExpectGimeVsync(int line, double start)
{
	int end = PictureSetting().end;
	if (end <= line)
		end = -1;
	if (gGimeVsyncAimed || end == gGimeVsyncLine)
		return;
	gGimeVsyncLine = end;
	if (end < 0)
		eventHeap.SetEnabled(evtGimeVsync, false);
	else
		ScheduleAt(evtGimeVsync, start + (end - line) * NanosPerLine + GimeTiming::EarliestFieldSync * NanosPerClock);
}

static void AimFieldSync()
{
	gFrameEnd = GimeTiming::NextFrameEnd(0, Hz50());
	gFieldSyncNanos = GimeFieldSyncClock() * NanosPerClock;
	// A block that ran past the end of the last frame may have met field sync
	// already. It must not fall twice.
	const bool fallen = gFieldSyncLow && eventHeap.GetEvent(evtFieldSync).enabled;
	gFieldSyncLow = fallen;
	ScheduleAt(evtFieldSync, gFieldSyncNanos + (fallen ? GimeTiming::FieldSyncLines * NanosPerLine : 0));

	gGimeVsyncAimed = false;
	gGimeVsyncMet = -1;
	gGimeVsyncLine = -1;
	gLastLine = 0;
	gEdgeLine = -1;
	ExpectGimeVsync(0);
}

// The program wrote the 50 Hz bit. A block can run past the end of the line
// it began in, so it is the place of the write that counts: once the last line
// has ended, so has the frame. (The renderer may not have the bit yet.)
void CoCoFrameRateWritten(bool hz50)
{
	const double clock = gFrameLines * (double)GimeTiming::LineClocks + CoCoRasterClock();
	// The margin is for a write on the boundary, which belongs to the line after.
	const int line = (int)((clock + 0.01) / GimeTiming::LineClocks);
	if (line >= gFrameEnd)
		return;
	const int end = GimeTiming::NextFrameEnd(line, hz50);
	if (end == gFrameEnd)
		return;
	gFrameEnd = end;
	// While field sync is low, or about to fall, its rise sees to the rest.
	if (gFieldSyncLow || line < 1)
		return;
	const double wait = gFrameEnd * (double)GimeTiming::LineClocks + GimeTiming::EarliestFieldSync - clock;
	ScheduleAt(evtFieldSync, AccessNanos() + wait * NanosPerClock);
}

static bool FrameGoesOn(int line)
{
	return line < gFrameEnd;
}

// A block that ran past the end of the last line looked at may have met the end
// of the picture there: then the vertical border begins now, not a read later.
static void MeetGimeVsync()
{
	const int end = (gSettingHeld ? gSettingAtLine : PictureSetting()).end;
	if (gGimeVsyncAimed || !gFrame.InPicture() || end <= gLastLine)
		return;
	const double past = gFrameLines * (double)GimeTiming::LineClocks + CoCoRasterClock() -
		(end * GimeTiming::LineClocks + GimeFieldSyncClock());
	if (past < 0)
		return;
	gGimeVsyncAimed = true;
	gGimeVsyncMet = end;
	ScheduleAt(evtGimeVsync, AccessNanos() - past * NanosPerClock);
}

static void AimGimeVsync(int line)
{
	if (line == gGimeVsyncMet)
		return;
	gGimeVsyncAimed = true;
	ScheduleAt(evtGimeVsync, GimeFieldSyncClock() * NanosPerClock);
}

// A line begins: see whether the picture starts or ends on it.
static GimeTiming::GimeFrame::Edge BeginFrameLine(int line)
{
	const auto edge = gFrame.BeginLine(line, gSettingHeld ? gSettingAtLine : PictureSetting());
	gSettingHeld = false;
	gLastLine = line;
	if (edge != GimeTiming::GimeFrame::Edge::None)
		gEdgeLine = line;
	if (edge == GimeTiming::GimeFrame::Edge::End)
		AimGimeVsync(line);		// here, at the end of the picture
	else
		ExpectGimeVsync(line);
	if (edge == GimeTiming::GimeFrame::Edge::First)
		ScheduleAt(evtStartAddress, GimeFieldSyncClock() * NanosPerClock);
	return edge;
}

// The vertical border lasts from the GIME's vertical interrupt to the same
// place in the line the picture starts on. A block can run past the end of
// the last line looked at, so look ahead of that too.
bool CoCoInVertBorder()
{
	const double now = gFrameLines * 912.0 + CoCoRasterClock();
	const int clock = GimeFieldSyncClock();
	const auto passed = [=](int line) { return now >= line * 912 + clock; };
	const GimeTiming::PictureLines next = PictureSetting();
	bool border = !gFrame.InPicture();
	if (gEdgeLine >= 0 && !passed(gEdgeLine))
		border = !border;
	if (next.first > gLastLine && passed(next.first))
		border = false;
	if (next.end > gLastLine && passed(next.end))
		border = true;
	return border;
}

// The level behind the horizontal border interrupt.
bool CoCoInHorzBorder()
{
	const double now = fmod(CoCoRasterClock(), 912);
	return now >= GimeHsyncIrqClock() || now < GimeHsyncIrqEnd();
}

void UpdateAudio()
{
#if USE_DEBUG_AUDIOTAPE
	if (CassIndex < CassBufferSize)
	{
		uint8_t sample = LastMotorState ? CassBuffer[CassIndex] : CAS_SILENCE;
		auto& data = gAudioHistory[AudioHistorySize - 1];
		if (gAudioHistoryCount == 0)
		{
			data.inputMin = 0;
			data.inputMax = 0;
		}
		if (gAudioHistoryCount < 5)
		{
			data.inputMin += sample;
			data.inputMax += sample;
		}
		else if (gAudioHistoryCount == 5)
		{
			// begin with average sample (last 6)
			data.inputMin += sample;
			data.inputMax += sample;
			data.inputMin /= 6;
			data.inputMax /= 6;
		}
		else
		{
			// now, keep track of peak to peak volume
			if (sample > data.inputMax) data.inputMax = sample;
			if (sample < data.inputMin) data.inputMin = sample;
		}
		++gAudioHistoryCount;
	}
#endif // USE_DEBUG_AUDIOTAPE

	// keep audio system full by tiny expansion of sound
	if (AudioFreeBlockCount > 1 && (AudioIndex & 63) == 1 && AudioIndex < 16384-2)
	{
		unsigned int last = AudioBuffer[AudioIndex - 1];
		AudioBuffer[AudioIndex++] = last;
	}
}

void DebugDrawAudio()
{
#if USE_DEBUG_AUDIOTAPE
	static VCC::Pixel col(255, 255, 255);
	col.a = 240;
	for (int i = 0; i < 734; ++i)
	{
		DebugDrawLine(i, 256 - ((AudioBuffer[i] & 0xFFFF) >> 7), i + 1, 256 - ((AudioBuffer[i + 1] & 0xFFFF) >> 7), col);
		DebugDrawLine(750+i, 256 - ((AudioBuffer[i] & 0xFFFF0000) >> 23), 750+i + 1, 256 - ((AudioBuffer[i + 1] & 0xFFFF00000) >> 23), col);
	}

	auto& history = gAudioHistory[AudioHistorySize - 1];
	history.motorState = LastMotorState;
	history.audioState = GetMuxState() == PIA_MUX_CASSETTE;
	gAudioHistoryCount = 0;
	for (int i = 0; i < AudioHistorySize - 1; ++i)
	{
		auto& a = gAudioHistory[i];
		auto& b = gAudioHistory[i + 1];
		DebugDrawLine(i, 500 - a.inputMin, i + 1, 500 - a.inputMax, col);
		DebugDrawLine(i, 520 - 20 * a.motorState, i + 1, 520 - 20 * b.motorState, col);
		DebugDrawLine(i, 550 - 20 * a.audioState, i + 1, 550 - 20 * b.audioState, col);
	}
	memcpy(&gAudioHistory[0], &gAudioHistory[1], sizeof(gAudioHistory) - sizeof(*gAudioHistory));
#endif // USE_DEBUG_AUDIOTAPE
}


// Run `count` lines that need no draw calls: one burst when the burst
// predicate allows, the classic per-line path otherwise.
// Returns how many it ran, see BurstLines.
static int RunBlankLines(SystemState* st, int count)
{
	if (count <= 0)
		return 0;
	if (CanBurstLines())
		return BurstLines(count);
	HLINE();
	return 1;
}

static void BeginPicture(int row)
{
	gGimeGpu.BeginPicture(row, (gStartAddress & gGimeGpu.VidMask) + gGimeGpu.DistoOffset, gVerticalScroll);
}

// Run `count` lines that are not drawn. In the picture, the GIME goes on
// through video memory all the same.
// Returns how many it ran, see BurstLines.
static int RunHiddenLines(SystemState* st, int count, bool begin = false)
{
	count = RunBlankLines(st, count);
	if (begin)
		BeginPicture(0);
	if (gFrame.InPicture() && !EmuState.Debugger.IsHalted())
		gGimeGpu.NextPictureLines(count);
	return count;
}

// Run lines that are not drawn, up to `end` or the end of the frame. Returns
// the line it got to.
static int RunHiddenLinesTo(SystemState* st, int line, int end)
{
	while (line < end && FrameGoesOn(line))
	{
		const bool begin = BeginFrameLine(line) == GimeTiming::GimeFrame::Edge::First;
		line += RunHiddenLines(st, (std::min)(NextEdgeLine(line), end) - line, begin);
	}
	return line;
}

// Run one line and draw it. PictureRow is the row of the window the picture
// began on, or none for the border; begin says that it does on this line.
static void DrawnLine(SystemState* st, void (GimeGpu::*draw)(SystemState*), int pictureRow = -1, bool begin = false)
{
#if USE_GIME_LINELOG
	gGimeGpu.BeginLineLog();
#endif
	HLINE();
#if USE_GIME_LINELOG
	gGimeGpu.LatchHoffset();
#endif
	gGimeGpu.BeginDrawing();
	const bool picture = pictureRow >= 0;
	if (begin)
		BeginPicture(pictureRow);
	if (picture)
		gGimeGpu.BeginRow();
	(gGimeGpu.*draw)(st);
	gGimeGpu.EndDrawing();
	if (picture)
		gGimeGpu.NextPictureLine();
#if USE_GIME_LINELOG
	gGimeGpu.NextLineLog();
#endif
}

unsigned int gFrameCount = 0;

float RenderFrame (SystemState *RFState, _LARGE_INTEGER &now)
{
	static unsigned int FrameCounter=0;
	// FrameCounter was never incremented, leaving it at 0 forever -
	// (0 % FrameSkip) == 0 is always true, so FrameSkip has been
	// silently non-functional: every frame rendered regardless of the
	// setting. With FrameSkip=1 (the default) this increment changes
	// nothing; with higher values the draw calls are now actually
	// skipped (emulation timing is unaffected - HLINE still runs).
	FrameCounter++;
	gFrameCount++;

	// VCC_LOG_MODE: frame-stamped trace of screen-geometry changes, for
	// debugging stale-border artifacts.
	static const bool log_mode = getenv("VCC_LOG_MODE") != nullptr;
	if (log_mode)
	{
		static int last_tb = -1, last_bb = -1, last_lps = -1, last_bc = -1;
		const int bc = gGimeGpu.BoarderChange;
		if (gGimeGpu.TopBoarder != last_tb || gGimeGpu.BottomBoarder != last_bb ||
		    gGimeGpu.LinesperScreen != last_lps || bc != last_bc)
		{
			printf("MODE f=%u top=%d lps=%d bottom=%d bc=%d\n",
			       FrameCounter, gGimeGpu.TopBoarder, gGimeGpu.LinesperScreen, gGimeGpu.BottomBoarder, bc);
			last_tb = gGimeGpu.TopBoarder; last_bb = gGimeGpu.BottomBoarder;
			last_lps = gGimeGpu.LinesperScreen; last_bc = bc;
		}
	}

	// Commands the UI thread queued for this thread (QEMU). Upstream drains
	// them between instructions; a frame boundary is the equivalent here.
	while (VCC::gEmuCommand.ExecuteNext())
		;

#if !USE_NEWTIMING
	// Nothing ticks gEvents per cycle here; the debug server still queues its
	// program load and paste a number of frames ahead.
	VCC::gEvents.TickFrame();
#endif

	// once per frame
	LastMotorState = GetMotorState();
	AudioFreeBlockCount = GetFreeBlockCount();

//********************************Start of frame Render*****************************************************

	// The frame begins with the line field sync falls in: four blank lines
	// while it is low and three after it rises.
	gFrameLines = 0;
	AimFieldSync();
	for (int run = 0; run < 7; )
		run += RunHiddenLines(RFState, 7 - run);

	// Top Border actually begins here, but is offscreen
	const int firstVisible = 7 + gGimeGpu.TopOffScreen;
	int line = 7;
#if USE_GIME_LINELOG
	// Log the last line before the visible ones too: a block can run past
	// its end, and those writes belong to the first line drawn.
	if (!(FrameCounter % RFState->FrameSkip))
	{
		RunHiddenLinesTo(RFState, line, firstVisible - 1);
		line = firstVisible;
		gGimeGpu.BeginLineLog();
		HLINE();
		gGimeGpu.LatchHoffset();
		if (gFrame.InPicture())
			gGimeGpu.NextPictureLine();
		gGimeGpu.NextLineLog();
	}
#endif
	RunHiddenLinesTo(RFState, line, firstVisible);

	if (!(FrameCounter % RFState->FrameSkip))
	{
		if (LockScreen())
		{
#if USE_GIME_LINELOG
			gGimeGpu.EndLineLog();
#endif
			return 0;
		}
	}

	// Lines with no draw calls this frame: frameskip, or the debugger has
	// the machine halted (upstream freezes the video while paused). Both
	// still run every line's timing - bursts are only a faster way to.
	const bool skipDraw = (FrameCounter % RFState->FrameSkip) != 0 ||
	                      EmuState.Debugger.IsHalted();

	// The 240 visible lines. The picture can start and end on any of them, or
	// not at all: the window stays put, not the picture.
	static bool wasPicture[240] = {};	// what each row of the window shows
	const int visibleEnd = firstVisible + 240;
	int pictureTop = 0;		// row it began on, 0 if it goes on from the last frame
	bool below = false;		// it has ended
	int row = 0;			// lines since the picture or border began
	RFState->Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenTopBorder, 0);
	for (line = firstVisible; line < visibleEnd && FrameGoesOn(line); )
	{
		const auto edge = BeginFrameLine(line);
		const bool begin = edge == GimeTiming::GimeFrame::Edge::First;
		if (begin)
		{
			RFState->Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenRender, 0);
			pictureTop = line - firstVisible;
			row = 0;
		}
		else if (edge == GimeTiming::GimeFrame::Edge::End)
		{
			RFState->Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenBottomBorder, 0);
			gGimeGpu.PictureTop = pictureTop;
			gGimeGpu.PictureLines = row;
			below = true;
			row = 0;
		}
		const bool picture = gFrame.InPicture();
		int count = 1;
		RFState->LineCounter = row;
		if (skipDraw)
			count = RunHiddenLines(RFState, (std::min)(NextEdgeLine(line), visibleEnd) - line, begin);
		else
		{
			// Borders are only painted when they change.
			bool& was = wasPicture[line - firstVisible];
			if (was && !picture)
				gGimeGpu.BoarderChanged();
			was = picture;
			if (picture)
			{
				gGimeGpu.PictureTop = pictureTop;
				DrawnLine(RFState, UpdateScreen[RFState->BitDepth], pictureTop, begin);
			}
			else
				DrawnLine(RFState, below ? DrawBottomBoarder[RFState->BitDepth] : DrawTopBoarder[RFState->BitDepth]);
		}
		row += count;
		line += count;
	}
	RFState->LineCounter = row;
#if USE_GIME_LINELOG
	gGimeGpu.EndLineLog();
#endif

	if (!(FrameCounter % RFState->FrameSkip))
	{
		UnlockScreen(RFState);
		gGimeGpu.SetBoarderChange();
	}

	// Bottom Border continues but is offscreen
	gFrameLinesLast = RunHiddenLinesTo(RFState, line, INT_MAX);

	switch (SoundOutputMode)
	{
	case 1:
		FlushCassetteBuffer(CassBuffer,&CassIndex);
		break;
	}
	FlushAudioBuffer(AudioBuffer, AudioIndex << 2);
	AudioIndex=0;

	DebugDrawAudio();

	// Only affect frame rate if a debug window is open.
	RFState->Debugger.Update();

	QueryPerformanceCounter(&now);

	static bool wasHalted = false;
	if (EmuState.Debugger.IsHalted())
	{
		wasHalted = true;
		return 0;
	}
	else if (wasHalted)
	{
		return CalculateFPS(true);
		wasHalted = false;
	}

	return CalculateFPS(false);
}

void VSYNC(unsigned char level)
{
	if (level == 0)
	{
		EmuState.Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenVSYNCLow, 0);
		irq_fs(0);
	}
	else
	{
		EmuState.Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenVSYNCHigh, 0);
		irq_fs(1);
	}
}

void HSYNC(unsigned char level)
{
	if (level == 0)
	{
		EmuState.Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenHSYNCLow, 0);
		// The GIME horizontal interrupt is not here, see OnGimeHsync.
		gEdgeLate = GimeTiming::HsyncAtCpu(GimeDotWidth(), sGime87) + GimeTiming::PiaDelay;
		irq_hs(0);
		gEdgeLate = 0;
	}
	else
	{
		EmuState.Debugger.TraceCaptureScreenEvent(VCC::TraceEvent::ScreenHSYNCHigh, 0);
		gEdgeLate = GimeTiming::HsyncRiseAtCpu(GimeDotWidth()) + GimeTiming::PiaDelay;
		irq_hs(1);
		gEdgeLate = 0;
	}
}

// The cycles of a running slice all count at the speed it began with, so a
// new speed waits for the next slice. The settings dialog calls this too,
// from another thread.
void SetClockSpeed(unsigned int Cycles)
{
	gClockSpeed = Cycles;
}

// The guest wrote a speed register: end the slice, so that the new speed
// starts with the next instruction.
void CoCoClockSpeedWritten()
{
	if (gInCpuSlice && gClockSpeed != OverClock)
		CPUCutSlice();
}

static void ApplyClockSpeed()
{
	const int speed = gClockSpeed;
	if (speed == OverClock)
		return;
	// The drift is time, counted in cycles of the old length.
	CycleDrift = CycleDrift * speed / OverClock;
	OverClock = speed;
	CyclesPerNano = CyclesPerLine * OverClock / NanosPerLine;
	// The slow cycles come from a divider that never stops, a whole number to a
	// line. Coming from an odd number of fast ones the CPU waits for the next.
	if (speed == 1)
	{
		const double at = gRasterNanos * CyclesPerNano - CycleDrift;
		const double past = at - floor(at + 0.01);
		if (past > 0.01)
			CycleDrift -= 1 - past;
	}
}


DisplayDetails GetDisplayDetails(const int clientWidth, const int clientHeight)
{
	const float pixelsPerLine = gGimeGpu.GetDisplayedPixelsPerLine();
	const float horizontalBorderSize = gGimeGpu.GetHorizontalBorderSize();
	const float activeLines = (float)gGimeGpu.GetLinesPerScreen();

	DisplayDetails details;

	const auto extraBorderPadding = GetForcedAspectBorderPadding();

	// calcuate the complete screen size including its borders in device coords
	float deviceScreenWidth = (float)clientWidth - extraBorderPadding.x * 2;
	float deviceScreenHeight = (float)clientHeight - extraBorderPadding.y * 2;

	// calculate the content size including the borders in surface coords
	float contentWidth = pixelsPerLine + horizontalBorderSize * 2;
	float contentHeight = activeLines + gGimeGpu.TopBoarder + gGimeGpu.BottomBoarder;

	// now get scale difference between both previous equivalent boxes
	float horizontalScale = deviceScreenWidth / contentWidth;
	float verticalScale = deviceScreenHeight / contentHeight;

	// fill in details by scalling the coco screen into device coords
	details.contentRows = static_cast<int>(gGimeGpu.LinesperScreen * verticalScale);
	details.topBorderRows = static_cast<int>(gGimeGpu.TopBoarder * verticalScale) + extraBorderPadding.y;
	details.bottomBorderRows = static_cast<int>(gGimeGpu.BottomBoarder * verticalScale) + extraBorderPadding.y;

	details.contentColumns = static_cast<int>(pixelsPerLine * horizontalScale);
	details.leftBorderColumns = static_cast<int>(horizontalBorderSize * horizontalScale) + extraBorderPadding.x;
	details.rightBorderColumns = static_cast<int>(horizontalBorderSize * horizontalScale) + extraBorderPadding.x;
	
	return details;
}

_inline void HLINE()
{
	if (EmuState.Debugger.IsHalted())
		return; 

	BurstLines(1);
}

_inline void CPUCycle(double NanosToRun)
{
	// CPU is in a halted state.
	if (EmuState.Debugger.IsHalted())
	{
		return;
	}

	EmuState.Debugger.TraceEmulatorCycle(VCC::TraceEvent::EmulatorCycle, 10, NanosToRun, 0, 0, 0, 0);
	NanosThisLine += NanosToRun;
	double emulationCycles = 0, emulationDrift = 0;

	// Temporary probe (VCC_CYCLE_STATS): slice/exec counts at exit.
	static std::atomic<uint64_t> stat_calls{0}, stat_slices{0}, stat_execs{0}, stat_cycles{0};
	static const bool cycle_stats = [] {
		const bool on = getenv("VCC_CYCLE_STATS") != nullptr;
		if (on)
			atexit([] {
				fprintf(stderr, "[CYC] calls=%llu slices=%llu execs=%llu cycles=%llu (%.2f sl/call, %.1f cyc/exec)\n",
				        (unsigned long long)stat_calls.load(), (unsigned long long)stat_slices.load(),
				        (unsigned long long)stat_execs.load(), (unsigned long long)stat_cycles.load(),
				        (double)stat_slices.load() / (double)(stat_calls.load() ? stat_calls.load() : 1),
				        (double)stat_cycles.load() / (double)(stat_execs.load() ? stat_execs.load() : 1));
			});
		return on;
	}();
	if (cycle_stats) ++stat_calls;

	// What is left goes to the next line. It has to be far less than the 0.001
	// cycle by which boundaries are rounded: 1 ns is 0.0018 cycle at 1.79 MHz.
	while (NanosThisLine >= 0.001)
	{
		if (cycle_stats) ++stat_slices;
		ApplyClockSpeed();
		// The last slice may have ended on a write that wants hsync edges
		// on time from here on.
		if (gBurst.active && !gBurst.eventArmed && EdgesWantedOnTime())
			ArmEdgeEvent();

		// One deadline query per slice. In the common case (no event
		// due this line) the slice covers the whole remaining line and
		// no fire/rescan happens at all.
		const double nextDeadline = eventHeap.NextDeadline();
		if (nextDeadline <= 0)
		{
			// Already-overdue event: fire before running the CPU.
			eventHeap.FireExpired(0);
			continue;
		}

		// The margin is for events due exactly at the end of the line.
		const bool hitsDeadline = (nextDeadline <= NanosThisLine + 0.01);
		double nanosToConsume = hitsDeadline ? nextDeadline : NanosThisLine;

		// Convert nanos to CPU cycles and execute
		CyclesThisLine = CycleDrift + nanosToConsume * CyclesPerNano;
		if (CyclesThisLine >= 0.999)
		{
			// The CPU sees an interrupt at the first cycle boundary after
			// it, so a slice that ends at one takes in that whole cycle.
			// One that falls on a boundary belongs to the next cycle.
			SetSliceSlack(nanosToConsume);
			// The margin keeps rounding from moving a boundary by a cycle.
			const double whole = (hitsDeadline && gSliceSlack == 0)
				? floor(CyclesThisLine + 0.001) + 1 : floor(CyclesThisLine + 0.001);
			if (cycle_stats) { ++stat_execs; stat_cycles += (uint64_t)whole; }
			gSliceDriftIn = CycleDrift;
			gInCpuSlice = true;
			CycleDrift = CPUExec((int)whole) + (CyclesThisLine - whole);
			gInCpuSlice = false;
			// A slice cut (CoCoLineObserveAndCut) returns unexecuted
			// whole cycles as positive drift. Hand them back as nanos
			// so this loop re-slices them - against the per-line event
			// deadline the cut just armed. Never true otherwise: the
			// normal exit overshoots (drift <= 0) plus a fraction.
			if (CycleDrift >= 1)
			{
				// No more than this slice brought: the rest was owed before.
				const double back = (std::min)(floor(CycleDrift), nanosToConsume * CyclesPerNano);
				// Shrink this slice to what actually executed: the
				// remainder then stays in NanosThisLine for the next
				// loop pass, and AdvanceTime below sees only the
				// guest time that really elapsed.
				nanosToConsume = (std::max)(0.0, nanosToConsume - back / CyclesPerNano);
				CycleDrift -= back;
			}
		}
		else
			CycleDrift = CyclesThisLine;

		if (gBurst.shortened)
		{
			// The burst now ends with the line it is in, see CoCoPictureObserve.
			// What the CPU has run past that is taken from the next one.
			gBurst.shortened = false;
			NanosThisLine = gBurst.linesTotal * NanosPerLine - gBurst.nanosDone;
			if (nanosToConsume > NanosThisLine)
			{
				CycleDrift -= (nanosToConsume - NanosThisLine) * CyclesPerNano;
				nanosToConsume = NanosThisLine;
			}
		}

		EmuState.Debugger.TraceEmulatorCycle(VCC::TraceEvent::EmulatorCycle, 0,
			NanosThisLine, nextDeadline, 0, CyclesThisLine, CycleDrift);
		emulationCycles += CyclesThisLine;
		emulationDrift += CycleDrift;

		// Advance time; only scan for expired events when this slice
		// actually reached the nearest deadline.
		NanosThisLine -= nanosToConsume;
		if (gBurst.active)
			gBurst.nanosDone += nanosToConsume;
		gRasterNanos += nanosToConsume;
		eventHeap.AdvanceTime(nanosToConsume);
		if (hitsDeadline)
			eventHeap.FireExpired(0);

		// The debugger stopped the CPU inside the slice, at a breakpoint or
		// after a step. Time stops with it: the rest of the slice would be
		// handed to it again and again.
		if (EmuState.Debugger.IsHalted())
		{
			NanosThisLine = 0;
			break;
		}
	}

	EmuState.Debugger.TraceEmulatorCycle(VCC::TraceEvent::EmulatorCycle, 20, 0, 0, 0, emulationCycles, emulationDrift);
}

// GIME timer, by the rules Luc Dion measured on both chips (GIME Twins,
// github.com/Frozenbeefpie/gime-twins, SPEC.md section 1). It counts as each
// line ends, or every 4 clocks. A count with a reload pending loads the
// register instead. The count after the counter has reached zero is the one
// that interrupts: the 1987 reloads with it, the 1986 with the next one, and
// if the register is zero the timer stops, with a reload pending.
//
// Only that last count is an event. The counter is what is left until then.

static unsigned int gTimerLeft = 0;		// counts to the interrupt as last set, 0 = none
static bool gTimerReload = true;		// the first of them loads the register
static bool gTimerStopped = true;		// stopped, until that load

static double TimerCountClocks() { return TimerClockRate ? 4 : GimeTiming::LineClocks; }

// An access counts for the timer this many clocks later than for the raster,
// reads and writes alike: 12 to 15 suit both Luc's cases and Craig Allsop's
// CT3. A count in the same clock comes before it. The margin keeps rounding
// from putting it after.
constexpr double TimerAccessClocks = 12 + 0.001;

static double TimerAccessNanos() { return AccessNanos() + TimerAccessClocks * NanosPerClock; }

// Clocks from the last count to a write now.
static double TimerPhase()
{
	return fmod(CoCoRasterClock() + TimerAccessClocks, TimerCountClocks());
}

// Counts still to come before the interrupt, with that one.
static unsigned int TimerCountsLeft()
{
	const ScheduledEvent& timer = eventHeap.GetEvent(evtTimerInterrupt);
	if (!timer.enabled)
		return 0;
	const double left = (timer.deadline - TimerAccessNanos()) / NanosPerClock;
	return (unsigned int)(std::max)(0.0, ceil(left / TimerCountClocks()));
}

static bool TimerReloadPending()
{
	return gTimerReload && TimerCountsLeft() == gTimerLeft;
}

// Stopped at zero, the timer holds its interrupt signal on: enabling the
// interrupt then sets the flag at once.
bool GimeTimerStopped()
{
	return gTimerStopped && TimerReloadPending();
}

// Interrupt after this many counts.
static void StartTimer(unsigned int counts, bool reload, bool stopped)
{
	gTimerLeft = counts;
	gTimerReload = reload;
	gTimerStopped = stopped;
	eventHeap.SetEnabled(evtTimerInterrupt, counts > 0);
	if (!counts)
		return;
	// Deadlines count from the start of the running CPU slice. Cut it, so
	// one that falls inside it is honored on time.
	const double wait = -TimerPhase() + counts * TimerCountClocks();
	eventHeap.SetDeadline(evtTimerInterrupt, TimerAccessNanos() + wait * NanosPerClock);
	if (gInCpuSlice)
		CPUCutSlice();
}

// The interrupt. Every second one turns blinking text on or off, on both chips
// (measured by Luc Dion, and read on the 1986 die).
static void TimerInterrupt()
{
	gEdgeLate = TimerClockRate ? GimeTiming::FastTimerAtCpu : GimeTiming::HsyncAtCpu(GimeDotWidth(), sGime87);
	GimeAssertTimerInterupt();
	gEdgeLate = 0;
	static bool second = false;
	if ((second = !second) == false)
		gGimeGpu.TogBlinkState();
}

static void OnTimerInterrupt()
{
	TimerInterrupt();
	const unsigned int value = UnxlatedTickCounter;
	gTimerStopped = value == 0;
	gTimerReload = gTimerStopped || !sGime87;
	gTimerLeft = !value ? 0 : value + (gTimerReload ? 2 : 1);
	eventHeap.SetRearmDelta(evtTimerInterrupt, gTimerLeft * TimerCountClocks() * NanosPerClock);
}

// An interrupt that was due before a guest access has come.
void CoCoTimerObserve()
{
	if (gInCpuSlice && eventHeap.GetEvent(evtTimerInterrupt).enabled)
		eventHeap.FireIfDue(evtTimerInterrupt, TimerAccessNanos());
}

// $FF94 was written: the counter takes the register, unless that is zero.
void RestartInterruptTimer(unsigned int timer)
{
	const bool pending = TimerReloadPending();
	const bool stopped = GimeTimerStopped();
	UnxlatedTickCounter = timer & 0xFFF;
	if (UnxlatedTickCounter)
	{
		// This ends a pending reload on the 1987 GIME, not on the 1986.
		const bool reload = pending && !sGime87;
		StartTimer(UnxlatedTickCounter + (reload ? 2 : 1), reload, stopped && reload);
	}
	else if (stopped)
		StartTimer(0, true, true);
	// The counter is cleared, so a running timer stops at the next count, with
	// an interrupt. On the 1987 it does at once, unless the CPU is at 1.79 MHz
	// and hsync more than 8 cycles ago (line clock only).
	else if (sGime87 && !TimerClockRate && (OverClock == 1 || fmod(CoCoRasterClock() + TimerAccessClocks, 912) < 9 * 8))
	{
		StartTimer(0, true, true);
		TimerInterrupt();
	}
	else
		StartTimer(1, false, false);
}

// $FF95 was written. It is only used by the next reload, and so by one that is
// pending: this starts a stopped timer.
void UpdateInterruptTimer(unsigned int timer)
{
	const bool pending = TimerReloadPending();
	const bool stopped = GimeTimerStopped();
	UnxlatedTickCounter = timer & 0xFFF;
	if (!pending)
		return;
	if (UnxlatedTickCounter)
		StartTimer(UnxlatedTickCounter + 2, true, stopped);
	else
		StartTimer(stopped ? 0 : 1, true, stopped);
}

//
// Setup new timer clock rate, if changed.
//
// 0 = 63.695uS  (1/60*262)  1 scanline time
// 1 = 279.265nS (1/ColorBurst)
//
void SetTimerClockRate(unsigned char rate)
{
	const unsigned int clockRate = rate ? 1 : 0;
	if (TimerClockRate == clockRate)
		return;
	// The timer does not restart: what is left goes on at the new rate.
	const bool pending = TimerReloadPending();
	const bool stopped = GimeTimerStopped();
	const unsigned int left = TimerCountsLeft();
	TimerClockRate = clockRate;
	if (left)
		StartTimer(left, pending, stopped);
}

void SetGime87(bool gime87)
{
	sGime87 = gime87;
}

void MiscReset()
{
	MasterTimer=0;
	TimerClockRate=0;
	UnxlatedTickCounter=0;
	gTimerLeft=0;
	gTimerReload=true;
	gTimerStopped=true;
	gFrame = {};
	gStartAddress = 0;
	gVerticalScroll = 0;
//*************************
	SoundInterupt=0;//PICOSECOND/44100;
	NanosToSoundSample=SoundInterupt;
	NanosToAudioSample = SoundInterupt;
	CycleDrift=0;
	CyclesThisLine=0;
	NanosThisLine=0;
	AudioIndex=0;

	// Initialize event heap with timer and audio events (both disabled at reset)
	eventHeap.Clear();
	evtTimerInterrupt = eventHeap.Schedule("GIMETimer", 0, 0, OnTimerInterrupt, false);
	evtAudioSample = eventHeap.Schedule("AudioSample", 0, 0, OnAudioSample, false);
	evtBurstLine = eventHeap.Schedule("BurstLine", 0, 0, OnBurstLine, false);
	evtGimeHsync = eventHeap.Schedule("GIMEHsync", 0, 0, OnGimeHsync, false);
	evtFieldSync = eventHeap.Schedule("FieldSync", 0, 0, OnFieldSync, false);
	evtGimeVsync = eventHeap.Schedule("GIMEVsync", 0, 0, OnGimeVsync, false);
	evtStartAddress = eventHeap.Schedule("StartAddress", 0, 0, OnStartAddress, false);
	// Starts the audio event, so it has to come after.
	ResetAudio();
}

unsigned int SetAudioRate (unsigned int Rate)
{

	SndEnable=1;
	SoundInterupt=0;
	CycleDrift=0;

	if (Rate==0)
	{
		SndEnable=0;
		eventHeap.SetEnabled(evtAudioSample, false);
	}
	else
	{
		SoundInterupt=NANOSECOND/Rate;
		NanosToSoundSample=SoundInterupt;
		NanosToAudioSample = NANOSECOND/AUDIO_RATE;

		// Sync event heap: set audio sample period and enable
		eventHeap.SetRearmDelta(evtAudioSample, SoundInterupt);
		eventHeap.SetDeadline(evtAudioSample, SoundInterupt);
		eventHeap.SetEnabled(evtAudioSample, true);
	}
	SoundRate=Rate;
	return 0;
}

unsigned int GetAudioRate()
{
	return SoundRate;
}

void OutputAudio(unsigned int dac, unsigned int cas)
{
	// fade ramp state
	static unsigned int fadeTo = 0;
	static unsigned int fade = 0;

	// extract left channel
	auto getLeft = [](auto sample) { return (unsigned long)(sample & 0xFFFF); };
	// extract right channel
	auto getRight = [](auto sample) { return (unsigned long)((sample >> 16) & 0xFFFF); };
	// convert 8 bit to 16 bit stereo (like dac)
	auto monoToStereo = [](uint8_t sample) { return ((uint32_t)sample << 23) | ((uint32_t)sample << 7); };

	// mix two channels dependant on mux (2 x 16bit)
	auto casChannel = monoToStereo(cas);
	auto dacChannel = dac;

	// fade time of 16ms, note: this is slow enough to eliminate switching pop but
	// it must be quick too because some games have a nasty habit of toggling the 
	// mux on and off, such as Tuts Tomb, in order to generate clicks (footsteps).
	const int FADE_TIME = SoundRate / 64;

	// update ramp, always moving towards correct channel  
	fade = fade < fadeTo ? fade + 1 : fade > fadeTo ? fade - 1 : fade;

	// if mux changed, start transition
	fadeTo = FADE_TIME * (GetMuxState() == PIA_MUX_CASSETTE ? 1 : 0);

	// mix audio level between device channels
	auto left = (getLeft(casChannel) * fade + getLeft(dacChannel) * (FADE_TIME - fade)) / FADE_TIME;
	auto right = (getRight(casChannel) * fade + getRight(dacChannel) * (FADE_TIME - fade)) / FADE_TIME;
	auto sample = (unsigned int)(left + (right << 16));

	while (NanosToAudioSample > 0)
	{
		AudioBuffer[AudioIndex++] = sample;
		NanosToAudioSample -= NANOSECOND / AUDIO_RATE;
	}
	NanosToAudioSample += SoundInterupt;
}

void AudioOut()
{
	AudioBuffer[AudioIndex++] = GetDACSample();
}

void CassOut()
{
	if (LastMotorState && CassIndex < sizeof(CassBuffer)/sizeof(*CassBuffer))
		CassBuffer[CassIndex++]=GetCasSample();
}

//
// Reads the next byte from cassette data stream until end of the tape
// either fast mode, normal or wave data.
//
uint8_t CassInByteStream()
{
	if (CassIndex >= CassBufferSize)
	{
		LoadCassetteBuffer(CassBuffer, &CassBufferSize);
		CassIndex = 0;
	}
	return LastMotorState ? CassBuffer[CassIndex++] : CAS_SILENCE;
}

//
// In fast load mode, byte stream is two samples per bit high & low,
// the type of bit (0 or 1) depends on the period. based on this pass
// the period to basic at address $83.
//
uint8_t CassInBitStream()
{
	uint8_t nextHalfBit = CassInByteStream();
	// set counter time for one lo-hi cycle, basic checks for >18 (0bit) or <18 (1bit)
	MemWrite8(nextHalfBit & 1 ? 10 : 20, 0x83);
	return nextHalfBit >> 1;
}

void CassIn()
{
	// fade ramp state
	static unsigned int fadeTo = 0;
	static unsigned int fade = 0;

	// extract left channel
	auto getLeft = [](auto sample) { return (unsigned long)(sample & 0xFFFF); };
	// extract right channel
	auto getRight = [](auto sample) { return (unsigned long)((sample >> 16) & 0xFFFF); };
	// convert 8 bit to 16 bit stereo (like dac)
	auto monoToStereo = [](uint8_t sample) { return ((uint32_t)sample << 23) | ((uint32_t)sample << 7); };

	if (GetTapePlaybackFastLoad())
	{
		AudioBuffer[AudioIndex++] = GetMuxState() == PIA_MUX_CASSETTE ? monoToStereo(CAS_SILENCE) : GetDACSample();
	}
	else
	{
		// read next sample or same as last if motor is off
		auto casSample =  CassInByteStream();
		SetCassetteSample(casSample);

		OutputAudio(GetDACSample(), casSample);
	}
}



void SetSndOutMode(unsigned char Mode)  //0 = Speaker 1= Cassette Out 2=Cassette In
{
	static unsigned char LastMode=0;

	if (Mode == LastMode) return;

	switch (Mode)
	{
	case 0:
		if (LastMode==1)	//Send the last bits to be encoded
			FlushCassetteBuffer(CassBuffer,&CassIndex);

		AudioEvent=AudioOut;
		SetAudioRate(SoundRate);
		break;

	case 1:
		AudioEvent=CassOut;
		SetAudioRate(GetTapeRate());
		break;

	case 2:
		AudioEvent=CassIn;
		SetAudioRate(GetTapeRate());
		break;
	}

	LastMode=Mode;
	SoundOutputMode=Mode;
}

void PasteText() {
	using namespace std;
	std::string tmp;
	string cliptxt, clipparse, lines, debugout;
	int GraphicsMode = gGimeGpu.GetGraphicsMode();
	if (GraphicsMode != 0) {
		int tmp = MessageBox(nullptr, "Warning: You are not in text mode. Continue Pasting?", "Clipboard", MB_YESNO);
		if (tmp != 6) { return; }
	}

	cliptxt = GetClipboardText().c_str();
	if (PasteWithNew) { cliptxt = "NEW\n" + cliptxt; }
	char prvchr = '\0';
	for (size_t t = 0; t < cliptxt.length(); t++) {
		char tmp = cliptxt[t];
		bool eol;                   //EJJ CRLF,LFCR,CR,LF eol logic
		if (tmp == '\x0A') {        //LF
			if (prvchr == '\x0D') continue;
			eol = TRUE;
		} else if (tmp == '\x0D') { //CR
			if (prvchr == '\x0A') continue;
			eol = TRUE;
		} else {
			eol = FALSE;
		}
		prvchr = tmp;
		if (! eol) {
			lines += tmp;
		}
		else  { //...the character is a <CR>
			if (lines.length() > 249 && lines.length() < 257 && codepaste==true) {
				int b = lines.find(" ");
				string main = lines.substr(0, 249);
				string extra = lines.substr(249, lines.length() - 249);
				string spaces;
				for (int p = 1; p < 249; p++) {
					spaces.append(" ");
				}
				string linestr = lines.substr(0, b);
				lines = main+"\n\nEDIT "+linestr+"\n"+spaces+"I"+extra+"\n";
				clipparse += lines;
				lines.clear();
			}
			if(lines.length() >= 257 && codepaste==true) {
				// Line is too long to handle. Truncate.
				int b = lines.find(" ");
				string linestr = "Warning! Line "+lines.substr(0, b)+" is too long for BASIC and will be truncated.";
				
				MessageBox(nullptr, linestr.c_str(), "Clipboard", 0);
				lines = (lines.substr(0, 249));
			}
			if(lines.length() <= 249 || codepaste==false) { 
				// Just a regular line.
				clipparse += lines+"\n"; 
				lines.clear();
			}
		}
		if (t == cliptxt.length()-1) {
			clipparse += lines;
		}
	}
	PasteIntoQueue(CvtStrToSC(clipparse));
}

#ifndef VCC_PORTABLE_SHELL // the portable front ends have their own
void QueueText(const char * text) {
	using namespace std;
	std::string str(text);
	PasteIntoQueue(CvtStrToSC(str));
}
#endif

std::string CvtStrToSC(string cliptxt)
{
	std::string out;
	char sc;
	char letter;
	bool CSHIFT;
	bool LCNTRL;
	for (size_t pp = 0; pp <= cliptxt.size(); pp++) {
		sc = 0;
		CSHIFT = FALSE;
		LCNTRL = FALSE;
		letter = cliptxt[pp];
		switch (letter)
		{
		case '@': sc = 0x03; CSHIFT = TRUE; break;
		case 'A': sc = 0x1E; CSHIFT = TRUE; break;
		case 'B': sc = 0x30; CSHIFT = TRUE; break;
		case 'C': sc = 0x2E; CSHIFT = TRUE; break;
		case 'D': sc = 0x20; CSHIFT = TRUE; break;
		case 'E': sc = 0x12; CSHIFT = TRUE; break;
		case 'F': sc = 0x21; CSHIFT = TRUE; break;
		case 'G': sc = 0x22; CSHIFT = TRUE; break;
		case 'H': sc = 0x23; CSHIFT = TRUE; break;
		case 'I': sc = 0x17; CSHIFT = TRUE; break;
		case 'J': sc = 0x24; CSHIFT = TRUE; break;
		case 'K': sc = 0x25; CSHIFT = TRUE; break;
		case 'L': sc = 0x26; CSHIFT = TRUE; break;
		case 'M': sc = 0x32; CSHIFT = TRUE; break;
		case 'N': sc = 0x31; CSHIFT = TRUE; break;
		case 'O': sc = 0x18; CSHIFT = TRUE; break;
		case 'P': sc = 0x19; CSHIFT = TRUE; break;
		case 'Q': sc = 0x10; CSHIFT = TRUE; break;
		case 'R': sc = 0x13; CSHIFT = TRUE; break;
		case 'S': sc = 0x1F; CSHIFT = TRUE; break;
		case 'T': sc = 0x14; CSHIFT = TRUE; break;
		case 'U': sc = 0x16; CSHIFT = TRUE; break;
		case 'V': sc = 0x2F; CSHIFT = TRUE; break;
		case 'W': sc = 0x11; CSHIFT = TRUE; break;
		case 'X': sc = 0x2D; CSHIFT = TRUE; break;
		case 'Y': sc = 0x15; CSHIFT = TRUE; break;
		case 'Z': sc = 0x2C; CSHIFT = TRUE; break;
		case ' ': sc = 0x39; break;
		case 'a': sc = 0x1E; break;
		case 'b': sc = 0x30; break;
		case 'c': sc = 0x2E; break;
		case 'd': sc = 0x20; break;
		case 'e': sc = 0x12; break;
		case 'f': sc = 0x21; break;
		case 'g': sc = 0x22; break;
		case 'h': sc = 0x23; break;
		case 'i': sc = 0x17; break;
		case 'j': sc = 0x24; break;
		case 'k': sc = 0x25; break;
		case 'l': sc = 0x26; break;
		case 'm': sc = 0x32; break;
		case 'n': sc = 0x31; break;
		case 'o': sc = 0x18; break;
		case 'p': sc = 0x19; break;
		case 'q': sc = 0x10; break;
		case 'r': sc = 0x13; break;
		case 's': sc = 0x1F; break;
		case 't': sc = 0x14; break;
		case 'u': sc = 0x16; break;
		case 'v': sc = 0x2F; break;
		case 'w': sc = 0x11; break;
		case 'x': sc = 0x2D; break;
		case 'y': sc = 0x15; break;
		case 'z': sc = 0x2C; break;
		case '0': sc = 0x0B; break;
		case '1': sc = 0x02; break;
		case '2': sc = 0x03; break;
		case '3': sc = 0x04; break;
		case '4': sc = 0x05; break;
		case '5': sc = 0x06; break;
		case '6': sc = 0x07; break;
		case '7': sc = 0x08; break;
		case '8': sc = 0x09; break;
		case '9': sc = 0x0A; break;
		case '!': sc = 0x02; CSHIFT = TRUE; break;
		case '#': sc = 0x04; CSHIFT = TRUE;	break;
		case '$': sc = 0x05; CSHIFT = TRUE;	break;
		case '%': sc = 0x06; CSHIFT = TRUE;	break;
		case '^': sc = 0x07; CSHIFT = TRUE;	break;
		case '&': sc = 0x08; CSHIFT = TRUE;	break;
		case '*': sc = 0x09; CSHIFT = TRUE;	break;
		case '(': sc = 0x0A; CSHIFT = TRUE;	break;
		case ')': sc = 0x0B; CSHIFT = TRUE;	break;
		case '-': sc = 0x0C; break;
		case '=': sc = 0x0D; break;
		case ';': sc = 0x27; break;
		case '\'': sc = 0x28; break;
		case '/': sc = 0x35; break;
		case '.': sc = 0x34; break;
		case ',': sc = 0x33; break;
		case '\n': sc = 0x1C; break;
		case '+': sc = 0x0D; CSHIFT = TRUE;	break;
		case ':': sc = 0x27; CSHIFT = TRUE;	break;
		case '\"': sc = 0x28; CSHIFT = TRUE; break;
		case '?': sc = 0x35; CSHIFT = TRUE; break;
		case '<': sc = 0x33; CSHIFT = TRUE; break;
		case '>': sc = 0x34; CSHIFT = TRUE; break;
		case '[': sc = 0x1A; LCNTRL = TRUE; break;
		case ']': sc = 0x1B; LCNTRL = TRUE; break;
		case '{': sc = 0x1A; CSHIFT = TRUE; break;
		case '}': sc = 0x1B; CSHIFT = TRUE; break;
		case '\\': sc = 0x2B; LCNTRL = TRUE; break;
		case '|': sc = 0x2B; CSHIFT = TRUE; break;
		case '`': sc = 0x29; break;
		case '~': sc = 0x29; CSHIFT = TRUE; break;
		case '_': sc = 0x0C; CSHIFT = TRUE; break;
		case 0x09: sc = 0x39; break; // TAB
		default: sc = -1; break;
		}
		if (CSHIFT) { out += 0x36; CSHIFT = FALSE; }
		if (LCNTRL) { out += 0x1D; LCNTRL = FALSE; }
		out += sc;
	}
	return out;
}

std::string GetClipboardText()
{
	if (!OpenClipboard(nullptr)) { MessageBox(nullptr, "Unable to open clipboard.", "Clipboard", 0); return {}; }
	HANDLE hClip = GetClipboardData(CF_TEXT);
	if (hClip == nullptr) { CloseClipboard(); MessageBox(nullptr, "No text found in clipboard.", "Clipboard", 0); return {}; }
	const char* tmp = static_cast<char*>(GlobalLock(hClip));
	if (tmp == nullptr) {
		CloseClipboard();  MessageBox(nullptr, "NULL Pointer", "Clipboard", 0); return {};
	}
	std::string out(tmp);
	GlobalUnlock(hClip);
	CloseClipboard();

	return out;
}

bool SetClipboard(const string& sendout) {
	const char* clipout = sendout.c_str();
	const size_t len = strlen(clipout) + 1;
	HGLOBAL hMem = GlobalAlloc(GMEM_MOVEABLE, len);
	memcpy(GlobalLock(hMem), clipout, len);
	GlobalUnlock(hMem);
	OpenClipboard(nullptr);
	EmptyClipboard();
	SetClipboardData(CF_TEXT, hMem);
	CloseClipboard();
	return TRUE;
}

void CopyText() {
	int idx;
	int tmp;
	int lines;
	int offset;
	int lastchar;
	int BytesPerRow = gGimeGpu.GetBytesPerRow();
	int GraphicsMode = gGimeGpu.GetGraphicsMode();
	unsigned int screenstart = gGimeGpu.GetStartOfVidram();
	if (GraphicsMode != 0) { 
		MessageBox(nullptr, "ERROR: Graphics screen can not be copied.\nCopy can ONLY use a hardware text screen.", "Clipboard", 0); 
		return;
	}
	string out;
	string tmpline;
	if (BytesPerRow == 32) { lines = 15; }
	else { lines = 23; }

	string dbug = "StartofVidram is: " + to_string(screenstart) + "\nGraphicsMode is: " + to_string(GraphicsMode)+"\n";
	OutputDebugString(dbug.c_str());
	
	// Read the lo-res text screen...
	if (BytesPerRow == 32) {
		offset = 0;
		char pcchars[] =
		{
			'@','a','b','c','d','e','f','g',
			'h','i','j','k','l','m','n','o',
			'p','q','r','s','t','u','v','w',
			'x','y','z','[','\\',']',' ',' ',
			' ','!','\"','#','$','%','&','\'',
			'(',')','*','+',',','-','.','/',
			'0','1','2','3','4','5','6','7',
			'8','9',':',';','<','=','>','?',
			'@','A','B','C','D','E','F','G',
			'H','I','J','K','L','M','N','O',
			'P','Q','R','S','T','U','V','W',
			'X','Y','Z','[','\\',']',' ',' ',
			' ','!','\"','#','$','%','&','\'',
			'(',')','*','+',',','-','.','/',
			'0','1','2','3','4','5','6','7',
			'8','9',':',';','<','=','>','?',
			'@','a','b','c','d','e','f','g',
			'h','i','j','k','l','m','n','o',
			'p','q','r','s','t','u','v','w',
			'x','y','z','[','\\',']',' ',' ',
			' ','!','\"','#','$','%','&','\'',
			'(',')','*','+',',','-','.','/',
			'0','1','2','3','4','5','6','7',
			'8','9',':',';','<','=','>','?'
		};

		for (int y = 0; y <= lines; y++) {
			lastchar = 0;
			tmpline.clear();
			tmp = 0;
			for (idx = 0; idx < BytesPerRow; idx++) {
				tmp = MemRead8(0x0400 + y * BytesPerRow + idx);
				if (tmp == 32 || tmp == 64 || tmp == 96) { tmp = 30 + offset; } 
				else { lastchar = idx + 1; }
				tmpline += pcchars[tmp - offset]; 
			}
			tmpline = tmpline.substr(0, lastchar);
			if (lastchar != 0) { out += tmpline; out += "\n"; }

		}
		if (out == "") { MessageBox(nullptr, "No text found on screen.", "Clipboard", 0); }
	}
	else if (BytesPerRow == 40 || BytesPerRow == 80) {
		offset = 32;
		int pcchars[] =
		{
			' ','!','\"','#','$','%','&','\'',
			'(',')','*','+',',','-','.','/',
			'0','1','2','3','4','5','6','7',
			'8','9',':',';','<','=','>','?',
			'@','A','B','C','D','E','F','G',
			'H','I','J','K','L','M','N','O',
			'P','Q','R','S','T','U','V','W',
			'X','Y','Z','[','\\',']',' ',' ',
			'^','a','b','c','d','e','f','g',
			'h','i','j','k','l','m','n','o',
			'p','q','r','s','t','u','v','w',
			'x','y','z','{','|','}','~','_',
			// CoCo 3 international glyphs as Windows-1252 codes, kept
			// as hex escapes: written as bare accented literals in a
			// UTF-8 source file they are multichar constants, which
			// compiled to the wrong bytes on MSVC and do not compile at
			// all on clang. (The entry before the final space was
			// already encoding-damaged in the original; it stays a
			// space.)
			'\xC7','\xFC','\xE9','\xE2','\xE4','\xE0','\xE5','\xE7',
			'\xEA','\xEB','\xE8','\xEF','\xEE','\xDF','\xC4','\xC2',
			'\xD3','\xE6','\xC6','\xF4','\xF6','\xF8','\xFB','\xF9',
			'\xD8','\xD6','\xDC','\xA7','\xA3','\xB1','\xBA',' ',
			' ',' ','!','\"','#','$','%','&',
			'\'','(',')','*','+',',','-','.',
			'/','0','1','2','3','4','5','6',
			'7','8','9',':',';','<','=','>',
			'?','@','A','B','C','D','E','F',
			'G','H','I','J','K','L','M','N',
			'O','P','Q','R','S','T','U','V',
			'W','X','Y','Z','[','\\',']',' ',
			' ','^','a','b','c','d','e','f',
			'g','h','i','j','k','l','m','n',
			'o','p','q','r','s','t','u','v',
			'w','x','y','z','{','|','}','~','_'
		};

		for (int y = 0; y <= lines; y++) {
			lastchar = 0;
			tmpline.clear();
			tmp = 0;
			for (idx = 0; idx < BytesPerRow * 2; idx += 2) {
				tmp = GetMem(screenstart + y * (BytesPerRow * 2) + idx);
				if (tmp == 32 || tmp == 64 || tmp == 96) { tmp = offset; }
				else { lastchar = idx / 2 + 1; }
				tmpline += pcchars[tmp - offset];
			}
			tmpline = tmpline.substr(0, lastchar);
			if (lastchar != 0) { out += tmpline; out += "\n"; }
		}
	}
	
	bool succ = SetClipboard(out);
}

void PasteBASIC() {
	codepaste = true;
	PasteText();
	codepaste = false;
}
void PasteBASICWithNew() {
	int tmp=MessageBox(nullptr, "Warning: This operation will erase the Coco's BASIC memory\nbefore pasting. Continue?", "Clipboard", MB_YESNO);
	if (tmp != 6) { return; }
	codepaste = true;
	PasteWithNew = true;
	PasteText();
	codepaste = false;
	PasteWithNew = false;
}

