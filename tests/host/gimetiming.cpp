// Runs the line counter of the 1986 GIME, written out from the gates of the
// die, through whole frames, and compares GimeTiming.h with it. The gates are
// from the Tandy GIME die project's gime_vcount.v (last_n, first, final_) and
// gime_vstep (count 0 comes twice). Then height changes inside the frame.
#include "../../GimeTiming.h"
#include <cstdio>

using namespace GimeTiming;

static bool bits(int v, int ones, int zeros) { return (v & ones) == ones && !(v & zeros); }

struct Gates { bool last, first, end; };
static Gates Decode(int line, bool hz50, int lpf)
{
	const int b = line & 15, a = line >> 4;
	const bool b0 = bits(b, 0, 15), b3 = bits(b, 3, 12), b4 = bits(b, 4, 11), b7 = bits(b, 7, 8);
	const bool b8 = bits(b, 8, 7), b9 = bits(b, 9, 6), b14 = bits(b, 14, 1);
	const bool a1 = bits(a, 1, 14), a2 = bits(a, 2, 13), a3 = bits(a, 3, 28), a4 = bits(a, 4, 11);
	const bool a14 = bits(a, 14, 1), a15 = bits(a, 15, 0), a16 = bits(a, 16, 15), a17 = bits(a, 17, 14);
	Gates g;
	g.last = hz50 ? bits(b, 8, 0) && bits(a, 19, 0) : bits(b, 5, 0) && bits(a, 16, 0);
	switch (lpf + (hz50 ? 4 : 0))
	{
	case 0: g.first = a2 && b9; g.end = a14 && b9; break;
	case 1: g.first = a2 && b7; g.end = a14 && b14; break;
	case 3: g.first = a1 && b8; g.end = a15 && b9; break;
	case 4: g.first = a4 && b4; g.end = a16 && b4; break;
	case 5: g.first = a4 && b0; g.end = a16 && b9; break;
	case 7: g.first = a3 && b3; g.end = a17 && b4; break;
	default: g.first = g.end = false;	// decoded, but not connected
	}
	return g;
}

static int failures = 0;
static void Check(bool ok, const char* what, bool hz50, int lpf, int got, int want)
{
	if (ok) return;
	printf("  FAIL: %s, %d Hz, height setting %d: VCC %d, die %d\n", what, hz50 ? 50 : 60, lpf, got, want);
	++failures;
}

int main()
{
	for (int hz50 = 0; hz50 < 2; ++hz50)
	for (int lpf : { 0, 1, 2, 3 })
	{
		// Find the last count, then run a frame from there.
		int line = 0;
		while (!Decode(line, hz50, lpf).last) ++line;
		bool endq = false, border = true;
		int n = 0, first = -1, end = -1;
		GimeFrame frame;
		const PictureLines setting = PictureFor(lpf, hz50, false);
		do
		{
			const Gates g = Decode(line, hz50, lpf);
			if (g.first) { border = false; first = n; }
			if (g.end) { border = true; end = n; }
			frame.BeginLine(n, setting);
			Check(frame.InPicture() == !border, "picture latch on line", hz50, lpf, n, n);
			line = endq || g.last ? 0 : line + 1;
			endq = g.last;
			++n;
		} while (!Decode(line, hz50, lpf).last && n < 1000);
		Check(FrameLines(hz50) == n, "lines in a frame", hz50, lpf, FrameLines(hz50), n);
		Check(setting.first == first, "first line", hz50, lpf, setting.first, first);
		Check(setting.end == end, "end line", hz50, lpf, setting.end, end);
	}
	// NextFrameEnd skips the lines that end no frame.
	for (int hz50 = 0; hz50 < 2; ++hz50)
		for (int line = -1; line < 330; ++line)
		{
			int end = line + 1;
			while (!FrameEnds(end, hz50))
				++end;
			Check(NextFrameEnd(line, hz50) == end, "next end of a frame", hz50, 0, NextFrameEnd(line, hz50), end);
		}

	// Where a frame ends once it is past the end of a 60 Hz one, with the 50
	// Hz bit of the moment.
	for (int hz50 = 0; hz50 < 2; ++hz50)
		for (int line = FrameLines(false); line < 330; ++line)
			Check(FrameEnds(line, hz50) == Decode(line - 2, hz50, 0).last, "end of the frame", hz50, 0, line, line);

	// Height settings changed inside the frame, 60 Hz: what Luc Dion measured
	// on a 1986 and a 1987 (gime-measurements, section 13), in lines from
	// field sync. -1 = never.
	struct { int from[3], height[3]; int first, end; bool picture; } mixed[] = {
		{ { 0, 100, 999 }, { 3, 0, 0 }, 26, 235, false },
		{ { 0, 100, 999 }, { 0, 3, 0 }, 43, 251, false },
		{ { 0, 100, 245 }, { 0, 2, 3 }, 43, 251, false },
		{ { 0, 100, 245 }, { 0, 2, 0 }, -1, -1, true },
		{ { 0, 120, 999 }, { 2, 0, 0 }, -1, -1, false },
	};
	for (auto& m : mixed)
	{
		GimeFrame frame;
		int first = -1, end = -1;
		for (int f = 0; f < 4; ++f)
		{
			first = end = -1;
			for (int line = 0; line < FrameLines(false); ++line)
			{
				const int now = line < m.from[1] ? 0 : line < m.from[2] ? 1 : 2;
				const auto edge = frame.BeginLine(line, PictureFor(m.height[now], false, false));
				if (edge == GimeFrame::Edge::First) first = line;
				if (edge == GimeFrame::Edge::End) end = line;
			}
		}
		Check(first == m.first && end == m.end && frame.InPicture() == m.picture,
			"changed inside the frame", false, m.height[0], end, m.end);
	}
	if (failures) return 1;
	puts("  ok: frame lengths and picture lines, 60 and 50 Hz, as the 1986 die");
	puts("  ok: height changed inside the frame, as measured on both chips");
	return 0;
}
