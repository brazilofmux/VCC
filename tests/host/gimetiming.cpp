// Runs the line counter of the 1986 GIME, written out from the gates of the
// die, through whole frames, and compares GimeTiming.h with it. The gates are
// from the Tandy GIME die project's gime_vcount.v (last_n, first, final_) and
// gime_vstep (count 0 comes twice).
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
	for (int lpf : { 0, 1, 3 })
	{
		// Find the last count, then run a frame from there.
		int line = 0;
		while (!Decode(line, hz50, lpf).last) ++line;
		bool endq = false, border = true;
		int n = 0, first = -1, end = -1;
		GimeFrame frame;
		frame.Begin();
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
		if (!hz50)
			Check(NextEdgeLine(first - 1) == first && NextEdgeLine(end - 1) == end,
				"edge lines", hz50, lpf, NextEdgeLine(first - 1), first);
	}
	if (failures) return 1;
	puts("  ok: frame lengths and picture lines, 60 and 50 Hz, as the 1986 die");
	return 0;
}
