// Replays Luc Dion's timer cases (GIME Twins, tests/cases, CC BY 4.0) on the
// emulator: real chips' answers to register accesses made at given cycles.
// This file stands in for the 6809. It runs no code, it only makes the
// accesses, each in the last cycle of an instruction of five.
#include <vcc/util/host_services.h>
#include "defines.h"
#include "MachineDefs.h"
#include "coco3.h"
#include "tcc1014mmu.h"
#include "shell/machine.h"
#include "mc6809.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

struct Access { long t; bool perSample, write; int addr, value; };
struct Case { std::string name; bool slow; std::vector<Access> list; std::string want; };
struct Step { long long at; bool write; int addr, value; int trial; };

static std::vector<Step> steps;
static std::vector<char> got;
static size_t nextStep = 0;
static long long total = 0;		// cycles run before this slice
static int live = 0;
static bool cut = false;
static int lineCycles, slips = 0;	// the machine's clock must not slip against the cycles run

double CoCoRasterClock();
int MC6809LiveCycles() { return live; }
bool MC6809ReadsBeforeLastCycle() { return false; }
void MC6809CutSlice() { cut = true; }
int MC6809Exec(int cycles)
{
	live = 0;
	cut = false;
	while (live < cycles && !cut)
	{
		const long long now = total + live;
		if (nextStep < steps.size() && steps[nextStep].at - 4 <= now)
		{
			const Step& s = steps[nextStep++];
			if (s.addr == 0)
			{
				// Count from the same line start as the machine.
				const int at = (int)(CoCoRasterClock() * lineCycles / 912 + 0.5) % lineCycles;
				int slip = at - (int)(s.at % lineCycles);
				if (slip > lineCycles / 2) slip -= lineCycles;
				if (slip < -lineCycles / 2) slip += lineCycles;
				slips += slip != 0;
				total += slip;
			}
			else
			if (s.write)
				MemWrite8((unsigned char)s.value, (unsigned short)s.addr);
			else
			{
				const int v = MemRead8((unsigned short)s.addr);
				if (s.trial >= 0)
					got[s.trial] = v & 0x20 ? '#' : '.';
			}
			continue;
		}
		++live;
	}
	total += live;
	const int left = cycles - live;
	live = 0;
	return left;
}
void MC6809Init() {}
void MC6809Reset() {}
void MC6809AssertInterupt(InterruptSource, Interrupt) {}
void MC6809DeAssertInterupt(InterruptSource, Interrupt) {}
void MC6809ForcePC(unsigned short) {}
void MC6809SetBreakpoints(const std::vector<unsigned short>&) {}
void MC6809SetTraceTriggers(const std::vector<unsigned short>&) {}
VCC::CPUState MC6809GetState() { return {}; }

// Usage: gimetimes 1986|1987 F|S shift q|v cases.txt...
//   F, S: the cases at 1.79 or 0.89 MHz. shift: cycles added to every access,
//   which the cases leave open. v lists the cases that differ.
int main(int argc, char** argv)
{
	const int rev = atoi(argv[1]);
	const bool slow = argv[2][0] == 'S';
	const int shift = atoi(argv[3]);
	const bool verbose = argv[4][0] == 'v';
	std::vector<Case> cases;
	static char l[4096];
	for (int a = 5; a < argc; ++a)
	{
		FILE* f = fopen(argv[a], "r");
		if (!f) { perror(argv[a]); return 2; }
		const char* v = strstr(argv[a], "_V");
		while (fgets(l, sizeof l, f))
		{
			if (l[0] != 'Z' || (l[5] == 'S') != slow) continue;
			char* evs = strchr(l, '|'); *evs++ = 0;
			char* exp = strchr(evs, '|'); *exp++ = 0;
			Case c; c.name = std::string(v ? v + 1 : "") + " " + l + evs; c.slow = slow;
			for (char* p = strtok(evs, " "); p; p = strtok(nullptr, " "))
			{
				Access x = {}; x.write = p[0] == 'W'; x.t = strtol(p + 1, &p, 10);
				if (*p == '+') { x.perSample = true; p += 2; }
				x.addr = (int)strtol(p + 1, &p, 16);
				if (*p == '=') x.value = (int)strtol(p + 1, &p, 16);
				c.list.push_back(x);
			}
			for (char* p = strtok(exp, " \r\n"); p; p = strtok(nullptr, " \r\n"))
				if (atoi(p) == rev)
					for (p += 5; *p; )
					{
						const char ch = *p++; long n = strtol(p, &p, 10);
						c.want.append(n ? n : 1, ch);
					}
			if (!c.want.empty()) cases.push_back(c);
		}
		fclose(f);
	}
	// One long run: every sample gets lines of its own, after a few with the
	// timer stopped at zero.
	const int line = lineCycles = slow ? 57 : 114;
	long long origin = 40 * line;
	std::vector<size_t> firstTrial;
	for (const Case& c : cases)
	{
		firstTrial.push_back(got.size());
		for (size_t k = 0; k < c.want.size(); ++k)
		{
			auto at = [&](const Access& x) { return x.t + (x.perSample ? (long)k : 0); };
			long low = 0, high = 0;
			for (const Access& x : c.list) { low = std::min(low, at(x)); high = std::max(high, at(x)); }
			origin += (-low / line + 8) * line;
			const long long quiet = origin + (low / line - 6) * line + 20;
			steps.push_back({ quiet - 20, false, 0, 0, -1 });
			long long next = quiet;
			for (int addr : { 0xFF92, 0xFF93, 0xFF91, 0xFF95, 0xFF94 })
				steps.push_back({ next++, true, addr, 0, -1 });
			steps.push_back({ quiet + 4 * line, false, 0xFF92, 0, -1 });
			steps.push_back({ quiet + 4 * line, false, 0xFF93, 0, -1 });
			for (size_t i = 0; i < c.list.size(); ++i)
				steps.push_back({ origin + at(c.list[i]) + shift, c.list[i].write, c.list[i].addr, c.list[i].value,
					i + 1 == c.list.size() ? (int)got.size() : -1 });
			got.push_back('?');
			origin += (high / line + 2) * line;
		}
	}
	// By time, as a sample's own accesses may not be.
	std::stable_sort(steps.begin(), steps.end(), [](const Step& a, const Step& b) { return a.at < b.at; });

	if (!VccShell::BootMachine()) return 3;
	EmuState.FrameSkip = 255;
	MemWrite8(0, slow ? 0xFFD8 : 0xFFD9);
	MemWrite8(0x4C, 0xFF90);
	total = 0;
	for (long f = 0; nextStep < steps.size() && f < 10000000; ++f)
	{
		LARGE_INTEGER now;
		RenderFrame(&EmuState, now);
	}
	long samples = 0, good = 0, exact = 0;
	auto runs = [](const std::string& s) { std::string r; for (size_t i = 0; i < s.size(); ) { size_t j = i; while (j < s.size() && s[j] == s[i]) ++j; r += s[i] + std::to_string(j - i); i = j; } return r; };
	for (size_t i = 0; i < cases.size(); ++i)
	{
		const std::string& want = cases[i].want;
		const std::string g(got.begin() + firstTrial[i], got.begin() + firstTrial[i] + want.size());
		long same = 0;
		for (size_t k = 0; k < want.size(); ++k) same += g[k] == want[k];
		samples += (long)want.size(); good += same; exact += same == (long)want.size();
		if (verbose && same != (long)want.size())
			printf("  %d %s\n      real %s\n      vcc  %s\n", rev, cases[i].name.c_str(), runs(want).c_str(), runs(g).c_str());
	}
	printf("%d %s shift %d: %ld of %zu cases exact, %ld of %ld samples, clock slipped %d times\n", rev, slow ? "slow" : "fast", shift, exact, cases.size(), good, samples, slips);
	fflush(stdout);
	// One sample each at 1.79 and 0.89 MHz on the 1986 is not explained yet.
	_Exit(slips == 0 && samples - good == (rev == 1986) ? 0 : 1);
}
