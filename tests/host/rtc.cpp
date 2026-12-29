// The "read only" setting of the hard disk's clock: a CoCo program may set the
// host's clock only with the setting off. The clock code is compiled here with
// SetLocalTime replaced, so this never touches the real clock.
#include <vcc/util/host_services.h>
#include <cstdio>

static int gTimesSet = 0;
static SYSTEMTIME gTime;
static int CatchLocalTime(const SYSTEMTIME* time)
{
	++gTimesSet;
	gTime = *time;
	return 1;
}
#define SetLocalTime CatchLocalTime
#include "../../libcommon/vcc/devices/cloud9.cpp"
#undef SetLocalTime

using VCC::Device::rtc::cloud9;

static void Send(cloud9& clock, unsigned long long bits)
{
	for (int i = 0; i < 64; ++i)
		clock.read_port(0x78 + ((bits >> i) & 1));
}

// How often the host's clock is set when a program sets the CoCo's.
static int SetTheTime(cloud9& clock)
{
	gTimesSet = 0;
	Send(clock, 0x5CA33AC55CA33AC5ull);	// the cookie
	Send(clock, 0x9912310523595900ull);	// 1999-12-31 23:59:59, 24 hours
	return gTimesSet;
}

int main()
{
	int fails = 0;
	auto expect = [&](const char* what, int got, int want)
	{
		if (got == want) return;
		printf("  FAIL: %s: set %d times, want %d\n", what, got, want);
		++fails;
	};

	static cloud9 untouched, readOnly, writable;
	expect("setting never given", SetTheTime(untouched), 0);
	readOnly.set_read_only(true);
	expect("read only", SetTheTime(readOnly), 0);
	writable.set_read_only(false);
	expect("not read only", SetTheTime(writable), 1);
	if (gTime.wMonth != 12 || gTime.wDay != 31 || gTime.wHour != 23 || gTime.wMinute != 59)
	{
		printf("  FAIL: wrong time: %d-%d %d:%d\n", gTime.wMonth, gTime.wDay, gTime.wHour, gTime.wMinute);
		++fails;
	}
	writable.set_read_only(true);
	expect("read only again", SetTheTime(writable), 0);
	return fails != 0;
}
