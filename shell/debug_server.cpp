// See debug_server.h. What DebugMgr.cpp takes from the Windows program:
// its options, its settings, the speed throttle and the picture.

#include "debug_server.h"
#include "machine.h"
#include "defines.h"
#include "config.h"
#include "CommandLine.h"
#include "IDisplay.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

CmdLineArguments CmdArg {};

static char gBindAddress[128] = "127.0.0.1";
static char gPort[8] = "6666";

const char* DebugBindAddress() { return gBindAddress; }
const char* DebugPort()        { return gPort; }

unsigned char SetSpeedThrottle(unsigned char throttle)
{
	if (throttle != QUERY)
		EmuState.Throttle = throttle;
	return EmuState.Throttle;
}

namespace VCC
{
	int HexToUint(const char* buf)
	{
		if (*buf == '\0') return 0;
		char* end;
		const long val = std::strtol(buf, &end, 16);
		return (*end != '\0' || val < 0 || val > 0xFFFFFF) ? -1 : (int)val;
	}
}

namespace
{
	// The surface the GIME draws in, for screenshots.
	struct ShellDisplay : VCC::IDisplay
	{
		int Setup(void*, int, int, int, bool) override { return OK; }
		int Render() override { return OK; }
		int Present() override { return OK; }
		int Cleanup() override { return OK; }
		int SetOption(int, bool) override { return OK; }
		int LockSurface() override { return OK; }
		int UnlockSurface() override { return OK; }
		void DebugDrawLine(float, float, float, float, VCC::Pixel) override {}
		void DebugDrawBox(float, float, float, float, VCC::Pixel, bool) override {}

		int GetSurface(VCC::Pixel** pixels) override
		{
			*pixels = reinterpret_cast<VCC::Pixel*>(VccShell::Framebuffer);
			return OK;
		}

		int GetRect(int, Rect* area) override
		{
			*area = { 0, 0, 640, 480 };
			return OK;
		}
	};
}

VCC::IDisplay* GetDisplay()
{
	static ShellDisplay display;
	return &display;
}

namespace VccShell
{

int DebugServerOptions(int argc, char** argv)
{
	int left = 1;
	for (int i = 1; i < argc; ++i)
	{
		const bool log = std::strcmp(argv[i], "-zd") == 0;
		if (log || std::strcmp(argv[i], "-z") == 0)
		{
			CmdArg.DapEnabled = 1;
			if (log)
				CmdArg.DapLogging = 1;
		}
		else
			argv[left++] = argv[i];
	}
	return left;
}

void StartDebugServer()
{
	if (!CmdArg.DapEnabled)
		return;
	Setting().read("Debug", "BindAddress", "127.0.0.1", gBindAddress, sizeof(gBindAddress));
	Setting().read("Debug", "Port", "6666", gPort, sizeof(gPort));
	std::fprintf(stderr, "vcc-shell: starting the debug server at %s port %s\n", gBindAddress, gPort);
	VCC::EnableDebugServer(true);
}

}
