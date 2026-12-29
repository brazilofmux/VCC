/*
Copyright 2026 by the VCC Project Contributors.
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

// See machine.h. The boot sequence mirrors DoHardReset() in Vcc.cpp.

#include "machine.h"
#include "defines.h"
#include "MachineDefs.h"
#include "tcc1014mmu.h"
#include "tcc1014registers.h"
#include "tcc1014graphics.h"
#include "gimex.h"
#include "mc6821.h"
#include "coco3.h"
#include "hd6309.h"
#include "mc6809.h"
#include "pakinterface.h"
#include <vcc/bus/cartridge_messages.h>
#include "joystickinput.h"
#include "Vcc.h"
#include "Event.h"
#include "CommandQueue.h"
#include <vcc/util/settings.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

// Globals normally owned by Vcc.cpp (the Win32 shell).
SystemState EmuState;
void (*CPUInit)() = nullptr;
int  (*CPUExec)(int) = nullptr;
void (*CPUReset)() = nullptr;
void (*CPUAssertInterupt)(InterruptSource, Interrupt) = nullptr;
void (*CPUDeAssertInterupt)(InterruptSource, Interrupt) = nullptr;
void (*CPUForcePC)(unsigned short) = nullptr;
void (*CPUSetBreakpoints)(const std::vector<unsigned short>&) = nullptr;
void (*CPUSetTraceTriggers)(const std::vector<unsigned short>&) = nullptr;
VCC::CPUState (*CPUGetState)() = nullptr;

// ---- config.cpp replacements ----

// Config lives at $XDG_CONFIG_HOME/vcc/vcc.ini (~/.config/vcc/vcc.ini) -
// same file format as the Windows build, sensible host location.
// VCC_INI overrides the whole path: benchmark and test harnesses point
// it at purpose-built configs without touching the user's.
void GetIniFilePath(char* path)
{
	if (const char* ini = std::getenv("VCC_INI"))
	{
		std::strncpy(path, ini, MAX_PATH - 1);
		path[MAX_PATH - 1] = '\0';
		return;
	}
	const char* xdg = std::getenv("XDG_CONFIG_HOME");
	std::string dir = (xdg && *xdg) ? xdg
	                                : std::string(std::getenv("HOME") ? std::getenv("HOME") : ".") + "/.config";
	dir += "/vcc/vcc.ini";
	std::strncpy(path, dir.c_str(), MAX_PATH - 1);
	path[MAX_PATH - 1] = '\0';
}

VCC::Util::settings& Setting()
{
	static VCC::Util::settings* instance = [] {
		char path[MAX_PATH];
		GetIniFilePath(path);
		return new VCC::Util::settings(path);
	}();
	return *instance;
}

void GetExtRomPath(char* path)
{
	// Command line first; otherwise the same vcc.ini key the Windows
	// config dialog writes, so a bare launch finds the ROM regardless
	// of the working directory.
	if (VccShell::RomPathOverride[0] != '\0')
	{
		std::strncpy(path, VccShell::RomPathOverride, MAX_PATH - 1);
		path[MAX_PATH - 1] = '\0';
		return;
	}
	Setting().read("Misc", "ExternalBasicImage", "", path, MAX_PATH);
}

int GetPaletteType()
{
	return 1;   // RGB
}

// ---- Vcc.cpp shell functions the chipset calls ----

void SetCPUMultiplyerFlag(unsigned char double_speed)
{
	// Functional: the GIME's $FF91 speed poke must work in every shell.
	EmuState.DoubleSpeedFlag = double_speed;
	SetupClock();
}

void SetupClock()
{
	const int mult = (EmuState.OverclockFlag) ? EmuState.DoubleSpeedMultiplyer : 2;
	SetClockSpeed(!EmuState.DoubleSpeedFlag ? 1 :
		EmuState.GimeXTurboFlag ? (mult * 3) / 2 : mult * EmuState.TurboSpeedFlag);
}

void SetTurboMode(unsigned char data)
{
	EmuState.TurboSpeedFlag = data + 1;
	if (EmuState.DoubleSpeedFlag)
		SetCPUMultiplyerFlag(EmuState.DoubleSpeedFlag);
}

namespace VccShell
{

char RomPathOverride[512] = "";
unsigned int Framebuffer[640 * 480];

void HardResetMachine()
{
	EmuState.RamBuffer = MmuInit(EmuState.RamSize);
	EmuState.WRamBuffer = (unsigned short*)EmuState.RamBuffer;
	if (EmuState.RamBuffer == nullptr)
		return;

	if (EmuState.CpuType == 1)
	{
		CPUInit             = HD6309Init;
		CPUExec             = HD6309Exec;
		CPUReset            = HD6309Reset;
		CPUAssertInterupt   = HD6309AssertInterupt;
		CPUDeAssertInterupt = HD6309DeAssertInterupt;
		CPUForcePC          = HD6309ForcePC;
		CPUSetBreakpoints   = HD6309SetBreakpoints;
		CPUGetState         = HD6309GetState;
		CPUSetTraceTriggers = HD6309SetTraceTriggers;
	}
	else
	{
		CPUInit             = MC6809Init;
		CPUExec             = MC6809Exec;
		CPUReset            = MC6809Reset;
		CPUAssertInterupt   = MC6809AssertInterupt;
		CPUDeAssertInterupt = MC6809DeAssertInterupt;
		CPUForcePC          = MC6809ForcePC;
		CPUSetBreakpoints   = MC6809SetBreakpoints;
		CPUGetState         = MC6809GetState;
		CPUSetTraceTriggers = MC6809SetTraceTriggers;
	}

	PiaReset();
	mc6883_reset();
	CPUInit();
	CPUReset();
	// Upstream split the old GimeReset into renderer, register, and
	// timing state; Vcc.cpp's DoHardReset calls all three, so we do too.
	gGimeGpu.GimeReset();
	GimeRegistersReset();
	MiscReset();
	UpdateBusPointer();
	EmuState.TurboSpeedFlag = 1;
	GimeXReset();
	ResetBus(true);		// hard reset = power cycle for carts
	SetCPUMultiplyerFlag(0);
	SetClockSpeed(1);
}

// Host side of the WM_VCC_* message bridge (see VccHostWindow in
// host_services.h): the same cases as Vcc.cpp's window procedure, so the
// MultiPak loads, unloads and selects its slot cartridges through
// pakinterface exactly as on Windows. Unknown messages return 0, which is
// what the shim did for everything before.
static LRESULT HostDispatch(UINT msg, WPARAM wParam, LPARAM lParam)
{
	switch (msg)
	{
	case WM_VCC_FATAL:
		std::fprintf(stderr, "vcc-shell: fatal error reported by a cartridge (code %u)\n",
		             (unsigned)wParam);
		std::exit(1);
	case WM_VCC_CPU_RESET:
		if (EmuState.EmulationRunning)
			EmuState.ResetPending = 2;
		return 0;
	case WM_VCC_SOFT_RESET:
		if (EmuState.EmulationRunning)
			EmuState.ResetPending = 1;
		return 0;
	case WM_VCC_SET_ACTIVE_SLOT:
		return SetActiveSlot(static_cast<uint32_t>(wParam));
	case WM_VCC_UNLOAD_SLOT:
		return UnloadSlot(static_cast<uint32_t>(wParam));
	case WM_VCC_LOAD_SLOT:
		return LoadSlot(static_cast<uint32_t>(wParam),
		                reinterpret_cast<const CartLoadRequest*>(lParam));
	case WM_VCC_GET_CART_NAME:
		return GetSlotCartName(static_cast<uint32_t>(wParam),
		                       reinterpret_cast<CartNameReply*>(lParam));
	case WM_VCC_GET_CART_DESCRIPT:
		return GetSlotCartDescript(static_cast<uint32_t>(wParam),
		                           reinterpret_cast<CartDescReply*>(lParam));
	default:   // WM_VCC_UPD_MENU and the rest: no menus here
		return 0;
	}
}
#ifdef _WIN32
// On Windows the cartridges call the real SendMessage, so the bridge is a
// message-only window. The shell is single-threaded, so SendMessage from a
// cartridge reaches HostWndProc synchronously, like the VccHostWindow shim.
static LRESULT CALLBACK HostWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
	if (msg >= WM_VCC_FATAL && msg <= WM_VCC_GET_CART_DESCRIPT)
		return HostDispatch(msg, wParam, lParam);
	return DefWindowProcA(hwnd, msg, wParam, lParam);
}

static HWND HostWindow()
{
	static HWND hwnd = nullptr;
	if (!hwnd)
	{
		WNDCLASSA wc {};
		wc.lpfnWndProc = HostWndProc;
		wc.hInstance = GetModuleHandleA(nullptr);
		wc.lpszClassName = "VccShellHost";
		RegisterClassA(&wc);
		hwnd = CreateWindowExA(0, wc.lpszClassName, "", 0, 0, 0, 0, 0,
		                       HWND_MESSAGE, nullptr, wc.hInstance, nullptr);
	}
	return hwnd;
}
#else
static VccHostWindow gHostWindow { HostDispatch };
#endif

void HandleReset()
{
	if (EmuState.ResetPending != 2)
		return;
	VCC::gEvents.Reset();
	HardResetMachine();
	EmuState.ResetPending = 0;
	VCC::gEmuOnReset.Execute();
}

bool BootMachine()
{
	// Before any cartridge loads: cartridges keep the handle they are
	// initialized with, and the MultiPak sends its slot loads at start().
#ifdef _WIN32
	EmuState.hMsgProxy = HostWindow();
#else
	EmuState.hMsgProxy = &gHostWindow;
#endif
	EmuState.WindowHandle = EmuState.hMsgProxy;
	EmuState.Throttle = 1;
	EmuState.RamSize = (unsigned char)Setting().read("Memory", "RamSize", 1);
	EmuState.CpuType = (unsigned char)Setting().read("CPU", "CpuType", 1);
	SetGimeXEnabled(Setting().read("CPU", "GimeX", 0) != 0);
	SetGime87(Setting().read("CPU", "GimeRevision", 0) != 0);
	EmuState.FrameSkip = 1;
	EmuState.EmulationRunning = 1;
	EmuState.BitDepth = 3;          // 32-bit XRGB8888 surface
	EmuState.PTRsurface32 = Framebuffer;
	EmuState.SurfacePitch = 640;
	// The border painters size themselves from WindowSize (the Windows
	// shell fills it from the DirectX surface). Left at zero they paint
	// nothing, so a screen-geometry change leaves stale pixels in the
	// border region (e.g. slivers of the NitrOS-9 boot screen after its
	// 199-line mode gives way to the 192-line term window).
	EmuState.WindowSize = { 640, 480 };

	// Joystick configuration, same keys the Windows config dialog
	// writes. UseMouse: 0=keyboard 1=mouse 2=audio 3=hardware stick;
	// HiResDevice: 0=lowres 1=software 2=tandy 3=ccmax.
	LeftJS.UseMouse  = (unsigned char)Setting().read("LeftJoyStick",  "UseMouse", 1);
	LeftJS.HiRes     = (unsigned char)Setting().read("LeftJoyStick",  "HiResDevice", 0);
	RightJS.UseMouse = (unsigned char)Setting().read("RightJoyStick", "UseMouse", 1);
	RightJS.HiRes    = (unsigned char)Setting().read("RightJoyStick", "HiResDevice", 0);

	HardResetMachine();
	if (EmuState.RamBuffer == nullptr)
		return false;

	// Load the boot cartridge the same way Vcc.cpp does at startup.
	char onboot[MAX_PATH] = "";
	Setting().read("Module", "OnBoot", "", onboot, MAX_PATH);
	if (onboot[0] != '\0')
	{
		const auto status = PakLoadCartridge(onboot);
		std::fprintf(stderr, "vcc-shell: OnBoot module %s -> %s\n", onboot,
		             status == VCC::Core::cartridge_loader_status::success
		                 ? "loaded" : "FAILED");
		if (EmuState.ResetPending == 2)
		{
			HardResetMachine();
			EmuState.ResetPending = 0;
		}
	}
	return true;
}

}
