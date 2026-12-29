#pragma once

#include "DebugMgr.h"

// The debug server for Visual Studio Code (Dap.cpp, DebugMgr.cpp) in the
// portable front ends. docs/debugging has the setup; -z starts it, -zd also
// logs what is said to stderr. [Debug] BindAddress and Port in vcc.ini are the
// Windows program's, 127.0.0.1 and 6666 if not set.

namespace VccShell
{
	// Takes -z and -zd out of the arguments, returns how many are left.
	int DebugServerOptions(int argc, char** argv);

	// Starts the server if -z was given. VCC::EnableDebugServer(false) ends it.
	void StartDebugServer();
}
