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
#include "defines.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include <set>
#include "tcc1014mmu.h"
#include "iobus.h"
#include "config.h"
#include "tcc1014graphics.h"
#include "tcc1014registers.h"
#include "gimex.h"
#include "pakinterface.h"
#include <vcc/util/logger.h>
#include <vcc/util/RomDatabase.h>
#include <vcc/util/RomBlockStore.h>
#include <vcc/util/RomAnalyzer.h>
#include "hd6309.h"
#include <vcc/util/FileOps.h>


// Block cache invalidation callbacks (set by active CPU engine)
BlockInvalidateFunc gBlockInvalidate = nullptr;
BlockInvalidateAllFunc gBlockInvalidateAll = nullptr;

// Identification of the loaded internal ROM. Filled by LoadRom() after
// fingerprinting and read by the CPU engine to look up pre-built blocks
// in RomBlockStore at reset time.
static unsigned int   g_internal_rom_fingerprint = 0;
static unsigned short g_internal_rom_base        = 0x8000;  // CoCo3 internal ROM base
static unsigned int   g_internal_rom_size        = 0;

unsigned int   GetInternalRomFingerprint() { return g_internal_rom_fingerprint; }
unsigned short GetInternalRomBase()        { return g_internal_rom_base; }
unsigned int   GetInternalRomSize()        { return g_internal_rom_size; }

// Fast instruction-fetch cache. See tcc1014mmu.h for the docs.
// gFetchPageMask = 0xFFFFFFFF is a sentinel that no real address matches,
// so the fast path safely falls into the slow path when the cache is empty.
unsigned char* gFetchPagePtr = nullptr;
unsigned int   gFetchPageMask = 0xFFFFFFFFu;

unsigned char* gJitReadBanks[8];
unsigned char* gJitWriteBanks[8];
static void RebuildJitBanks();

static inline void InvalidateFetchCache()
{
	gFetchPageMask = 0xFFFFFFFFu;
	// gFetchPagePtr is left dangling on purpose; the mask check guards it.
	RebuildJitBanks();
}

static unsigned char *MemPages[1024];
static unsigned short MemPageOffsets[1024];
static unsigned char *memory=nullptr;	//Emulated RAM
static unsigned char *InternalRomBuffer=nullptr;
static unsigned char MmuTask=0;		// $FF91 bit 0
static unsigned char MmuEnabled=0;	// $FF90 bit 6
static unsigned char RamVectors=0;	// $FF90 bit 3
static unsigned char MmuState=0;	// Composite variable handles MmuTask and MmuEnabled
static unsigned char RomMap=0;		// $FF90 bit 1-0
static unsigned char MapType=0;		// $FFDE/FFDF toggle Map type 0 = ram/rom
static unsigned short MmuRegisters[4][8];	// $FFA0 - FFAF
static unsigned int MemConfig[4]={0x20000,0x80000,0x200000,0x800000};
static unsigned short RamMask[4]={15,63,255,1023};
static unsigned char StateSwitch[4]={8,56,56,56};
static unsigned char VectorMask[4]={15,63,63,63};
static unsigned char VectorMaska[4]={12,60,60,60};
static unsigned int VidMask[4]={0x1FFFF,0x7FFFF,0x1FFFFF,0x7FFFFF};
static unsigned char CurrentRamConfig=1;
static unsigned short MmuPrefix=0;
static unsigned int RamSize=0;
std::atomic_bool mem_initializing;

void UpdateMmuArray();

// See tcc1014mmu.h. Mirrors MemRead8/MemWrite8's fast-path conditions
// exactly: a read bank is direct when MemPageOffsets[page]==1 (RAM or
// mapped internal ROM); a write bank additionally requires MemWrite8's
// writability test (MapType, or the page outside the vector-ROM
// window). Bank 7 stays null - $E000-$FFFF contains the $FE00+ vector/
// port region, which must always take the C path.
static void RebuildJitBanks()
{
	for (int i = 0; i < 7; ++i)
	{
		const unsigned short page = MmuRegisters[MmuState][i];
		unsigned char* base =
			(MemPageOffsets[page] == 1) ? MemPages[page] : nullptr;
		gJitReadBanks[i] = base;
		const bool writable = MapType ||
			(page < VectorMaska[CurrentRamConfig]) ||
			(page > VectorMask[CurrentRamConfig]);
		gJitWriteBanks[i] = writable ? base : nullptr;
	}
	gJitReadBanks[7] = nullptr;
	gJitWriteBanks[7] = nullptr;
}

/*****************************************************************************************
* MmuInit Initilize and allocate memory for RAM Internal and External ROM Images.        *
* Copy Rom Images to buffer space and reset GIME MMU registers to 0                      *
* Returns nullptr if any of the above fail.                                              *
*****************************************************************************************/
unsigned char * MmuInit(unsigned char RamConfig)
{
	// Simple flag to reduce possibility of conflict with SafeMemRead8()
	// which debugger uses to access CPU ram. Without it the Memory Display
	// window will occasionally crash VCC when MmuInit runs due to F9 toggle
	// or MemSize config change. Issue does not seem to justify a section lock
	mem_initializing = true;

	unsigned int Index1=0;
	RamSize=MemConfig[RamConfig];
	CurrentRamConfig=RamConfig;
	if (memory != nullptr)
		free(memory);

	memory=(unsigned char *)malloc(RamSize);
	if (memory==nullptr) {
		mem_initializing = false;
		RamSize = 0;
		return nullptr;
	}

	// initialize ram which could contain anything really.
	// note: wildcatting accesses uninitialized memory and so
	// depends on what happens here. this gives a checkboard pattern
	// starting with ones and swapping the pattern every 256 bytes.
	uint32_t v = 0xFFFFFFFF;
	for (size_t i = 0; i < RamSize; i += 4)
	{
		if ((i & 0xFF) != 0)
			v ^= 0xFFFFFFFF;
		*(uint32_t*)(memory + i) = v;
	}

	gGimeGpu.SetVidMask(VidMask[CurrentRamConfig]);
	if (InternalRomBuffer != nullptr)
		free(InternalRomBuffer);
	InternalRomBuffer=nullptr;
	InternalRomBuffer=(unsigned char *)malloc(0x8000);

	if (InternalRomBuffer == nullptr) {
		mem_initializing = false;
		return nullptr;
	}

	memset(InternalRomBuffer,0xFF,0x8000);
	LoadRom();
	MmuReset();
	mem_initializing = false;
	return memory;
}

void MmuReset()
{
	unsigned int Index1=0,Index2=0;
	MmuTask=0;
	MmuEnabled=0;
	RamVectors=0;
	MmuState=0;
	RomMap=0;
	MapType=0;
	MmuPrefix=0;
	for (Index1=0;Index1<8;Index1++)
		for (Index2=0;Index2<4;Index2++)
			MmuRegisters[Index2][Index1]=Index1+StateSwitch[CurrentRamConfig];

	for (Index1=0;Index1<1024;Index1++)
	{
		MemPages[Index1]=memory+( (Index1 & RamMask[CurrentRamConfig]) *0x2000);
		MemPageOffsets[Index1]=1;
	}
	// NOT SetRomMap(0)/SetMapType(0): those early-return on "no change",
	// and RomMap/MapType were just zeroed above - so the calls would skip
	// UpdateMmuArray and leave the ROM pages unmapped after reset. The
	// 6309 masked this for a long time because its prepopulated block
	// cache executes the boot ROM from decoded blocks (no fetches) until
	// the GIME writes rebuild the map; the 6809 fetches honestly and
	// derailed on instruction one.
	UpdateMmuArray();
	InvalidateFetchCache();
	return;
}

VCC::MMUState GetMMUState()
{
	VCC::MMUState state;

	state.ActiveTask = MmuTask;
	state.Enabled = MmuEnabled != 0;

	for (auto i = 0U; i < state.Task0.size(); ++i)
	{
		state.Task0[i] = MmuRegisters[0][i];
		state.Task1[i] = MmuRegisters[1][i];
	}

	state.RamVectors = RamVectors;
	state.RomMap = RomMap;

	return state;
}

void GetMMUPage(size_t page, std::array<unsigned char, 8192>& outBuffer)
{
	auto offset = page * 8192;
	std::copy(memory + offset, memory + offset + outBuffer.size(), outBuffer.begin());
}


void SetVectors(unsigned char data)
{
	RamVectors=!!data; //Bit 3 of $FF90 MC3
	return;
}

void SetMmuRegister(unsigned char Register,unsigned char data)
{
	unsigned char BankRegister,Task;
	BankRegister = Register & 7;
	Task=!!(Register & 8);
	unsigned short newValue = MmuPrefix | (data & RamMask[CurrentRamConfig]);
	if (MmuRegisters[Task][BankRegister] == newValue)
		return;  // no actual change - skip the cache invalidations
	MmuRegisters[Task][BankRegister] = newValue;
	InvalidateFetchCache();
	if (gBlockInvalidateAll) gBlockInvalidateAll();
	return;
}

void SetRomMap(unsigned char data)
{
	unsigned char newRomMap = data & 3;
	if (newRomMap == RomMap)
		return;  // no actual change - skip the cache invalidations
	RomMap = newRomMap;
	UpdateMmuArray();
	InvalidateFetchCache();
	if (gBlockInvalidateAll) gBlockInvalidateAll();
	return;
}

void SetMapType(unsigned char type)
{
	if (type == MapType)
		return;  // no actual change
	MapType=type;
	UpdateMmuArray();
	InvalidateFetchCache();
	if (gBlockInvalidateAll) gBlockInvalidateAll();
	return;
}

void Set_MmuTask(unsigned char task)
{
	if (task == MmuTask)
		return;  // no actual change
	MmuTask=task;
	MmuState= (!MmuEnabled)<<1 | MmuTask;
	InvalidateFetchCache();
	if (gBlockInvalidateAll) gBlockInvalidateAll();
	return;
}

void Set_MmuEnabled (unsigned char usingmmu)
{
	if (usingmmu == MmuEnabled)
		return;  // no actual change
	MmuEnabled=usingmmu;
	MmuState= (!MmuEnabled)<<1 | MmuTask;
	InvalidateFetchCache();
	if (gBlockInvalidateAll) gBlockInvalidateAll();
	return;
}

unsigned char GetMmuTask()
{
	return MmuTask;
}
 
unsigned char * Getint_rom_pointer()
{
	return InternalRomBuffer;
}

// LoadRom() loads Coco3.rom. It is called by MmuInit() here
// and by SoftReset() in Vcc.c. If LoadRom() fails VCC can not run.
void LoadRom()
{
	char RomPath[MAX_PATH]={};
	unsigned short index=0;
	FILE *hFile;

	GetExtRomPath(RomPath);
	if (*RomPath == '\0') {
		GetModuleFileName(nullptr, RomPath, MAX_PATH);
		PathRemoveFileSpec(RomPath);
#ifdef _WIN32
		strncat(RomPath, "\\coco3.rom", MAX_PATH - strlen(RomPath) - 1);
#else
		strncat(RomPath, "/coco3.rom", MAX_PATH - strlen(RomPath) - 1);
#endif
	}

	if ((hFile = fopen(RomPath,"rb")) != nullptr) {
		// Read up to 32KB. Use fgetc's EOF return value as the loop
		// terminator - feof only flips after a failed read and would
		// leave a stray 0xFF at the end of the buffer for ROMs smaller
		// than 32KB.
		int c;
		while (index < 0x8000 && (c = fgetc(hFile)) != EOF) {
			InternalRomBuffer[index++] = (unsigned char)c;
		}
		fclose(hFile);
	}
	if ((hFile == nullptr) | (index == 0)) {
		MessageBox(nullptr,
				"coco3.rom load failed\n"
				"Close this then\n"
				"check ROM path.\n",
				"Error", MB_TASKMODAL | MB_TOPMOST | MB_SETFOREGROUND);
		return;
	}

	// Identify the loaded ROM by content fingerprint and log the result.
	// Unknown ROMs are still usable - identification is currently just for
	// observability and as the key for the future block analyzer.
	VCC::RomInfo info = VCC::IdentifyRom(InternalRomBuffer, index);
	{
		char dbg[256];
		snprintf(dbg, sizeof(dbg),
			"[ROM] internal: %s size=%u crc=0x%08X path=%s\n",
			info.name, (unsigned)info.size, info.fingerprint, RomPath);
		OutputDebugStringA(dbg);
	}

	// Stash the fingerprint and base so the CPU engine can look up
	// pre-built blocks for this ROM at reset time.
	g_internal_rom_fingerprint = info.fingerprint;
	g_internal_rom_base        = 0x8000;
	g_internal_rom_size        = (unsigned int)index;

	// Reachability analysis: trace the ROM from its standard 6809 vectors
	// AND linear-sweep every byte. The union becomes pre-built blocks in
	// RomBlockStore, ready for the CPU engine to drain into the live
	// block cache at reset.
	if (index == 0x8000)  // 32KB ROM is the only one whose vectors live in-ROM
	{
		const uint16_t kRomBase = 0x8000;

		auto seeds = VCC::ReadStandardVectors(InternalRomBuffer, index, kRomBase);
		auto staticResult = VCC::AnalyzeRom(InternalRomBuffer, index, kRomBase, seeds);
		auto sweepResult  = VCC::AnalyzeRomLinearSweep(InternalRomBuffer, index, kRomBase);

		// Union the two entry sets.
		std::set<uint16_t> unionEntries = sweepResult.entry_offsets;
		for (uint16_t off : staticResult.entry_offsets)
			unionEntries.insert(off);

		// Build PrebuiltBlock descriptors from each entry offset and
		// stash them in the store keyed by ROM fingerprint. The CPU
		// engine looks them up at reset and rehydrates them via
		// DecodeBlock into the live BlockCache.
		auto blocks = VCC::BuildPrebuiltBlocks(InternalRomBuffer, index,
		                                       kRomBase, unionEntries);
		VCC::GetRomBlockStore().AddRomBlocks(info.fingerprint, kRomBase,
		                                     std::move(blocks));

		char dbg[320];
		snprintf(dbg, sizeof(dbg),
			"[ANALYZE] internal: static=%u sweep=%u union=%u/%u prebuilt=%u\n",
			(unsigned)staticResult.entry_offsets.size(),
			(unsigned)sweepResult.entry_offsets.size(),
			(unsigned)unionEntries.size(), (unsigned)index,
			(unsigned)VCC::GetRomBlockStore().Lookup(info.fingerprint)->blocks.size());
		OutputDebugStringA(dbg);
	}

	return;
}

// Coco3 MMU Code
unsigned char MemRead8( unsigned short address)
{
	if (address<0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address>>13];
		if (MemPageOffsets[page]==1)
			return(MemPages[page][address & 0x1FFF]);
		return( PackMem8Read( MemPageOffsets[page] + (address & 0x1FFF) ));
	}
	if (address>0xFEFF)
		return (port_read(address));
	if (RamVectors)	//Address must be $FE00 - $FEFF
		return(memory[(0x2000*VectorMask[CurrentRamConfig])|(address & 0x1FFF)]);
	unsigned short page = MmuRegisters[MmuState][address>>13];
	if (MemPageOffsets[page]==1)
		return(MemPages[page][address & 0x1FFF]);
	return( PackMem8Read( MemPageOffsets[page] + (address & 0x1FFF) ));
}

// Slow path for MemFetch8. Called when the cached fetch page doesn't cover
// the requested address. If the address lives in a RAM page, we resolve it
// once, populate the cache, and return the byte. If it lives in ROM, a port,
// or the vector area, we fall through to the full MemRead8 without caching
// (those addresses are rare for instruction fetches and the slow path is
// fine for them).
unsigned char MemFetch8_Slow(unsigned short address)
{
	if (address < 0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address >> 13];
		if (MemPageOffsets[page] == 1)
		{
			gFetchPagePtr  = MemPages[page];
			gFetchPageMask = (unsigned int)(address & 0xE000);
			return gFetchPagePtr[address & 0x1FFF];
		}
	}
	return MemRead8(address);
}

// Debugger does not want to do port reads that change state
unsigned char SafeMemRead8(unsigned short address)
{
	// Do nothing if memory is in initializing state
	if (mem_initializing) return 0;
	// Filter port reads that are not GIME or SAM
	if ((address > 0xFEFF) && (address < 0xFF90)) return memory[address];
	// Return gime registers without state change, e.g. ff92/ff93 change state
	if (address >= 0xFF90 && address <= 0xFFBF) return SafeGimeRead((uint8_t)(address&0xFF));
	// GIME-X DMA data port reads auto-increment
	if (address >= 0xFF00 && GimeXOwnsPort((uint8_t)(address & 0xFF))) return GimeXSafeRead((uint8_t)(address & 0xFF));
	// Otherwise use normal MMU MemRead8
	return MemRead8(address);
}

void MemWrite8(unsigned char data,unsigned short address)
{
	// Temporary diagnostic (VCC_LOG_WRITES=N): log the first N writes
	// so two runs' guest-visible write streams can be diffed.
	static long log_writes = -1;
	if (log_writes != 0)
	{
		if (log_writes < 0)
		{
			const char* lw = getenv("VCC_LOG_WRITES");
			log_writes = lw ? atol(lw) : 0;
		}
		if (log_writes > 0)
		{
			--log_writes;
			fprintf(stderr, "W %04X %02X\n", address, data);
		}
	}
	if (address<0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address>>13];
		if (MapType | (page <VectorMaska[CurrentRamConfig]) | (page > VectorMask[CurrentRamConfig]))
		{
			MemPages[page][address & 0x1FFF]=data;
			if (gBlockInvalidate)
				gBlockInvalidate(address);
		}
		else
			PackMem8Write(address, data);	// ROM space: carts may decode the write
		return;
	}
	if (address>0xFEFF)
	{
		port_write(data,address);
		return;
	}
	if (RamVectors)	//Address must be $FE00 - $FEFF
	{
		memory[(0x2000 * VectorMask[CurrentRamConfig]) | (address & 0x1FFF)] = data;
		if (gBlockInvalidate)
			gBlockInvalidate(address);
	}
	else
	{
		unsigned short page = MmuRegisters[MmuState][address >> 13];
		if (MapType | (page < VectorMaska[CurrentRamConfig]) | (page > VectorMask[CurrentRamConfig]))
		{
			MemPages[page][address & 0x1FFF] = data;
			if (gBlockInvalidate)
				gBlockInvalidate(address);
		}
		else
		{
			PackMem8Write(address, data);
		}
	}

	return;
}

// Returns TRUE if address is writable RAM (Not Cart, Not a Port)
bool MemCheckWrite(unsigned short address)
{
	if (address<0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address>>13];
		if (MapType | (page <VectorMaska[CurrentRamConfig]) | (page > VectorMask[CurrentRamConfig]))
			return true;
	}
	return false;
}

unsigned char __fastcall fMemRead8( unsigned short address)
{
	if (address<0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address>>13];
		if (MemPageOffsets[page]==1)
			return(MemPages[page][address & 0x1FFF]);
		return( PackMem8Read( MemPageOffsets[page] + (address & 0x1FFF) ));
	}
	if (address>0xFEFF)
		return (port_read(address));
	if (RamVectors)	//Address must be $FE00 - $FEFF
		return(memory[(0x2000*VectorMask[CurrentRamConfig])|(address & 0x1FFF)]);
	unsigned short page = MmuRegisters[MmuState][address>>13];
	if (MemPageOffsets[page]==1)
		return(MemPages[page][address & 0x1FFF]);
	return( PackMem8Read( MemPageOffsets[page] + (address & 0x1FFF) ));
}

void __fastcall fMemWrite8(unsigned char data,unsigned short address)
{
	if (address<0xFE00)
	{
		unsigned short page = MmuRegisters[MmuState][address>>13];
		if (MapType | (page <VectorMaska[CurrentRamConfig]) | (page > VectorMask[CurrentRamConfig]))
		{
			MemPages[page][address & 0x1FFF]=data;
			if (gBlockInvalidate)
				gBlockInvalidate(address);
		}
		else
			PackMem8Write(address, data);	// ROM space: carts may decode the write
		return;
	}
	if (address>0xFEFF)
	{
		port_write(data,address);
		return;
	}
	if (RamVectors)	//Address must be $FE00 - $FEFF
	{
		memory[(0x2000 * VectorMask[CurrentRamConfig]) | (address & 0x1FFF)] = data;
		if (gBlockInvalidate)
			gBlockInvalidate(address);
	}
	else
	{
		unsigned short page = MmuRegisters[MmuState][address >> 13];
		if (MapType | (page < VectorMaska[CurrentRamConfig]) | (page > VectorMask[CurrentRamConfig]))
		{
			MemPages[page][address & 0x1FFF] = data;
			if (gBlockInvalidate)
				gBlockInvalidate(address);
		}
		else
		{
			PackMem8Write(address, data);
		}
	}
	return;
}

/*****************************************************************
* 16 bit memory handling routines                                *
*****************************************************************/

unsigned short MemRead16(unsigned short addr)
{
	return (MemRead8(addr)<<8 | MemRead8(addr+1));
}

// The second byte is written a cycle after the first.
void MemWrite16(unsigned short data,unsigned short addr)
{
	MemWrite8( data >>8,addr);
	gSecondByte = true;
	MemWrite8( data & 0xFF,addr+1);
	gSecondByte = false;
	return;
}

unsigned short GetMem(unsigned long address) {
	if (mem_initializing) return 0;  // To prevent access exceptions
	if (address < RamSize)
		return(memory[address]);
	else
		return 0xFF;
}
void SetMem(unsigned long address, unsigned short data) {
	if (address >= RamSize)
		return;
	memory[address] = (unsigned char) data;

	// The CPU may have cached code from here: the GIME-X data port writes
	// physical memory. Drop it at each logical address that maps to it.
	if (gBlockInvalidate)
	{
		const unsigned long page = address >> 13;
		const unsigned short offset = address & 0x1FFF;
		for (int bank = 0; bank < 8; ++bank)
			if (MmuRegisters[MmuState][bank] == page)
				gBlockInvalidate((unsigned short)((bank << 13) | offset));
		if (offset >= 0x1E00 && offset < 0x1F00 && page == VectorMask[CurrentRamConfig])
			gBlockInvalidate((unsigned short)(0xE000 | offset));
	}
}

unsigned char * Get_mem_pointer()
{
	return memory;
}

void SetDistoRamBank(unsigned char data)
{

	switch (CurrentRamConfig)
	{
	case 0:	// 128K
		return;
		break;
	case 1:	//512K
		return;
		break;
	case 2:	//2048K
		gGimeGpu.SetVideoBank(data & 3);
		SetMmuPrefix(0);
		return;
		break;
	case 3:	//8192K	//No Can 3 
		gGimeGpu.SetVideoBank(data & 0x0F);
		SetMmuPrefix( (data & 0x30)>>4);
		return;
		break;
	}
	return;
}

void SetMmuPrefix(unsigned char data)
{
	MmuPrefix=(data & 3)<<8;
	return;
}

void UpdateMmuArray()
{
	if (MapType)
	{
		MemPages[VectorMask[CurrentRamConfig]-3]=memory+(0x2000*(VectorMask[CurrentRamConfig]-3));
		MemPages[VectorMask[CurrentRamConfig]-2]=memory+(0x2000*(VectorMask[CurrentRamConfig]-2));
		MemPages[VectorMask[CurrentRamConfig]-1]=memory+(0x2000*(VectorMask[CurrentRamConfig]-1));
		MemPages[VectorMask[CurrentRamConfig]]=memory+(0x2000*VectorMask[CurrentRamConfig]);

		MemPageOffsets[VectorMask[CurrentRamConfig]-3]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-2]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-1]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]]=1;
		return;
	}
	switch (RomMap)
	{
	case 0:
	case 1:	//16K Internal 16K External
		MemPages[VectorMask[CurrentRamConfig]-3]=InternalRomBuffer;
		MemPages[VectorMask[CurrentRamConfig]-2]=InternalRomBuffer+0x2000;
		MemPages[VectorMask[CurrentRamConfig]-1]=nullptr;
		MemPages[VectorMask[CurrentRamConfig]]=nullptr;

		MemPageOffsets[VectorMask[CurrentRamConfig]-3]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-2]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-1]=0;
		MemPageOffsets[VectorMask[CurrentRamConfig]]=0x2000;
		return;
	break;

	case 2:	// 32K Internal
		MemPages[VectorMask[CurrentRamConfig]-3]=InternalRomBuffer;
		MemPages[VectorMask[CurrentRamConfig]-2]=InternalRomBuffer+0x2000;
		MemPages[VectorMask[CurrentRamConfig]-1]=InternalRomBuffer+0x4000;
		MemPages[VectorMask[CurrentRamConfig]]=InternalRomBuffer+0x6000;

		MemPageOffsets[VectorMask[CurrentRamConfig]-3]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-2]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]-1]=1;
		MemPageOffsets[VectorMask[CurrentRamConfig]]=1;
		return;
	break;

	case 3:	//32K External
		MemPages[VectorMask[CurrentRamConfig]-1]=nullptr;
		MemPages[VectorMask[CurrentRamConfig]]=nullptr;
		MemPages[VectorMask[CurrentRamConfig]-3]=nullptr;
		MemPages[VectorMask[CurrentRamConfig]-2]=nullptr;

		MemPageOffsets[VectorMask[CurrentRamConfig]-1]=0;
		MemPageOffsets[VectorMask[CurrentRamConfig]]=0x2000;
		MemPageOffsets[VectorMask[CurrentRamConfig]-3]=0x4000;
		MemPageOffsets[VectorMask[CurrentRamConfig]-2]=0x6000;
		return;
	break;
	}
	return;
}

