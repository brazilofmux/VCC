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

		Additional 6309 modifications by Walter ZAMBOTTI 2019
*/

#include <stdio.h>
#include <stdlib.h>
#include <algorithm>
#include "defines.h"
#include "hd6309.h"
#include "hd6309defs.h"
#include "tcc1014mmu.h"
#include "BlockCache.h"
#include "BlockJit.h"
#include "DecodedInst.h"
#include <vcc/util/logger.h>
#include <vcc/util/RomBlockStore.h>
#include "string.h"
#include "OpDecoder.h"
#include "Disassembler.h"
#include "IDebug.h"
#include "CommandQueue.h"
#include <climits>

#if defined(_WIN64)
#define MSABI 
#else
#define MSABI __attribute__((ms_abi))
#endif

//Global variables for CPU Emulation-----------------------
#define NTEST8(r) r>0x7F
#define NTEST16(r) r>0x7FFF
#define NTEST32(r) r>0x7FFFFFFF
#define OVERFLOW8(c,a,b,r) c ^ (((a^b^r)>>7) &1)
#define OVERFLOW16(c,a,b,r) c ^ (((a^b^r)>>15)&1)
#define ZTEST(r) !r

#define DPADDRESS(r) (dp.Reg |MemFetch8(r))
#define IMMADDRESS(r) MemFetch16(r)
#define INDADDRESS(r) CalculateEA(MemFetch8(r))

// Pre-decoded operand access for converted handlers.
// Block path (inst != nullptr): reads from DecodedInst, avoids MemRead.
// Non-block path (inst == nullptr): reads from memory as before.
// Caller must advance PC_REG separately after using these.
// Pre-decoded operand access macros.
// Block path (inst != nullptr): returns pre-decoded value, NO PC advancement.
// Non-block path (inst == nullptr): reads from memory AND advances PC.
// Handlers must NOT advance PC explicitly — the block loop handles it,
// and these macros handle it for the non-block path.
#define OPERAND_8(inst)   ((inst) ? (unsigned char)(inst)->operand : MemFetch8(PC_REG++))
#define OPERAND_16(inst)  ((inst) ? (unsigned short)(inst)->operand : (PC_REG += 2, MemFetch16(PC_REG - 2)))
#define DPAGE_ADDR(inst)  (dp.Reg | OPERAND_8(inst))
#define EXTENDED_ADDR(inst) OPERAND_16(inst)

// Forward declaration — defined after CalculateEA with the EA function table
static inline unsigned short CalcEA_PreDecoded(const DecodedInst* inst);

// Indexed EA: pre-decoded table dispatch (block path) or CalculateEA (non-block).
// Block path: no PC advancement (block loop handles it).
// Non-block path: CalculateEA reads postbyte + offset bytes, advancing PC.
#define INDEXED_EA(inst) \
    ((inst) ? CalcEA_PreDecoded(inst) \
            : INDADDRESS(PC_REG++))

#define M65		0
#define M64		1
#define M32		2
#define M21		3
#define M54		4
#define M97		5
#define M85		6
#define M51		7
#define M31		8
#define M1110	9
#define M76		10
#define M75		11
#define M43		12
#define M87		13
#define M86		14
#define M98		15
#define M2726	16
#define M3635	17
#define M3029	18
#define M2827	19
#define M3736	20
#define M3130	21
#define M42 22
#define M53 23
#define M10 24

typedef union
{
	unsigned short Reg;
	struct
	{
		unsigned char lsb,msb;
	} B;
} cpuregister;

typedef union
{
	unsigned int Reg;
	struct
	{
		unsigned short msw,lsw;
	} Word;
	struct
	{
		unsigned char mswlsb,mswmsb,lswlsb,lswmsb;	//Might be backwards
	} Byte;
} wideregister;

#define D_REG	q.Word.lsw
#define W_REG	q.Word.msw
#define PC_REG	pc.Reg
#define X_REG	x.Reg
#define Y_REG	y.Reg
#define U_REG	u.Reg
#define S_REG	s.Reg
#define A_REG	q.Byte.lswmsb
#define B_REG	q.Byte.lswlsb
#define E_REG	q.Byte.mswmsb
#define F_REG	q.Byte.mswlsb	
#define Q_REG	q.Reg
#define V_REG	v.Reg
#define O_REG	z.Reg
#define DP_REG	dp.B.msb

static char RegName[16][10]={"D","X","Y","U","S","PC","W","V","A","B","CC","DP","ZERO","ZERO","E","F"};

// Hot CPU state gathered into one contiguous struct so a JIT backend
// can reach every field from a single pinned base register (arm64:
// [x19, #imm]; every offset fits the unsigned-immediate load/store
// forms). The x86-32 backend keeps using the absolute per-field
// addresses from CpuAddrs and doesn't care about layout. The reference
// aliases below keep the several thousand existing use sites in this
// file unchanged, at zero runtime cost.
struct Hd6309State
{
	wideregister q;
	cpuregister pc, x, y, u, s, dp, v, z;
	unsigned char cc[8];
	unsigned int md[8];
	int CycleCounter = 0;
	unsigned char ccbits = 0, mdbits = 0;
	unsigned char NatEmuCycles65 = 6;
	unsigned char NatEmuCycles64 = 6;
	unsigned char NatEmuCycles32 = 3;
	unsigned char NatEmuCycles21 = 2;
	unsigned char NatEmuCycles54 = 5;
	unsigned char NatEmuCycles97 = 9;
	unsigned char NatEmuCycles85 = 8;
	unsigned char NatEmuCycles51 = 5;
	unsigned char NatEmuCycles31 = 3;
	unsigned char NatEmuCycles1110 = 11;
	unsigned char NatEmuCycles76 = 7;
	unsigned char NatEmuCycles75 = 7;
	unsigned char NatEmuCycles43 = 4;
	unsigned char NatEmuCycles87 = 8;
	unsigned char NatEmuCycles86 = 8;
	unsigned char NatEmuCycles98 = 9;
	unsigned char NatEmuCycles2726 = 27;
	unsigned char NatEmuCycles3635 = 36;
	unsigned char NatEmuCycles3029 = 30;
	unsigned char NatEmuCycles2827 = 28;
	unsigned char NatEmuCycles3736 = 37;
	unsigned char NatEmuCycles3130 = 31;
	unsigned char NatEmuCycles42 = 4;
	unsigned char NatEmuCycles53 = 5;

	// Chain-stub context (block linking): interrupt lines, sync/halt
	// flags, and the dispatch budget live INSIDE the CPU state block so
	// the emitted stub reaches everything off one base register instead
	// of materializing an imm64 per operand. The four pending flags -
	// interrupt-line OR, the latch, SYNC wait, halted-insn -
	// are packed into one 8-aligned, zero-padded quadword so a single
	// 64-bit load answers "any reason to return to the dispatcher".
	uint64_t      ChainRuns = 0;        // stub transitions (VCC_JIT_STATS)
	int           ChainCycleFor = 0;    // dispatch budget (gCycleFor)
	uint32_t      ChainGeneration = 1;  // mirror of blockCache generation
	unsigned char ChainIntOR = 0;       // +0: OR of InterruptLine[]
	unsigned char ChainIntLatch = 0;    // +1: the lines as last latched
	unsigned char ChainSyncWaiting = 0; // +2
	unsigned char ChainHaltedPending = 0; // +3
	// Would the dispatcher act right now? Deliverable interrupt (lines
	// vs CC masks - masked lines do NOT set this, unlike the raw OR),
	// SYNC wait, or halted-insn. One byte the chain stub and thunk
	// loop back-edges test with a single load. Maintained by
	// RecomputeChainBreak at every input mutation site.
	unsigned char ChainBreak = 0;         // +4
	unsigned char ChainPad[3] = {0,0,0};  // +5..7: always zero
	// Spill slot for emitted code (e.g. an RMW effective address held
	// across a slow-path helper call that clobbers the scratch regs).
	uint16_t      JitScratch16 = 0;
	// How far a block may run past ChainCycleFor in this slice.
	int           ChainSlack = 0;
	unsigned char NatEmuCycles10 = 1;	// a long branch taken
};

static Hd6309State cpu_state;

static wideregister& q = cpu_state.q;
static cpuregister &pc = cpu_state.pc, &x = cpu_state.x, &y = cpu_state.y,
                   &u = cpu_state.u, &s = cpu_state.s, &dp = cpu_state.dp,
                   &v = cpu_state.v, &z = cpu_state.z;
static unsigned char (&cc)[8] = cpu_state.cc;
static unsigned int (&md)[8] = cpu_state.md;
static int& CycleCounter = cpu_state.CycleCounter;
static unsigned char &ccbits = cpu_state.ccbits, &mdbits = cpu_state.mdbits;

static unsigned char InsCycles[2][25];
static unsigned char *ureg8[8];
static unsigned short *xfreg16[8];
static unsigned char& SyncWaiting = cpu_state.ChainSyncWaiting;
// CWAI has stacked the state and is waiting for an unmasked interrupt.
static unsigned char CwaiWaiting = 0;
unsigned short temp16;
static signed short stemp16;
static signed char stemp8;
static unsigned int  temp32;
static int stemp32;
static unsigned char temp8; 
static unsigned char InterruptLine[IS_MAX] = { 0 };
static unsigned char& InterruptLineOR = cpu_state.ChainIntOR;
static unsigned char& InterruptLatch = cpu_state.ChainIntLatch;
static unsigned char Source=0,Dest=0;
static unsigned char postbyte=0;
static short unsigned postword=0;
static signed char *spostbyte=(signed char *)&postbyte;
static signed short *spostword=(signed short *)&postword;
static int& gCycleFor = cpu_state.ChainCycleFor;

// See Hd6309State::ChainBreak. Call after any change to the interrupt
// lines, the F/I condition-code masks, SyncWaiting, or HaltedInsPending.
static inline void RecomputeChainBreak()
{
	const unsigned char OR = cpu_state.ChainIntOR;
	cpu_state.ChainBreak = (unsigned char)(
		((OR & (1u << INT_NMI)) ||
		 ((OR & (1u << INT_FIRQ)) && !cpu_state.cc[F]) ||
		 ((OR & (1u << INT_IRQ)) && !cpu_state.cc[I]) ||
		 cpu_state.ChainSyncWaiting || cpu_state.ChainHaltedPending) ? 1 : 0);
}

// Scanline-burst support (coco3.cpp): cycles consumed so far in the
// current HD6309Exec call, readable mid-execution - the JIT syncs its
// registerized counter to cpu_state around every helper call, so a
// port handler always sees a current value.
int HD6309LiveCycles()
{
	return CycleCounter;
}

// Set by an instruction that must be the last of its block: one that wrote
// over cached code, or cut the CPU slice. The recorder ends its recording
// there, so a self-modifying sequence (write, then execute the written
// bytes) always splits into separate blocks - the later block re-decodes
// AFTER the write, exactly like the pre-trace behavior for DECB's CHRGET.
static bool gEndBlockHere = false;

// End the current HD6309Exec slice as soon as possible: the dispatcher
// and replay loops test gCycleFor, and ChainBreak makes native chains
// bail at their next transition or back-edge (bounded by one block).
// The unexecuted remainder returns to CPUCycle as positive drift and
// is re-run there against any newly scheduled deadline. ChainBreak is
// recomputed at the next exec entry, so the forced value cannot leak.
void HD6309CutSlice()
{
	gCycleFor = CycleCounter;
	cpu_state.ChainBreak = 1;
	gEndBlockHere = true;
}

// End the block after this instruction, so that an interrupt it raises is
// taken before the next one.
void HD6309EndBlock()
{
	gEndBlockHere = true;
}

static std::vector<unsigned short> CPUBreakpoints;
static std::vector<unsigned short> CPUTraceTriggers;

// JIT tiering counters. gJitBlockRuns counts block dispatches served by
// a native thunk (vs the interpreter loop) and resets with the other
// interval stats; gJitArenaFlushes counts arena reclaims and is
// cumulative.
static uint64_t gJitBlockRuns = 0;
static uint32_t gJitArenaFlushes = 0;
// Budget-split probe (VCC_BUDGET_STATS): how dispatcher entries divide
// between thunk-fitting blocks, known-but-over-budget blocks (replayed
// interpreted), and unknown PCs - plus the cycle sizes involved, to
// show how often the slice budget gates the JIT tier.
// VCC_INSN_STATS: exact executed-instruction count, for measuring the
// instruction rate. Only the interpreter paths pass through here, so
// count under VCC_NO_JIT - the count for a given frame total is the
// same whichever tier runs it, and the JIT's wall time for the same
// frames gives instructions per second.
static bool     gInsnStats = false;
static uint64_t gInsnCount = 0;
static void InsnStatsReport()
{
	fprintf(stderr, "[INSN] executed=%llu\n", (unsigned long long)gInsnCount);
}
static uint64_t gDispFit = 0, gDispOver = 0, gDispUnknown = 0;
static uint64_t gDispOverCycles = 0, gDispOverRemaining = 0;
static bool     gBudgetStats = false;
static void BudgetStatsReport()
{
	fprintf(stderr,
	        "[BUDGET] fit=%llu over=%llu unknown=%llu  over: avg_block=%.1fcyc avg_remaining=%.1fcyc\n",
	        (unsigned long long)gDispFit, (unsigned long long)gDispOver,
	        (unsigned long long)gDispUnknown,
	        gDispOver ? (double)gDispOverCycles / (double)gDispOver : 0.0,
	        gDispOver ? (double)gDispOverRemaining / (double)gDispOver : 0.0);
}

// Chain-stub transitions: block->block jumps that never returned to
// the dispatcher. Incremented by emitted code (single-threaded CPU
// loop, no atomicity needed). Interval-reset with the other stats.
// Lives in cpu_state so the stub updates it base-relative.
static uint64_t& gJitChainRuns = cpu_state.ChainRuns;

// VCC_COUNT_HANDLERS measurement support: per-handler execution counts
// on the interpreter block path, dumped at process exit. Handlers are
// identified by scanning the JmpVec dispatch tables for the pointer,
// so the report reads "P1:86 P1:C6" (page:opcode, possibly several)
// instead of raw addresses needing offline symbol resolution.
extern InstHandler JmpVec1[256];
extern InstHandler JmpVec2[256];
extern InstHandler JmpVec3[256];
static std::unordered_map<void*, uint64_t>& HandlerCounts()
{
	static std::unordered_map<void*, uint64_t> counts;
	static bool registered = [] {
		std::atexit([] {
			std::vector<std::pair<void*, uint64_t>> v(HandlerCounts().begin(),
			                                          HandlerCounts().end());
			std::sort(v.begin(), v.end(),
			          [](const auto& a, const auto& b) { return a.second > b.second; });
			fprintf(stderr, "[HANDLER-COUNTS] top interpreter-path handlers:\n");
			for (size_t i = 0; i < v.size() && i < 40; ++i)
			{
				char ids[128];
				int n = 0;
				const InstHandler h = (InstHandler)v[i].first;
				for (int op = 0; op < 256 && n < (int)sizeof(ids) - 8; ++op)
				{
					if (JmpVec1[op] == h) n += snprintf(ids + n, sizeof(ids) - n, " P1:%02X", op);
					if (JmpVec2[op] == h) n += snprintf(ids + n, sizeof(ids) - n, " P2:%02X", op);
					if (JmpVec3[op] == h) n += snprintf(ids + n, sizeof(ids) - n, " P3:%02X", op);
				}
				fprintf(stderr, "  %14llu %s\n",
				        (unsigned long long)v[i].second, n ? ids : " (not in JmpVec)");
			}
		});
		return true;
	}();
	(void)registered;
	return counts;
}

static void CountBlockHandlers(const CachedBlock& block)
{
	auto& counts = HandlerCounts();
	for (int i = 0; i < (int)block.num_insns; ++i)
		counts[(void*)block.insns[i].handler]++;
}

static unsigned char& NatEmuCycles65   = cpu_state.NatEmuCycles65;
static unsigned char& NatEmuCycles64   = cpu_state.NatEmuCycles64;
static unsigned char& NatEmuCycles32   = cpu_state.NatEmuCycles32;
static unsigned char& NatEmuCycles21   = cpu_state.NatEmuCycles21;
static unsigned char& NatEmuCycles54   = cpu_state.NatEmuCycles54;
static unsigned char& NatEmuCycles97   = cpu_state.NatEmuCycles97;
static unsigned char& NatEmuCycles85   = cpu_state.NatEmuCycles85;
static unsigned char& NatEmuCycles51   = cpu_state.NatEmuCycles51;
static unsigned char& NatEmuCycles31   = cpu_state.NatEmuCycles31;
static unsigned char& NatEmuCycles1110 = cpu_state.NatEmuCycles1110;
static unsigned char& NatEmuCycles76   = cpu_state.NatEmuCycles76;
static unsigned char& NatEmuCycles75   = cpu_state.NatEmuCycles75;
static unsigned char& NatEmuCycles43   = cpu_state.NatEmuCycles43;
static unsigned char& NatEmuCycles87   = cpu_state.NatEmuCycles87;
static unsigned char& NatEmuCycles86   = cpu_state.NatEmuCycles86;
static unsigned char& NatEmuCycles98   = cpu_state.NatEmuCycles98;
static unsigned char& NatEmuCycles2726 = cpu_state.NatEmuCycles2726;
static unsigned char& NatEmuCycles3635 = cpu_state.NatEmuCycles3635;
static unsigned char& NatEmuCycles3029 = cpu_state.NatEmuCycles3029;
static unsigned char& NatEmuCycles2827 = cpu_state.NatEmuCycles2827;
static unsigned char& NatEmuCycles3736 = cpu_state.NatEmuCycles3736;
static unsigned char& NatEmuCycles3130 = cpu_state.NatEmuCycles3130;
static unsigned char& NatEmuCycles42   = cpu_state.NatEmuCycles42;
static unsigned char& NatEmuCycles53   = cpu_state.NatEmuCycles53;
static unsigned char& NatEmuCycles10   = cpu_state.NatEmuCycles10;

static unsigned char *NatEmuCycles[] =
{
	&NatEmuCycles65,
	&NatEmuCycles64,
	&NatEmuCycles32,
	&NatEmuCycles21,
	&NatEmuCycles54,
	&NatEmuCycles97,
	&NatEmuCycles85,
	&NatEmuCycles51,
	&NatEmuCycles31,
	&NatEmuCycles1110,
	&NatEmuCycles76,
	&NatEmuCycles75,
	&NatEmuCycles43,
	&NatEmuCycles87,
	&NatEmuCycles86,
	&NatEmuCycles98,
	&NatEmuCycles2726,
	&NatEmuCycles3635,
	&NatEmuCycles3029,
	&NatEmuCycles2827,
	&NatEmuCycles3736,
	&NatEmuCycles3130,
	&NatEmuCycles42,
	&NatEmuCycles53,
	&NatEmuCycles10
};

static unsigned char& HaltedInsPending = cpu_state.ChainHaltedPending;
BOOL DoingTFM = false;

//--- Block Cache ---
static BlockCache blockCache;


static void HD6309BlockInvalidate(unsigned short address) {
	if (blockCache.InvalidateIfCached(address))
		gEndBlockHere = true;
}
static void HD6309BlockInvalidateAll() {
	blockCache.InvalidateAll();
	// Keep the chain stub's generation mirror current: a stale mirror
	// would let chained jumps enter blocks Lookup() already disowned.
	cpu_state.ChainGeneration = *blockCache.GenerationAddr();
}

// Drain RomBlockStore into the live BlockCache for the currently-loaded
// internal ROM. Called from HD6309Reset after the cache is cleared, so
// the cache is warm before the first instruction executes.
//
// For each PrebuiltBlock the store has for this ROM, we re-run DecodeBlock
// over the live memory at the corresponding logical address (which is the
// ROM mapped at its base) to fill in a fresh DecodedInst array, then
// insert the resulting CachedBlock into the cache.
static void HD6309PrePopulateBlockCache()
{
	VCC::RomBlockStore& store = VCC::GetRomBlockStore();
	if (store.Size() == 0)
		return;

	// Ensure the full internal ROM is mapped before we re-decode blocks.
	// At MmuReset time RomMap=0 ("16K Internal + 16K External") so the
	// upper 16KB of a 32KB CoCo3 ROM is NOT mapped at $C000-$FFFF -
	// pre-populated blocks in that range would read wrong bytes via
	// MemFetch8 and get skipped. The CoCo3 BASIC reset code does this
	// switch (LDA #$0A; STA $FF90) within its first few instructions
	// anyway, so doing it here is not a behavioral change. SetRomMap
	// is now idempotent so the BASIC code's later write is a no-op
	// instead of invalidating our just-populated blocks.
	if (GetInternalRomSize() == 0x8000)
		SetRomMap(2);

	// Estimate cycles per instruction. Real 6809 instructions average
	// ~5 cycles; this is good enough for the dispatch budget check.
	constexpr int kEstimatedCyclesPerInsn = 5;

	// Process the internal ROM first so cartridge ROM blocks (which live
	// in the same $C000-$DFFF address range, just under a different MMU
	// mapping) win on cache-slot collisions. The cache uses last-write-wins
	// semantics, so processing cartridge ROMs LAST means their blocks
	// survive when the cartridge is the active mapping at runtime.
	const unsigned int internal_fp = GetInternalRomFingerprint();

	auto process_entry = [&](unsigned int fingerprint,
	                         const VCC::RomBlockStoreEntry& entry) {
		// Sort the pre-built blocks shortest-first so the longest block in
		// any 12-bit cache-slot collision wins (last-write-wins). With 15K
		// candidate blocks and 4K slots, ~3-4 blocks collide per slot;
		// biasing toward longer blocks maximizes instructions-per-dispatch.
		std::vector<VCC::PrebuiltBlock> sorted_blocks = entry.blocks;
		std::sort(sorted_blocks.begin(), sorted_blocks.end(),
			[](const VCC::PrebuiltBlock& a, const VCC::PrebuiltBlock& b) {
				return a.num_insns < b.num_insns;
			});

		int inserted = 0;
		int skipped  = 0;
		for (const VCC::PrebuiltBlock& pb : sorted_blocks)
		{
			if (pb.num_insns == 0 || pb.num_insns > BlockCache::MAX_BLOCK_INSNS)
			{
				++skipped;
				continue;
			}

			uint16_t start_pc = (uint16_t)(entry.rom_base + pb.start_offset);

			CachedBlock cb {};
			cb.start_pc     = start_pc;
			cb.end_pc       = (uint16_t)(start_pc + pb.byte_length);
			cb.num_insns    = pb.num_insns;
			cb.total_cycles = (uint8_t)(pb.num_insns * kEstimatedCyclesPerInsn);
			cb.native_entry = nullptr;  // patched in after the slot is committed

			// Re-run the runtime decoder against live memory. If the
			// expected ROM isn't mapped at this address right now (e.g.,
			// a cartridge ROM whose slot isn't currently selected), the
			// length check below will reject the block and we move on.
			uint16_t decoded_end = DecodeBlock(start_pc, pb.num_insns, cb.insns);
			if (decoded_end != cb.end_pc)
			{
				++skipped;
				continue;
			}

			CachedBlock* slot = blockCache.InsertPrebuiltBlock(cb);
			if (slot == nullptr)
			{
				++skipped;
				continue;
			}
			// Emit the level-1 JIT thunk against the SLOT's stable
			// address. The thunk bakes &slot->insns[i] as immediates,
			// so we can't emit against cb (which is on the stack).
			// EmitBlock returns nullptr if the arena is exhausted; in
			// that case the slot just keeps native_entry == nullptr
			// and the dispatch loop falls back to the interpreter.
			slot->native_entry = BlockJit::EmitBlock(*slot);
			slot->pure_thunk = slot->native_entry && BlockJit::EmitBlockWasPure();
			++inserted;
		}

		char dbg[160];
		snprintf(dbg, sizeof(dbg),
			"[PREPOPULATE] crc=0x%08X candidate=%u inserted=%d skipped=%d\n",
			fingerprint, (unsigned)entry.blocks.size(), inserted, skipped);
		OutputDebugStringA(dbg);
	};

	// Pass 1: internal ROM (if registered).
	if (internal_fp != 0)
	{
		if (const VCC::RomBlockStoreEntry* entry = store.Lookup(internal_fp))
			process_entry(internal_fp, *entry);
	}

	// Pass 2: every other ROM in the store (cartridge ROMs).
	for (const auto& kv : store)
	{
		if (kv.first == internal_fp)
			continue;
		process_entry(kv.first, kv.second);
	}

	// Snapshot JIT arena state after this pre-population pass so we
	// can verify the arena sizing assumptions and notice if anything
	// fell back to the interpreter due to exhaustion.
	BlockJit::Stats js = BlockJit::GetStats();
	uint32_t total_insns = js.insns_called + js.insns_inlined;
	double inline_pct = (total_insns > 0)
		? 100.0 * (double)js.insns_inlined / (double)total_insns : 0.0;
	uint32_t total_pc = js.pc_writes_emitted + js.pc_writes_skipped;
	double skipped_pct = (total_pc > 0)
		? 100.0 * (double)js.pc_writes_skipped / (double)total_pc : 0.0;
	double cc_elided_pct = (js.cc_writes_requested > 0)
		? 100.0 * (double)js.cc_writes_elided / (double)js.cc_writes_requested
		: 0.0;
	char dbg[384];
	snprintf(dbg, sizeof(dbg),
		"[JIT] arena %u/%u bytes (%.1f%%) blocks=%u failures=%u "
		"insns=%u inlined=%u (%.1f%%) "
		"pc_skipped=%u/%u (%.1f%%) "
		"cc_elided=%u/%u (%.1f%%)\n",
		(unsigned)js.arena_used, (unsigned)js.arena_size,
		100.0 * (double)js.arena_used / (double)js.arena_size,
		(unsigned)js.blocks_emitted,
		(unsigned)js.emit_failures,
		(unsigned)total_insns,
		(unsigned)js.insns_inlined,
		inline_pct,
		(unsigned)js.pc_writes_skipped,
		(unsigned)total_pc,
		skipped_pct,
		(unsigned)js.cc_writes_elided,
		(unsigned)js.cc_writes_requested,
		cc_elided_pct);
	OutputDebugStringA(dbg);
}

// Block terminator table for page 1 opcodes.
static const bool IsTerminator[256] = {
// 0x00-0x0F: direct page ops. 0x0E = JMP direct.
// 0x01=OIM, 0x02=AIM, 0x05=EIM, 0x0B=TIM direct forms are converted.
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,1,0,
// 0x10-0x1F: 0x10=Page2(prefix), 0x11=Page3(prefix), 0x13=SYNC, 0x15=HALT,
//            0x16=LBRA, 0x17=LBSR, 0x1E=EXG(can target PC), 0x1F=TFR(can target PC)
   0,0,0,1,0,1,1,1, 0,0,0,0,0,0,1,1,
// 0x20-0x2F: all branches are terminators
   1,1,1,1,1,1,1,1, 1,1,1,1,1,1,1,1,
// 0x30-0x3F: 0x35=PULS(term, can pull PC), 0x37=PULU(term, can pull PC),
//            0x39=RTS, 0x3B=RTI, 0x3C=CWAI, 0x3F=SWI
   0,0,0,0,0,1,0,1, 0,1,0,1,1,0,0,1,
// 0x40-0x4F: inherent A ops
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
// 0x50-0x5F: inherent B ops
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
// 0x60-0x6F: indexed ops. 0x6E = JMP indexed.
// 0x61=OIM, 0x62=AIM, 0x65=EIM, 0x6B=TIM indexed forms are converted.
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,1,0,
// 0x70-0x7F: extended ops. 0x7E = JMP extended.
// 0x71=OIM, 0x72=AIM, 0x75=EIM, 0x7B=TIM extended forms are converted.
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,1,0,
// 0x80-0x8F: immediate ops. 0x8D = BSR
   0,0,0,0,0,0,0,0, 0,0,0,0,0,1,0,0,
// 0x90-0x9F: direct ops. 0x9D = JSR direct
   0,0,0,0,0,0,0,0, 0,0,0,0,0,1,0,0,
// 0xA0-0xAF: indexed ops. 0xAD = JSR indexed
   0,0,0,0,0,0,0,0, 0,0,0,0,0,1,0,0,
// 0xB0-0xBF: extended ops. 0xBD = JSR extended
   0,0,0,0,0,0,0,0, 0,0,0,0,0,1,0,0,
// 0xC0-0xCF: no terminators (LDQ 0xCD is now converted)
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
};

// Page-2 block terminators, indexed by the opcode after the 0x10 prefix.
// 16 rows of 16 entries = 256 total. DO NOT ADD MORE ROWS.
static const bool IsPage2Terminator[256] = {
// 0x00-0x1F: all non-terminating/illegal for block purposes
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
// 0x20-0x2F: long branches are terminators
   1,1,1,1,1,1,1,1, 1,1,1,1,1,1,1,1,
// 0x30-0x3F: SWI2 is a terminator; the rest are not
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,1,
// 0x40-0xFF: all currently non-terminating for block purposes
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
};

// Page-3 block terminators, indexed by the opcode after the 0x11 prefix.
// 16 rows of 16 entries = 256 total. DO NOT ADD MORE ROWS.
static const bool IsPage3Terminator[256] = {
// 0x00-0x2F: all non-terminating/illegal for block purposes
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
// 0x30-0x3F: TFM repeats the current instruction; SWI3 is a terminator
   0,0,0,0,0,0,0,0, 1,1,1,1,0,0,0,1,
// 0x40-0xFF: all currently non-terminating for block purposes
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
   0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,
};

static inline bool IsBlockTerminator(uint16_t pc, uint8_t opcode)
{
	if (opcode == 0x10)
		return IsPage2Terminator[MemFetch8((unsigned short)(pc + 1))];
	if (opcode == 0x11)
		return IsPage3Terminator[MemFetch8((unsigned short)(pc + 1))];
	return IsTerminator[opcode];
}

//END Global variables for CPU Emulation-------------------

//Fuction Prototypes---------------------------------------
static unsigned short CalculateEA(unsigned char);

void InvalidInsHandler(const DecodedInst* inst);
void DivbyZero(const DecodedInst* inst);
void ErrorVector(const DecodedInst* inst);
void setcc (unsigned char);
unsigned char getcc();
void setmd (unsigned char);
unsigned char getmd();
static void cpu_firq();
static void cpu_irq();
static void cpu_nmi();
unsigned char GetSorceReg(unsigned char);
void Page_2(const DecodedInst* inst);
void Page_3(const DecodedInst* inst);
void MemWrite32(unsigned int, unsigned short);
unsigned int MemRead32(unsigned short);
//END Fuction Prototypes-----------------------------------

#include "CpuCommon.h"

void HD6309Reset()
{
	char index;
	for(index=0;index<=6;index++)		//Set all register to 0 except V
		*xfreg16[index] = 0;
	for(index=0;index<=7;index++)
		*ureg8[index]=0;
	for(index=0;index<=7;index++)
		cc[index]=0;
	for(index=0;index<=7;index++)
		md[index]=0;
	mdbits=getmd();
	dp.Reg=0;
	cc[I]=1;
	cc[F]=1;
	SyncWaiting=0;
	CwaiWaiting=0;
	WakeCycles=0;
	ClearInterrupts();
	// After ClearInterrupts, never before: it drops every line and resets
	// the latch, and ChainBreak must be
	// derived from the cleared state or a chain can run on a stale break.
	RecomputeChainBreak();
	PC_REG=MemRead16(VRESET);	//PC gets its reset vector
	SetMapType(0);	//shouldn't be here
	// The live block cache is rebuilt on every CPU reset, so the JIT arena
	// must be reset with it. Otherwise repeated soft resets keep consuming
	// arena space for stale thunks that are no longer reachable from the
	// freshly-cleared cache.
	BlockJit::Reset();
	blockCache.Clear();
	cpu_state.ChainGeneration = *blockCache.GenerationAddr();
	gBlockInvalidate = HD6309BlockInvalidate;
	gBlockInvalidateAll = HD6309BlockInvalidateAll;
	HD6309PrePopulateBlockCache();
	return;
}

// Forward declarations of the handlers the level-2 JIT inlines. Their
// full definitions live with the rest of the instruction handlers
// further down in this file; HD6309Init only needs their addresses to
// register them with BlockJit.
void Lda_M(const DecodedInst* inst);
void Ldb_M(const DecodedInst* inst);
void Ldd_M(const DecodedInst* inst);
void Ldx_M(const DecodedInst* inst);
void Ldu_M(const DecodedInst* inst);
void Ldy_M(const DecodedInst* inst);
void Lds_I(const DecodedInst* inst);
void Clra_I(const DecodedInst* inst);
void Clrb_I(const DecodedInst* inst);
void Lda_D(const DecodedInst* inst);
void Ldb_D(const DecodedInst* inst);
void Sta_D(const DecodedInst* inst);
void Stb_D(const DecodedInst* inst);
void Lda_E(const DecodedInst* inst);
void Ldb_E(const DecodedInst* inst);
void Sta_E(const DecodedInst* inst);
void Stb_E(const DecodedInst* inst);
void Leax_X(const DecodedInst* inst);
void Leay_X(const DecodedInst* inst);
void Leau_X(const DecodedInst* inst);
void Leas_X(const DecodedInst* inst);
void Lda_X(const DecodedInst* inst);
void Ldb_X(const DecodedInst* inst);
void Sta_X(const DecodedInst* inst);
void Stb_X(const DecodedInst* inst);
void Tst_X(const DecodedInst* inst);
void Jmp_X(const DecodedInst* inst);
void Ldx_X(const DecodedInst* inst);
void Ldu_X(const DecodedInst* inst);
void Ldd_X(const DecodedInst* inst);
void Std_X(const DecodedInst* inst);
void Stx_X(const DecodedInst* inst);
void Anda_M(const DecodedInst* inst);
void Andb_M(const DecodedInst* inst);
void Ora_M(const DecodedInst* inst);
void Orb_M(const DecodedInst* inst);
void Eora_M(const DecodedInst* inst);
void Eorb_M(const DecodedInst* inst);
void Bita_M(const DecodedInst* inst);
void Bitb_M(const DecodedInst* inst);
void Cmpa_M(const DecodedInst* inst);
void Cmpb_M(const DecodedInst* inst);
void Suba_M(const DecodedInst* inst);
void Subb_M(const DecodedInst* inst);
void Adda_M(const DecodedInst* inst);
void Addb_M(const DecodedInst* inst);
void Bra_R(const DecodedInst* inst);
void Brn_R(const DecodedInst* inst);
void Bhi_R(const DecodedInst* inst);
void Bls_R(const DecodedInst* inst);
void Bhs_R(const DecodedInst* inst);
void Blo_R(const DecodedInst* inst);
void Bne_R(const DecodedInst* inst);
void Beq_R(const DecodedInst* inst);
void Bvc_R(const DecodedInst* inst);
void Bvs_R(const DecodedInst* inst);
void Bpl_R(const DecodedInst* inst);
void Bmi_R(const DecodedInst* inst);
void Bge_R(const DecodedInst* inst);
void Blt_R(const DecodedInst* inst);
void Bgt_R(const DecodedInst* inst);
void Ble_R(const DecodedInst* inst);
void Lbra_R(const DecodedInst* inst);
void LBne_R(const DecodedInst* inst);
void LBeq_R(const DecodedInst* inst);
void Tsta_I(const DecodedInst* inst);
void Tstb_I(const DecodedInst* inst);
void Inca_I(const DecodedInst* inst);
void Incb_I(const DecodedInst* inst);
void Deca_I(const DecodedInst* inst);
void Decb_I(const DecodedInst* inst);
void Coma_I(const DecodedInst* inst);
void Comb_I(const DecodedInst* inst);
void Nega_I(const DecodedInst* inst);
void Negb_I(const DecodedInst* inst);
void Lsra_I(const DecodedInst* inst);
void Asra_I(const DecodedInst* inst);
void Asla_I(const DecodedInst* inst);
void Abx_I(const DecodedInst* inst);
// Memory-ALU / RMW / 16-bit / terminator families (x86-64 level-2).
void Suba_D(const DecodedInst*); void Suba_X(const DecodedInst*); void Suba_E(const DecodedInst*);
void Cmpa_D(const DecodedInst*); void Cmpa_X(const DecodedInst*); void Cmpa_E(const DecodedInst*);
void Adda_D(const DecodedInst*); void Adda_X(const DecodedInst*); void Adda_E(const DecodedInst*);
void Anda_D(const DecodedInst*); void Anda_X(const DecodedInst*); void Anda_E(const DecodedInst*);
void Ora_D(const DecodedInst*);  void Ora_X(const DecodedInst*);  void Ora_E(const DecodedInst*);
void Eora_D(const DecodedInst*); void Eora_X(const DecodedInst*); void Eora_E(const DecodedInst*);
void Bita_D(const DecodedInst*); void Bita_X(const DecodedInst*); void Bita_E(const DecodedInst*);
void Subb_D(const DecodedInst*); void Subb_X(const DecodedInst*); void Subb_E(const DecodedInst*);
void Cmpb_D(const DecodedInst*); void Cmpb_X(const DecodedInst*); void Cmpb_E(const DecodedInst*);
void Addb_D(const DecodedInst*); void Addb_X(const DecodedInst*); void Addb_E(const DecodedInst*);
void Andb_D(const DecodedInst*); void Andb_X(const DecodedInst*); void Andb_E(const DecodedInst*);
void Orb_D(const DecodedInst*);  void Orb_X(const DecodedInst*);  void Orb_E(const DecodedInst*);
void Eorb_D(const DecodedInst*); void Eorb_X(const DecodedInst*); void Eorb_E(const DecodedInst*);
void Bitb_D(const DecodedInst*); void Bitb_X(const DecodedInst*); void Bitb_E(const DecodedInst*);
void Neg_D(const DecodedInst*);  void Neg_X(const DecodedInst*);  void Neg_E(const DecodedInst*);
void Com_D(const DecodedInst*);  void Com_X(const DecodedInst*);  void Com_E(const DecodedInst*);
void Lsr_D(const DecodedInst*);  void Lsr_X(const DecodedInst*);  void Lsr_E(const DecodedInst*);
void Ror_D(const DecodedInst*);  void Ror_X(const DecodedInst*);  void Ror_E(const DecodedInst*);
void Asr_D(const DecodedInst*);  void Asr_X(const DecodedInst*);  void Asr_E(const DecodedInst*);
void Asl_D(const DecodedInst*);  void Asl_X(const DecodedInst*);  void Asl_E(const DecodedInst*);
void Rol_D(const DecodedInst*);  void Rol_X(const DecodedInst*);  void Rol_E(const DecodedInst*);
void Dec_D(const DecodedInst*);  void Dec_X(const DecodedInst*);  void Dec_E(const DecodedInst*);
void Inc_D(const DecodedInst*);  void Inc_X(const DecodedInst*);  void Inc_E(const DecodedInst*);
void Clr_D(const DecodedInst*);  void Clr_X(const DecodedInst*);  void Clr_E(const DecodedInst*);
void Ldd_D(const DecodedInst*);  void Ldx_D(const DecodedInst*);  void Ldu_D(const DecodedInst*);
void Ldd_E(const DecodedInst*);  void Ldx_E(const DecodedInst*);  void Ldu_E(const DecodedInst*);
void Std_D(const DecodedInst*);  void Stx_D(const DecodedInst*);  void Stu_D(const DecodedInst*);
void Std_E(const DecodedInst*);  void Stx_E(const DecodedInst*);  void Stu_E(const DecodedInst*);
void Addd_M(const DecodedInst*); void Addd_D(const DecodedInst*); void Addd_X(const DecodedInst*); void Addd_E(const DecodedInst*);
void Subd_M(const DecodedInst*); void Subd_X(const DecodedInst*);
void Cmpd_M(const DecodedInst*); void Cmpd_X(const DecodedInst*);
void Cmpx_M(const DecodedInst*); void Cmpx_X(const DecodedInst*);
void Cmpy_M(const DecodedInst*);
void Cmpu_M(const DecodedInst*); void Cmpu_X(const DecodedInst*);
void Jmp_E(const DecodedInst*);  void Rts_I(const DecodedInst*);
void Bsr_R(const DecodedInst*);  void Bsr_E(const DecodedInst*);
void Jsr_X(const DecodedInst*);

void HD6309Init()
{
	static bool insn_probe_armed = false;
	if (!insn_probe_armed && getenv("VCC_INSN_STATS"))
	{
		gInsnStats = true;
		atexit(InsnStatsReport);
		insn_probe_armed = true;
	}
	static bool budget_probe_armed = false;
	if (!budget_probe_armed && getenv("VCC_BUDGET_STATS"))
	{
		gBudgetStats = true;
		atexit(BudgetStatsReport);
		budget_probe_armed = true;
	}
	//Call this first or RESET will core!
	// One-time setup for the JIT code arena. The level-1 emitter needs
	// the address of PC_REG so it can pre-set PC before each handler
	// call; the level-2 inline emitters also need the addresses of A,
	// B, D, X, U, the cc[] array, and CycleCounter so they can bake
	// stores directly to register state. The handler-pointer table
	// tells the emitter which interpreter handlers it knows how to
	// inline (currently the immediate-load family).
	{
		BlockJit::CpuAddrs addrs{};   // value-init: unset fields are null, not stack garbage
		addrs.base           = &cpu_state;
		addrs.pc             = &PC_REG;
		addrs.a              = &A_REG;
		addrs.b              = &B_REG;
		addrs.d              = &D_REG;
		addrs.x              = &X_REG;
		addrs.y              = &Y_REG;
		addrs.u              = &U_REG;
		addrs.s              = &S_REG;
		addrs.dp             = &dp.Reg;
		addrs.cc             = cc;
		addrs.cycle_counter  = &CycleCounter;
		addrs.nat_cycles_21  = &NatEmuCycles21;
		addrs.nat_cycles_31  = &NatEmuCycles31;
		addrs.nat_cycles_43  = &NatEmuCycles43;
		addrs.nat_cycles_54  = &NatEmuCycles54;
		addrs.mem_read8      = &MemRead8;
		addrs.mem_write8     = &MemWrite8;
		addrs.nat_cycles_32  = &NatEmuCycles32;
		addrs.nat_cycles_53  = &NatEmuCycles53;
		addrs.nat_cycles_65  = &NatEmuCycles65;
		addrs.mem_read16     = &MemRead16;
		addrs.mem_write16    = &MemWrite16;

		// Chain-stub context: lets emitted blocks link directly to
		// their successors when the dispatcher would only re-derive
		// what the stub can check itself.
		addrs.cycle_for         = &gCycleFor;
		addrs.slack             = &cpu_state.ChainSlack;
		addrs.chain_break       = &cpu_state.ChainBreak;
		addrs.generation_mirror = &cpu_state.ChainGeneration;
		addrs.chain_slot_base   = blockCache.SlotBase();
		addrs.chain_slot_size   = (uint32_t)sizeof(CachedBlock);
		addrs.chain_runs        = &gJitChainRuns;

		// RAM fast-path context: the MMU's per-bank direct pointers
		// and the block cache's write-watch fast-reject bitmap.
		addrs.fastmem_read_banks   = gJitReadBanks;
		addrs.fastmem_write_banks  = gJitWriteBanks;
		addrs.fastmem_watch_bitmap = blockCache.PageBitmapAddr();
		addrs.jit_scratch16        = &cpu_state.JitScratch16;
		addrs.nat_cycles_10 = &NatEmuCycles10;
		addrs.nat_cycles_75 = &NatEmuCycles75;
		addrs.nat_cycles_64 = &NatEmuCycles64;
		addrs.nat_cycles_76 = &NatEmuCycles76;
		addrs.nat_cycles_87 = &NatEmuCycles87;

		BlockJit::InlineableHandlers inlines{};   // value-init: see addrs
		inlines.lda_m  = &Lda_M;
		inlines.ldb_m  = &Ldb_M;
		inlines.ldd_m  = &Ldd_M;
		inlines.ldx_m  = &Ldx_M;
		inlines.ldu_m  = &Ldu_M;
		inlines.ldy_m  = &Ldy_M;
		inlines.lds_i  = &Lds_I;
		inlines.clra_i = &Clra_I;
		inlines.clrb_i = &Clrb_I;
		inlines.lda_d  = &Lda_D;
		inlines.ldb_d  = &Ldb_D;
		inlines.sta_d  = &Sta_D;
		inlines.stb_d  = &Stb_D;
		inlines.lda_e  = &Lda_E;
		inlines.ldb_e  = &Ldb_E;
		inlines.sta_e  = &Sta_E;
		inlines.stb_e  = &Stb_E;
		inlines.bra_r  = &Bra_R;
		inlines.brn_r  = &Brn_R;
		inlines.bhi_r  = &Bhi_R;
		inlines.bls_r  = &Bls_R;
		inlines.bhs_r  = &Bhs_R;
		inlines.blo_r  = &Blo_R;
		inlines.bne_r  = &Bne_R;
		inlines.beq_r  = &Beq_R;
		inlines.bvc_r  = &Bvc_R;
		inlines.bvs_r  = &Bvs_R;
		inlines.bpl_r  = &Bpl_R;
		inlines.bmi_r  = &Bmi_R;
		inlines.bge_r  = &Bge_R;
		inlines.blt_r  = &Blt_R;
		inlines.bgt_r  = &Bgt_R;
		inlines.ble_r  = &Ble_R;
		inlines.lbra_r = &Lbra_R;
		inlines.lbne_r = &LBne_R;
		inlines.lbeq_r = &LBeq_R;
		inlines.anda_m = &Anda_M;
		inlines.andb_m = &Andb_M;
		inlines.ora_m  = &Ora_M;
		inlines.orb_m  = &Orb_M;
		inlines.eora_m = &Eora_M;
		inlines.eorb_m = &Eorb_M;
		inlines.bita_m = &Bita_M;
		inlines.bitb_m = &Bitb_M;
		inlines.cmpa_m = &Cmpa_M;
		inlines.cmpb_m = &Cmpb_M;
		inlines.suba_m = &Suba_M;
		inlines.subb_m = &Subb_M;
		inlines.adda_m = &Adda_M;
		inlines.addb_m = &Addb_M;
		inlines.leax_x = &Leax_X;
		inlines.leay_x = &Leay_X;
		inlines.leau_x = &Leau_X;
		inlines.leas_x = &Leas_X;
		inlines.lda_x  = &Lda_X;
		inlines.ldb_x  = &Ldb_X;
		inlines.sta_x  = &Sta_X;
		inlines.stb_x  = &Stb_X;
		inlines.tst_x  = &Tst_X;
		inlines.jmp_x  = &Jmp_X;
		inlines.ldx_x  = &Ldx_X;
		inlines.ldu_x  = &Ldu_X;
		inlines.ldd_x  = &Ldd_X;
		inlines.std_x  = &Std_X;
		inlines.stx_x  = &Stx_X;
		// Memory-operand ALU families ([Alu8Op][MemMode]).
		{
			using namespace BlockJit;
			InstHandler a_tab[ALU8_OP_COUNT][MM_COUNT] = {
				{ &Suba_D, &Suba_X, &Suba_E },
				{ &Cmpa_D, &Cmpa_X, &Cmpa_E },
				{ &Adda_D, &Adda_X, &Adda_E },
				{ &Anda_D, &Anda_X, &Anda_E },
				{ &Ora_D,  &Ora_X,  &Ora_E  },
				{ &Eora_D, &Eora_X, &Eora_E },
				{ &Bita_D, &Bita_X, &Bita_E },
			};
			InstHandler b_tab[ALU8_OP_COUNT][MM_COUNT] = {
				{ &Subb_D, &Subb_X, &Subb_E },
				{ &Cmpb_D, &Cmpb_X, &Cmpb_E },
				{ &Addb_D, &Addb_X, &Addb_E },
				{ &Andb_D, &Andb_X, &Andb_E },
				{ &Orb_D,  &Orb_X,  &Orb_E  },
				{ &Eorb_D, &Eorb_X, &Eorb_E },
				{ &Bitb_D, &Bitb_X, &Bitb_E },
			};
			InstHandler rmw_tab[RMW8_OP_COUNT][MM_COUNT] = {
				{ &Neg_D, &Neg_X, &Neg_E },
				{ &Com_D, &Com_X, &Com_E },
				{ &Lsr_D, &Lsr_X, &Lsr_E },
				{ &Ror_D, &Ror_X, &Ror_E },
				{ &Asr_D, &Asr_X, &Asr_E },
				{ &Asl_D, &Asl_X, &Asl_E },
				{ &Rol_D, &Rol_X, &Rol_E },
				{ &Dec_D, &Dec_X, &Dec_E },
				{ &Inc_D, &Inc_X, &Inc_E },
				{ &Clr_D, &Clr_X, &Clr_E },
			};
			memcpy(inlines.alu8_mem_a, a_tab,   sizeof(a_tab));
			memcpy(inlines.alu8_mem_b, b_tab,   sizeof(b_tab));
			memcpy(inlines.rmw8_mem,   rmw_tab, sizeof(rmw_tab));
		}
		inlines.ld16_dp[BlockJit::R16_D]  = &Ldd_D;
		inlines.ld16_dp[BlockJit::R16_X]  = &Ldx_D;
		inlines.ld16_dp[BlockJit::R16_U]  = &Ldu_D;
		inlines.ld16_ext[BlockJit::R16_D] = &Ldd_E;
		inlines.ld16_ext[BlockJit::R16_X] = &Ldx_E;
		inlines.ld16_ext[BlockJit::R16_U] = &Ldu_E;
		inlines.st16_dp[BlockJit::R16_D]  = &Std_D;
		inlines.st16_dp[BlockJit::R16_X]  = &Stx_D;
		inlines.st16_dp[BlockJit::R16_U]  = &Stu_D;
		inlines.st16_ext[BlockJit::R16_D] = &Std_E;
		inlines.st16_ext[BlockJit::R16_X] = &Stx_E;
		inlines.st16_ext[BlockJit::R16_U] = &Stu_E;
		inlines.addd_m = &Addd_M;
		inlines.addd_d = &Addd_D;
		inlines.addd_x = &Addd_X;
		inlines.addd_e = &Addd_E;
		inlines.subd_m = &Subd_M;
		inlines.subd_x = &Subd_X;
		inlines.cmpd_m = &Cmpd_M;
		inlines.cmpd_x = &Cmpd_X;
		inlines.cmpx_m = &Cmpx_M;
		inlines.cmpx_x = &Cmpx_X;
		inlines.cmpy_m = &Cmpy_M;
		inlines.cmpu_m = &Cmpu_M;
		inlines.cmpu_x = &Cmpu_X;
		inlines.jmp_e  = &Jmp_E;
		inlines.rts_i  = &Rts_I;
		inlines.bsr_r2 = &Bsr_R;
		inlines.jsr_e  = &Bsr_E;   // JSR ext lives in Bsr_E (historical name)
		inlines.jsr_x  = &Jsr_X;

		inlines.tsta_i = &Tsta_I;
		inlines.tstb_i = &Tstb_I;
		inlines.inca_i = &Inca_I;
		inlines.incb_i = &Incb_I;
		inlines.deca_i = &Deca_I;
		inlines.decb_i = &Decb_I;
		inlines.coma_i = &Coma_I;
		inlines.comb_i = &Comb_I;
		inlines.nega_i = &Nega_I;
		inlines.negb_i = &Negb_I;
		inlines.lsra_i = &Lsra_I;
		inlines.asra_i = &Asra_I;
		inlines.asla_i = &Asla_I;
		inlines.abx_i  = &Abx_I;

		BlockJit::Init(addrs, inlines);
	}

	// reg pointers for TFR and EXG and LEA ops
	xfreg16[0] = &D_REG;
	xfreg16[1] = &X_REG;
	xfreg16[2] = &Y_REG;
	xfreg16[3] = &U_REG;
	xfreg16[4] = &S_REG;
	xfreg16[5] = &PC_REG;
	xfreg16[6] = &W_REG;
	xfreg16[7] = &V_REG;

	ureg8[0] = &A_REG;		
	ureg8[1] = &B_REG;		
	ureg8[2] = &ccbits;
	ureg8[3] = &dp.B.msb;
	ureg8[4] = &z.B.msb;
	ureg8[5] = &z.B.lsb;
	ureg8[6] = &E_REG;
	ureg8[7] = &F_REG;

	//This handles the disparity between 6309 and 6809 Instruction timing
	InsCycles[0][M65]=6;	//6-5
	InsCycles[1][M65]=5;
	InsCycles[0][M64]=6;	//6-4
	InsCycles[1][M64]=4;
	InsCycles[0][M32]=3;	//3-2
	InsCycles[1][M32]=2;
	InsCycles[0][M21]=2;	//2-1
	InsCycles[1][M21]=1;
	InsCycles[0][M54]=5;	//5-4
	InsCycles[1][M54]=4;
	InsCycles[0][M97]=9;	//9-7
	InsCycles[1][M97]=7;
	InsCycles[0][M85]=8;	//8-5
	InsCycles[1][M85]=5;
	InsCycles[0][M51]=5;	//5-1
	InsCycles[1][M51]=1;
	InsCycles[0][M31]=3;	//3-1
	InsCycles[1][M31]=1;
	InsCycles[0][M1110]=11;	//11-10
	InsCycles[1][M1110]=10;
	InsCycles[0][M76]=7;	//7-6
	InsCycles[1][M76]=6;
	InsCycles[0][M75]=7;	//7-5
	InsCycles[1][M75]=5;
	InsCycles[0][M43]=4;	//4-3
	InsCycles[1][M43]=3;
	InsCycles[0][M87]=8;	//8-7
	InsCycles[1][M87]=7;
	InsCycles[0][M86]=8;	//8-6
	InsCycles[1][M86]=6;
	InsCycles[0][M98]=9;	//9-8
	InsCycles[1][M98]=8;
	InsCycles[0][M2726]=27;	//27-26
	InsCycles[1][M2726]=26;
	InsCycles[0][M3635]=36;	//36-25
	InsCycles[1][M3635]=35;	
	InsCycles[0][M3029]=30;	//30-29
	InsCycles[1][M3029]=29;	
	InsCycles[0][M2827]=28;	//28-27
	InsCycles[1][M2827]=27;	
	InsCycles[0][M3736]=37;	//37-36
	InsCycles[1][M3736]=36;
	InsCycles[0][M3130]=31;	//31-30
	InsCycles[1][M3130]=30;		
	InsCycles[0][M42]=4;	//4-2
	InsCycles[1][M42]=2;		
	InsCycles[0][M53]=5;	//5-3
	InsCycles[1][M53]=3;		
	InsCycles[0][M10]=1;	//1-0
	InsCycles[1][M10]=0;
	//SetNatEmuStat(1);
	cc[I]=1;
	cc[F]=1;
	RecomputeChainBreak();
	return;
}

VCC::CPUState HD6309GetState()
{
	VCC::CPUState regs = { 0 };

	regs.CC = getcc();
	regs.DP = DP_REG;
	regs.MD = mdbits;
	regs.A = A_REG;
	regs.B = B_REG;
	regs.E = E_REG;
	regs.F = F_REG;
	regs.X = X_REG;
	regs.Y = Y_REG;
	regs.U = U_REG;
	regs.S = S_REG;
	regs.V = V_REG;
	regs.PC = PC_REG;

	regs.IsNative6309 = md[NATIVE6309] != 0;

	return regs;
}


void HD6309SetBreakpoints(const std::vector<unsigned short>& breakpoints)
{
	CPUBreakpoints = breakpoints;
}

void HD6309SetTraceTriggers(const std::vector<unsigned short>& triggers)
{
	CPUTraceTriggers = triggers;
}

void HD6309GetBlockStatsText(char* buf, int bufsize)
{
	BlockCacheStats s = blockCache.GetAndResetStats();
	BlockJit::Stats js = BlockJit::GetStats();
	uint64_t total_insns = s.block_insns + s.single_steps;
	double hit_pct = 0.0;
	double avg_block = 0.0;
	if (total_insns > 0)
		hit_pct = 100.0 * s.block_insns / total_insns;
	if (s.block_hits > 0)
		avg_block = (double)s.block_insns / s.block_hits;
	// Arena fraction shown as a percentage of the 16 MB JIT arena.
	double jit_arena_pct = 100.0 * (double)js.arena_used / (double)js.arena_size;
	uint32_t total_emitted_insns = js.insns_called + js.insns_inlined;
	double inline_pct = (total_emitted_insns > 0)
		? 100.0 * (double)js.insns_inlined / (double)total_emitted_insns
		: 0.0;
	// Share of block dispatches served by a native thunk this interval.
	// Chain transitions never re-enter the dispatcher, so they are
	// counted separately by the stub (and excluded from block_hits -
	// Blk%/i-per-b describe dispatcher entries only).
	uint64_t jit_runs = gJitBlockRuns;
	gJitBlockRuns = 0;
	uint64_t chain_runs = gJitChainRuns;
	gJitChainRuns = 0;
	double jit_run_pct = (s.block_hits > 0)
		? 100.0 * (double)jit_runs / (double)s.block_hits
		: 0.0;
	snprintf(buf, bufsize,
		"Blk:%.0f%% %.1fi/b %llurec %llurej %llucan %lluinv  "
		"JIT:%u/%.0f%% run:%.0f%% inl:%.0f%% chain:%llu fl:%u",
		hit_pct, avg_block,
		(unsigned long long)s.blocks_recorded,
		(unsigned long long)s.rejected_blocks,
		(unsigned long long)s.record_cancels,
		(unsigned long long)s.invalidations,
		(unsigned)js.blocks_emitted,
		jit_arena_pct,
		jit_run_pct,
		inline_pct,
		(unsigned long long)chain_runs,
		(unsigned)gJitArenaFlushes);
}

void Neg_D(const DecodedInst* inst)
{ //0
	temp16 = DPAGE_ADDR(inst);
	postbyte = MemRead8(temp16);
	temp8 = 0 - postbyte;
	cc[C] = temp8 > 0;
	cc[V] = (postbyte == 0x80);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8, temp16);
	CycleCounter += NatEmuCycles65;
}

void Oim_D(const DecodedInst* inst)
{//1 6309
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = dp.Reg | (inst->operand & 0xFF);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = DPAGE_ADDR(inst);
	}
	postbyte|= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=6;
}

void Aim_D(const DecodedInst* inst)
{//2 Phase 2 6309
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = dp.Reg | (inst->operand & 0xFF);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = DPAGE_ADDR(inst);
	}
	postbyte&= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=6;
}

void Com_D(const DecodedInst* inst)
{ //03
	temp16 = DPAGE_ADDR(inst);
	temp8=MemRead8(temp16);
	temp8=0xFF-temp8;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[C] = 1;
	cc[V] = 0;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Lsr_D(const DecodedInst* inst)
{ //04 S2
	temp16 = DPAGE_ADDR(inst);
	temp8 = MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8 = temp8 >>1;
	cc[Z] = ZTEST(temp8);
	cc[N] = 0;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Eim_D(const DecodedInst* inst)
{ //05 6309 Untested
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = dp.Reg | (inst->operand & 0xFF);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = DPAGE_ADDR(inst);
	}
	postbyte^= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=6;
}

void Ror_D(const DecodedInst* inst)
{ //06 S2
	temp16 = DPAGE_ADDR(inst);
	temp8=MemRead8(temp16);
	postbyte= cc[C]<<7;
	cc[C] = temp8 & 1;
	temp8 = (temp8 >> 1)| postbyte;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Asr_D(const DecodedInst* inst)
{ //7
	temp16 = DPAGE_ADDR(inst);
	temp8=MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8 = (temp8 & 0x80) | (temp8 >>1);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Asl_D(const DecodedInst* inst)
{ //8 
	temp16 = DPAGE_ADDR(inst);
	temp8=MemRead8(temp16);
	cc[C] = (temp8 & 0x80) >>7;
	cc[V] = cc[C] ^ ((temp8 & 0x40) >> 6);
	temp8 = temp8 <<1;
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Rol_D(const DecodedInst* inst)
{	//9
	temp16 = DPAGE_ADDR(inst);
	temp8 = MemRead8(temp16);
	postbyte=cc[C];
	cc[C] =(temp8 & 0x80)>>7;
	cc[V] = cc[C] ^ ((temp8 & 0x40) >>6);
	temp8 = (temp8<<1) | postbyte;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Dec_D(const DecodedInst* inst)
{ //A
	temp16 = DPAGE_ADDR(inst);
	temp8 = MemRead8(temp16)-1;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = temp8==0x7F;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Tim_D(const DecodedInst* inst)
{	//B 6309 Untested wcreate
	if (inst)
	{
		postbyte = inst->aux;
		temp8 = MemRead8(dp.Reg | (inst->operand & 0xFF));
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp8 = MemRead8(DPAGE_ADDR(inst));
	}
	postbyte&=temp8;
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=6;
}

void Inc_D(const DecodedInst* inst)
{ //C
	temp16 = DPAGE_ADDR(inst);
	temp8 = MemRead8(temp16)+1;
	cc[Z] = ZTEST(temp8);
	cc[V] = temp8==0x80;
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles65;
}

void Tst_D(const DecodedInst* inst)
{ //D
	temp16 = DPAGE_ADDR(inst);
	temp8 = MemRead8(temp16);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles64;
}

void Jmp_D(const DecodedInst* inst)
{	//E
	PC_REG = DPAGE_ADDR(inst);
	CycleCounter+=NatEmuCycles32;
}

void Clr_D(const DecodedInst* inst)
{	//F
	temp16 = DPAGE_ADDR(inst);
	MemWrite8(0,temp16);
	cc[Z] = 1;
	cc[N] = 0;
	cc[V] = 0;
	cc[C] = 0;
	CycleCounter+=NatEmuCycles65;
}

void LBeq_R(const DecodedInst* inst)
{ //1027
	*spostword = (signed short)OPERAND_16(inst);
	if (cc[Z])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBrn_R(const DecodedInst* inst)
{ //1021
	(void)OPERAND_16(inst);
	CycleCounter+=5;
}

void LBhi_R(const DecodedInst* inst)
{ //1022
	*spostword = (signed short)OPERAND_16(inst);
	if  (!(cc[C] | cc[Z]))
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBls_R(const DecodedInst* inst)
{ //1023
	*spostword = (signed short)OPERAND_16(inst);
	if (cc[C] | cc[Z])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBhs_R(const DecodedInst* inst)
{ //1024
	*spostword = (signed short)OPERAND_16(inst);
	if (!cc[C])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter += 5;
}

void LBcs_R(const DecodedInst* inst)
{ //1025
	*spostword = (signed short)OPERAND_16(inst);
	if (cc[C])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBne_R(const DecodedInst* inst)
{ //1026
	*spostword = (signed short)OPERAND_16(inst);
	if (!cc[Z])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBvc_R(const DecodedInst* inst)
{ //1028
	*spostword = (signed short)OPERAND_16(inst);
	if ( !cc[V])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBvs_R(const DecodedInst* inst)
{ //1029
	*spostword = (signed short)OPERAND_16(inst);
	if ( cc[V])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBpl_R(const DecodedInst* inst)
{ //102A
	*spostword = (signed short)OPERAND_16(inst);
if (!cc[N])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBmi_R(const DecodedInst* inst)
{ //102B
	*spostword = (signed short)OPERAND_16(inst);
if ( cc[N])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBge_R(const DecodedInst* inst)
{ //102C
	*spostword = (signed short)OPERAND_16(inst);
	if (! (cc[N] ^ cc[V]))
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBlt_R(const DecodedInst* inst)
{ //102D
	*spostword = (signed short)OPERAND_16(inst);
	if ( cc[V] ^ cc[N])
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBgt_R(const DecodedInst* inst)
{ //102E
	*spostword = (signed short)OPERAND_16(inst);
	if ( !( cc[Z] | (cc[N]^cc[V] ) ))
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void LBle_R(const DecodedInst* inst)
{	//102F
	*spostword = (signed short)OPERAND_16(inst);
	if ( cc[Z] | (cc[N]^cc[V]) )
	{
		PC_REG += *spostword;
		CycleCounter += NatEmuCycles10;
	}
	CycleCounter+=5;
}

void Addr(const DecodedInst* inst)
{ //1030 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2)
				source8 = getcc();
			else 
				source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp16 = source8 + dest8;
		switch (Dest)
		{
			case 2: 				setcc((unsigned char)temp16); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = (unsigned char)temp16; break;
		}
		cc[C] = (temp16 & 0x100) >> 8;
		cc[V] = OVERFLOW8(cc[C], source8, dest8, temp16);
		cc[N] = NTEST8(*ureg8[Dest]);
		cc[Z] = ZTEST(*ureg8[Dest]);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp32 = source16 + dest16;
		*xfreg16[Dest] = (unsigned short)temp32;
		cc[C] = (temp32 & 0x10000) >> 16;
		cc[V] = OVERFLOW16(cc[C], source16, dest16, temp32);
		cc[N] = NTEST16(*xfreg16[Dest]);
		cc[Z] = ZTEST(*xfreg16[Dest]);
	}
	CycleCounter += 4;
}

void Adcr(const DecodedInst* inst)
{ //1031 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp16 = source8 + dest8 + cc[C];
		switch (Dest)
		{
			case 2: 				setcc((unsigned char)temp16); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = (unsigned char)temp16; break;
		}
		cc[C] = (temp16 & 0x100) >> 8;
		cc[V] = OVERFLOW8(cc[C], source8, dest8, temp16);
		cc[N] = NTEST8(*ureg8[Dest]);
		cc[Z] = ZTEST(*ureg8[Dest]);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = (unsigned short)getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp32 = source16 + dest16 + cc[C];
		*xfreg16[Dest] = (unsigned short)temp32;
		cc[C] = (temp32 & 0x10000) >> 16;
		cc[V] = OVERFLOW16(cc[C], source16, dest16, temp32);
		cc[N] = NTEST16(*xfreg16[Dest]);		cc[Z] = ZTEST(*xfreg16[Dest]);
	}
	CycleCounter += 4;
}

void Subr(const DecodedInst* inst)
{ //1032 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp16 = dest8 - source8;
		switch (Dest)
		{
			case 2: 				setcc((unsigned char)temp16); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = (unsigned char)temp16; break;
		}
		cc[C] = (temp16 & 0x100) >> 8;
		cc[V] = cc[C] ^ ((dest8 ^ *ureg8[Dest] ^ source8) >> 7);
		cc[N] = *ureg8[Dest] >> 7;
		cc[Z] = ZTEST(*ureg8[Dest]);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp32 = dest16 - source16;
		cc[C] = (temp32 & 0x10000) >> 16;
		cc[V] = !!((dest16 ^ source16 ^ temp32 ^ (temp32 >> 1)) & 0x8000);
		*xfreg16[Dest] = (unsigned short)temp32;
		cc[N] = (temp32 & 0x8000) >> 15;
		cc[Z] = ZTEST(temp32);
	}
	CycleCounter += 4;
}

void Sbcr(const DecodedInst* inst)
{ //1033 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp16 = dest8 - source8 - cc[C];
		switch (Dest)
		{
			case 2: 				setcc((unsigned char)temp16); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = (unsigned char)temp16; break;
		}
		cc[C] = (temp16 & 0x100) >> 8;
		cc[V] = cc[C] ^ ((dest8 ^ *ureg8[Dest] ^ source8) >> 7);
		cc[N] = *ureg8[Dest] >> 7;
		cc[Z] = ZTEST(*ureg8[Dest]);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp32 = dest16 - source16 - cc[C];
		cc[C] = (temp32 & 0x10000) >> 16;
		cc[V] = !!((dest16 ^ source16 ^ temp32 ^ (temp32 >> 1)) & 0x8000);
		*xfreg16[Dest] = (unsigned short)temp32;
		cc[N] = (temp32 & 0x8000) >> 15;
		cc[Z] = ZTEST(temp32);
	}
	CycleCounter += 4;
}

void Andr(const DecodedInst* inst)
{ //1034 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp8 = dest8 & source8;
		switch (Dest)
		{
			case 2: 				setcc(temp8); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = temp8; break;
		}
		cc[N] = temp8 >> 7;
		cc[Z] = ZTEST(temp8);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = (unsigned short)getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp16 = dest16 & source16;
		*xfreg16[Dest] = temp16;
		cc[N] = temp16 >> 15;
		cc[Z] = ZTEST(temp16);
	}
	cc[V] = 0;
	CycleCounter += 4;
}

void Orr(const DecodedInst* inst)
{ //1035 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp8 = dest8 | source8;
		switch (Dest)
		{
			case 2: 				setcc(temp8); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = temp8; break;
		}
		cc[N] = temp8 >> 7;
		cc[Z] = ZTEST(temp8);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = (unsigned short)getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp16 = dest16 | source16;
		*xfreg16[Dest] = temp16;
		cc[N] = temp16 >> 15;
		cc[Z] = ZTEST(temp16);
	}
	cc[V] = 0;
	CycleCounter += 4;
}

void Eorr(const DecodedInst* inst)
{ //1036 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp8 = dest8 ^ source8;
		switch (Dest)
		{
			case 2: 				setcc(temp8); break;
			case 4: case 5: break; // never assign to zero reg
			default: 				*ureg8[Dest] = temp8; break;
		}
		cc[N] = temp8 >> 7;
		cc[Z] = ZTEST(temp8);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = (unsigned short)getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp16 = dest16 ^ source16;
		*xfreg16[Dest] = temp16;
		cc[N] = temp16 >> 15;
		cc[Z] = ZTEST(temp16);
	}
	cc[V] = 0;
	CycleCounter += 4;
}

void Cmpr(const DecodedInst* inst)
{ //1037 6309 - WallyZ 2019
	unsigned char dest8, source8;
	unsigned short dest16, source16;
	temp8 = OPERAND_8(inst);
	Source = temp8 >> 4;
	Dest = temp8 & 15;

	if (Dest > 7) // 8 bit dest
	{
		Dest &= 7;
		if (Dest == 2) dest8 = getcc();
		else dest8 = *ureg8[Dest];

		if (Source > 7) // 8 bit source
		{
			Source &= 7;
			if (Source == 2) source8 = getcc();
			else source8 = *ureg8[Source];
		}
		else // 16 bit source - demote to 8 bit
		{
			Source &= 7;
			source8 = (unsigned char)*xfreg16[Source];
		}

		temp16 = dest8 - source8;
		temp8 = (unsigned char)temp16;
		cc[C] = (temp16 & 0x100) >> 8;
		cc[V] = cc[C] ^ ((dest8 ^ temp8 ^ source8) >> 7);
		cc[N] = temp8 >> 7;
		cc[Z] = ZTEST(temp8);
	}
	else // 16 bit dest
	{
		dest16 = *xfreg16[Dest];

		if (Source < 8) // 16 bit source
		{
			source16 = *xfreg16[Source];
		}
		else // 8 bit source - promote to 16 bit
		{
			Source &= 7;
			switch (Source)
			{
			case 0: case 1: source16 = D_REG; break; // A & B Reg
			case 2:	        source16 = (unsigned short)getcc(); break; // CC
			case 3:	        source16 = dp.Reg; break; // DP
			case 4: case 5: source16 = 0; break; // Zero Reg
			case 6: case 7: source16 = W_REG; break; // E & F Reg
			}
		}

		temp32 = dest16 - source16;
		cc[C] = (temp32 & 0x10000) >> 16;
		cc[V] = !!((dest16 ^ source16 ^ temp32 ^ (temp32 >> 1)) & 0x8000);
		cc[N] = (temp32 & 0x8000) >> 15;
		cc[Z] = ZTEST(temp32);
	}
	CycleCounter += 4;
}

void Pshsw(const DecodedInst* inst)
{ //1038 DONE 6309
	MemWrite8((F_REG),--S_REG);
	MemWrite8((E_REG),--S_REG);
	CycleCounter+=6;
}

void Pulsw(const DecodedInst* inst)
{	//1039 6309 Untested wcreate
	E_REG=MemRead8( S_REG++);
	F_REG=MemRead8( S_REG++);
	CycleCounter+=6;
}

void Pshuw(const DecodedInst* inst)
{ //103A 6309 Untested
	MemWrite8((F_REG),--U_REG);
	MemWrite8((E_REG),--U_REG);
	CycleCounter+=6;
}

void Puluw(const DecodedInst* inst)
{ //103B 6309 Untested
	E_REG=MemRead8( U_REG++);
	F_REG=MemRead8( U_REG++);
	CycleCounter+=6;
}

void Swi2_I(const DecodedInst* inst)
{ //103F
	cc[E]=1;
	MemWrite8( pc.B.lsb,--S_REG);
	MemWrite8( pc.B.msb,--S_REG);
	MemWrite8( u.B.lsb,--S_REG);
	MemWrite8( u.B.msb,--S_REG);
	MemWrite8( y.B.lsb,--S_REG);
	MemWrite8( y.B.msb,--S_REG);
	MemWrite8( x.B.lsb,--S_REG);
	MemWrite8( x.B.msb,--S_REG);
	MemWrite8( dp.B.msb,--S_REG);
	if (md[NATIVE6309])
	{
		MemWrite8((F_REG),--S_REG);
		MemWrite8((E_REG),--S_REG);
		CycleCounter+=2;
	}
	MemWrite8(B_REG,--S_REG);
	MemWrite8(A_REG,--S_REG);
	MemWrite8(getcc(),--S_REG);
	PC_REG=MemRead16(VSWI2);
	CycleCounter+=20;
}

void Negd_I(const DecodedInst* inst)
{ //1040 Phase 5 6309
	D_REG = 0-D_REG;
	cc[C] = temp16>0;
	cc[V] = D_REG==0x8000;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Comd_I(const DecodedInst* inst)
{ //1043 6309
	D_REG = 0xFFFF- D_REG;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Lsrd_I(const DecodedInst* inst)
{ //1044 6309
	cc[C] = D_REG & 1;
	D_REG = D_REG>>1;
	cc[Z] = ZTEST(D_REG);
	cc[N] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Rord_I(const DecodedInst* inst)
{ //1046 6309 Untested
	postword=cc[C]<<15;
	cc[C] = D_REG & 1;
	D_REG = (D_REG>>1) | postword;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Asrd_I(const DecodedInst* inst)
{ //1047 6309 Untested TESTED NITRO MULTIVUE
	cc[C] = D_REG & 1;
	D_REG = (D_REG & 0x8000) | (D_REG >> 1);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Asld_I(const DecodedInst* inst)
{ //1048 6309
	cc[C] = D_REG >>15;
	cc[V] =  cc[C] ^((D_REG & 0x4000)>>14);
	D_REG = D_REG<<1;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Rold_I(const DecodedInst* inst)
{ //1049 6309 Untested
	postword=cc[C];
	cc[C] = D_REG >>15;
	cc[V] = cc[C] ^ ((D_REG & 0x4000)>>14);
	D_REG= (D_REG<<1) | postword;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Decd_I(const DecodedInst* inst)
{ //104A 6309
	D_REG--;
	cc[Z] = ZTEST(D_REG);
	cc[V] = D_REG==0x7FFF;
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Incd_I(const DecodedInst* inst)
{ //104C 6309
	D_REG++;
	cc[Z] = ZTEST(D_REG);
	cc[V] = D_REG==0x8000;
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles32;
}

void Tstd_I(const DecodedInst* inst)
{ //104D 6309
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Clrd_I(const DecodedInst* inst)
{ //104F 6309
	D_REG= 0;
	cc[C] = 0;
	cc[V] = 0;
	cc[N] = 0;
	cc[Z] = 1;
	CycleCounter+=NatEmuCycles32;
}

void Comw_I(const DecodedInst* inst)
{ //1053 6309 Untested
	W_REG= 0xFFFF- W_REG;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Lsrw_I(const DecodedInst* inst)
{ //1054 6309 Untested
	cc[C] = W_REG & 1;
	W_REG= W_REG>>1;
	cc[Z] = ZTEST(W_REG);
	cc[N] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Rorw_I(const DecodedInst* inst)
{ //1056 6309 Untested
	postword=cc[C]<<15;
	cc[C] = W_REG & 1;
	W_REG= (W_REG>>1) | postword;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles32;
}

void Rolw_I(const DecodedInst* inst)
{ //1059 6309
	postword=cc[C];
	cc[C] = W_REG >>15;
	cc[V] = cc[C] ^ ((W_REG & 0x4000)>>14);
	W_REG= ( W_REG<<1) | postword;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles32;
}

void Decw_I(const DecodedInst* inst)
{ //105A 6309
	W_REG--;
	cc[Z] = ZTEST(W_REG);
	cc[V] = W_REG==0x7FFF;
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles32;
}

void Incw_I(const DecodedInst* inst)
{ //105C 6309
	W_REG++;
	cc[Z] = ZTEST(W_REG);
	cc[V] = W_REG==0x8000;
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles32;
}

void Tstw_I(const DecodedInst* inst)
{ //105D Untested 6309 wcreate
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;	
	CycleCounter+=NatEmuCycles32;
}

void Clrw_I(const DecodedInst* inst)
{ //105F 6309
	W_REG = 0;
	cc[C] = 0;
	cc[V] = 0;
	cc[N] = 0;
	cc[Z] = 1;
	CycleCounter+=NatEmuCycles32;
}

void Subw_M(const DecodedInst* inst)
{ //1080 6309 CHECK
	postword=OPERAND_16(inst);
	temp16= W_REG-postword;
	cc[C] = temp16 > W_REG;
	cc[V] = OVERFLOW16(cc[C],temp16,W_REG,postword);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	W_REG= temp16;
	CycleCounter+=NatEmuCycles54;
}

void Cmpw_M(const DecodedInst* inst)
{ //1081 6309 CHECK
	postword=OPERAND_16(inst);
	temp16= W_REG-postword;
	cc[C] = temp16 > W_REG;
	cc[V] = OVERFLOW16(cc[C],temp16,W_REG,postword);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles54;
}

void Sbcd_M(const DecodedInst* inst)
{ //1082 6309
	postword=OPERAND_16(inst);
	temp32=D_REG-postword-cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,D_REG,postword);
	D_REG= temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpd_M(const DecodedInst* inst)
{ //1083
	postword=OPERAND_16(inst);
	temp16 = D_REG-postword;
	cc[C] = temp16 > D_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,D_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles54;
}

void Andd_M(const DecodedInst* inst)
{ //1084 6309
	D_REG &= OPERAND_16(inst);
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Bitd_M(const DecodedInst* inst)
{ //1085 6309 Untested
	temp16= D_REG & OPERAND_16(inst);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Ldw_M(const DecodedInst* inst)
{ //1086 6309
	W_REG=OPERAND_16(inst);
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter += 4;
}

void Eord_M(const DecodedInst* inst)
{ //1088 6309 Untested
	D_REG ^= OPERAND_16(inst);
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Adcd_M(const DecodedInst* inst)
{ //1089 6309
	postword=OPERAND_16(inst);
	temp32= D_REG + postword + cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],postword,temp32,D_REG);
	cc[H] = ((D_REG ^ temp32 ^ postword) & 0x100)>>8;
	D_REG = temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles54;
}

void Ord_M(const DecodedInst* inst)
{ //108A 6309 Untested
	D_REG |= OPERAND_16(inst);
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Addw_M(const DecodedInst* inst)
{ //108B Phase 5 6309
	temp16=OPERAND_16(inst);
	temp32= W_REG+ temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG = temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpy_M(const DecodedInst* inst)
{ //108C
	postword=OPERAND_16(inst);
	temp16 = Y_REG-postword;
	cc[C] = temp16 > Y_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,Y_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles54;
}
	
void Ldy_M(const DecodedInst* inst)
{ //108E
	Y_REG = OPERAND_16(inst);
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter += 4;
}

void Subw_D(const DecodedInst* inst)
{ //1090 Untested 6309
	temp16= MemRead16(DPAGE_ADDR(inst));
	temp32= W_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG = temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles75;
}

void Cmpw_D(const DecodedInst* inst)
{ //1091 6309 Untested
	postword=MemRead16(DPAGE_ADDR(inst));
	temp16= W_REG - postword ;
	cc[C] = temp16 > W_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,W_REG); 
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
}

void Sbcd_D(const DecodedInst* inst)
{ //1092 6309
	postword= MemRead16(DPAGE_ADDR(inst));
	temp32=D_REG-postword-cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,D_REG,postword);
	D_REG= temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles75;
}

void Cmpd_D(const DecodedInst* inst)
{ //1093
	postword=MemRead16(DPAGE_ADDR(inst));
	temp16= D_REG - postword ;
	cc[C] = temp16 > D_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,D_REG); 
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
}

void Andd_D(const DecodedInst* inst)
{ //1094 6309 Untested
	postword=MemRead16(DPAGE_ADDR(inst));
	D_REG&=postword;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles75;
}

void Bitd_D(const DecodedInst* inst)
{ //1095 6309 Untested
	temp16= D_REG & MemRead16(DPAGE_ADDR(inst));
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles75;
}

void Ldw_D(const DecodedInst* inst)
{ //1096 6309
	W_REG = MemRead16(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Stw_D(const DecodedInst* inst)
{ //1097 6309
	MemWrite16(W_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Eord_D(const DecodedInst* inst)
{ //1098 6309 Untested
	D_REG^=MemRead16(DPAGE_ADDR(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles75;
}

void Adcd_D(const DecodedInst* inst)
{ //1099 6309
	postword=MemRead16(DPAGE_ADDR(inst));
	temp32= D_REG + postword + cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],postword,temp32,D_REG);
	cc[H] = ((D_REG ^ temp32 ^ postword) & 0x100)>>8;
	D_REG = temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles75;
}

void Ord_D(const DecodedInst* inst)
{ //109A 6309 Untested
	D_REG|=MemRead16(DPAGE_ADDR(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles75;
}

void Addw_D(const DecodedInst* inst)
{ //109B 6309
	temp16=MemRead16(DPAGE_ADDR(inst));
	temp32= W_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG = temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles75;
}

void Cmpy_D(const DecodedInst* inst)
{	//109C
	postword=MemRead16(DPAGE_ADDR(inst));
	temp16= Y_REG - postword ;
	cc[C] = temp16 > Y_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,Y_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
}

void Ldy_D(const DecodedInst* inst)
{ //109E
	Y_REG=MemRead16(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(Y_REG);	
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}
	
void Sty_D(const DecodedInst* inst)
{ //109F
	MemWrite16(Y_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Subw_X(const DecodedInst* inst)
{ //10A0 6309 MODDED
	temp16=MemRead16(INDEXED_EA(inst));
	temp32=W_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG= temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles76;
}

void Cmpw_X(const DecodedInst* inst)
{ //10A1 6309
	postword=MemRead16(INDEXED_EA(inst));
	temp16= W_REG - postword ;
	cc[C] = temp16 > W_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,W_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles76;
}

void Sbcd_X(const DecodedInst* inst)
{ //10A2 6309
	postword=MemRead16(INDEXED_EA(inst));
	temp32=D_REG-postword-cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],postword,temp32,D_REG);
	D_REG= temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles76;
}

void Cmpd_X(const DecodedInst* inst)
{ //10A3
	postword=MemRead16(INDEXED_EA(inst));
	temp16= D_REG - postword ;
	cc[C] = temp16 > D_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,D_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles76;
}

void Andd_X(const DecodedInst* inst)
{ //10A4 6309
	D_REG&=MemRead16(INDEXED_EA(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Bitd_X(const DecodedInst* inst)
{ //10A5 6309 Untested
	temp16= D_REG & MemRead16(INDEXED_EA(inst));
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Ldw_X(const DecodedInst* inst)
{ //10A6 6309
	W_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=6;
}

void Stw_X(const DecodedInst* inst)
{ //10A7 6309
	MemWrite16(W_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=6;
}

void Eord_X(const DecodedInst* inst)
{ //10A8 6309 Untested TESTED NITRO 
	D_REG ^= MemRead16(INDEXED_EA(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Adcd_X(const DecodedInst* inst)
{ //10A9 6309 untested
	postword=MemRead16(INDEXED_EA(inst));
	temp32 = D_REG + postword + cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],postword,temp32,D_REG);
	cc[H] = (((D_REG ^ temp32 ^ postword) & 0x100)>>8);
	D_REG = temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles76;
}

void Ord_X(const DecodedInst* inst)
{ //10AA 6309 Untested wcreate
	D_REG |= MemRead16(INDEXED_EA(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Addw_X(const DecodedInst* inst)
{ //10AB 6309 Untested TESTED NITRO CHECK no Half carry?
	temp16=MemRead16(INDEXED_EA(inst));
	temp32= W_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG= temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles76;
}

void Cmpy_X(const DecodedInst* inst)
{ //10AC
	postword=MemRead16(INDEXED_EA(inst));
	temp16= Y_REG - postword ;
	cc[C] = temp16 > Y_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,Y_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles76;
}

void Ldy_X(const DecodedInst* inst)
{ //10AE
	Y_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=6;
	}

void Sty_X(const DecodedInst* inst)
{ //10AF
	MemWrite16(Y_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=6;
}

void Subw_E(const DecodedInst* inst)
{ //10B0 6309 Untested
	temp16=MemRead16(EXTENDED_ADDR(inst));
	temp32=W_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG= temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles86;
}

void Cmpw_E(const DecodedInst* inst)
{ //10B1 6309 Untested
	postword=MemRead16(EXTENDED_ADDR(inst));
	temp16 = W_REG-postword;
	cc[C] = temp16 > W_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,W_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles86;
}

void Sbcd_E(const DecodedInst* inst)
{ //10B2 6309 Untested
	temp16=MemRead16(EXTENDED_ADDR(inst));
	temp32=D_REG-temp16-cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG= temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles86;
}

void Cmpd_E(const DecodedInst* inst)
{ //10B3
	postword=MemRead16(EXTENDED_ADDR(inst));
	temp16 = D_REG-postword;
	cc[C] = temp16 > D_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,D_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles86;
}

void Andd_E(const DecodedInst* inst)
{ //10B4 6309 Untested
	D_REG &= MemRead16(EXTENDED_ADDR(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles86;
}

void Bitd_E(const DecodedInst* inst)
{ //10B5 6309 Untested CHECK NITRO
	temp16= D_REG & MemRead16(EXTENDED_ADDR(inst));
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles86;
}

void Ldw_E(const DecodedInst* inst)
{ //10B6 6309
	W_REG=MemRead16(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Stw_E(const DecodedInst* inst)
{ //10B7 6309
	MemWrite16(W_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Eord_E(const DecodedInst* inst)
{ //10B8 6309 Untested
	D_REG ^= MemRead16(EXTENDED_ADDR(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles86;
}

void Adcd_E(const DecodedInst* inst)
{ //10B9 6309 untested
	postword = MemRead16(EXTENDED_ADDR(inst));
	temp32 = D_REG + postword + cc[C];
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],postword,temp32,D_REG);
	cc[H] = (((D_REG ^ temp32 ^ postword) & 0x100)>>8);
	D_REG = temp32;
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles86;
}

void Ord_E(const DecodedInst* inst)
{ //10BA 6309 Untested
	D_REG |= MemRead16(EXTENDED_ADDR(inst));
	cc[N] = NTEST16(D_REG);
	cc[Z] = ZTEST(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles86;
}

void Addw_E(const DecodedInst* inst)
{ //10BB 6309 Untested
	temp16=MemRead16(EXTENDED_ADDR(inst));
	temp32= W_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,W_REG);
	W_REG= temp32;
	cc[Z] = ZTEST(W_REG);
	cc[N] = NTEST16(W_REG);
	CycleCounter+=NatEmuCycles86;
}

void Cmpy_E(const DecodedInst* inst)
{ //10BC
	postword=MemRead16(EXTENDED_ADDR(inst));
	temp16 = Y_REG-postword;
	cc[C] = temp16 > Y_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,Y_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles86;
}

void Ldy_E(const DecodedInst* inst)
{ //10BE
	Y_REG=MemRead16(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Sty_E(const DecodedInst* inst)
{ //10BF
	MemWrite16(Y_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(Y_REG);
	cc[N] = NTEST16(Y_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Lds_I(const DecodedInst* inst)
{  //10CE
	const unsigned short oS_REG = S_REG;
	S_REG=OPERAND_16(inst);
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=4;
	IDEBUG(SetStack(S_REG, oS_REG));
}

void Ldq_D(const DecodedInst* inst)
{ //10DC 6309
	Q_REG=MemRead32(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles87;
}

void Stq_D(const DecodedInst* inst)
{ //10DD 6309
	MemWrite32(Q_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles87;
}

void Lds_D(const DecodedInst* inst)
{ //10DE
	S_REG=MemRead16(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Sts_D(const DecodedInst* inst)
{ //10DF 6309
	MemWrite16(S_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Ldq_X(const DecodedInst* inst)
{ //10EC 6309
	Q_REG=MemRead32(INDEXED_EA(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=8;
}

void Stq_X(const DecodedInst* inst)
{ //10ED 6309 DONE
	MemWrite32(Q_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=8;
}


void Lds_X(const DecodedInst* inst)
{ //10EE
	S_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=6;
}

void Sts_X(const DecodedInst* inst)
{ //10EF 6309
	MemWrite16(S_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=6;
}

void Ldq_E(const DecodedInst* inst)
{ //10FC 6309
	Q_REG=MemRead32(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles98;
}

void Stq_E(const DecodedInst* inst)
{ //10FD 6309
	MemWrite32(Q_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles98;
}

void Lds_E(const DecodedInst* inst)
{ //10FE
	S_REG=MemRead16(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Sts_E(const DecodedInst* inst)
{ //10FF 6309
	MemWrite16(S_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(S_REG);
	cc[N] = NTEST16(S_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles76;
}

void Band(const DecodedInst* inst)
{ //1130 6309 untested
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;
	
	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) == 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() & ~(1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] &= ~(1 << Dest);
            break;
        }
	}
	// Else nothing changes
	CycleCounter+=NatEmuCycles76;
}

void Biand(const DecodedInst* inst)
{ //1131 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) != 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() & ~(1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] &= ~(1 << Dest);
            break;
        }
  }
	// Else do nothing
	CycleCounter+=NatEmuCycles76;
}

void Bor(const DecodedInst* inst)
{ //1132 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) != 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() | (1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] |= (1 << Dest);
            break;
        }
	}
	// Else do nothing
	CycleCounter+=NatEmuCycles76;
}

void Bior(const DecodedInst* inst)
{ //1133 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) == 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() | (1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] |= (1 << Dest);
            break;
        }
  }
	// Else do nothing
	CycleCounter+=NatEmuCycles76;
}

void Beor(const DecodedInst* inst)
{ //1134 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) != 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() ^ (1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] ^= (1 << Dest);
            break;
        }
	}
	CycleCounter+=NatEmuCycles76;
}

void Bieor(const DecodedInst* inst)
{ //1135 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) == 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() ^ (1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] ^= (1 << Dest);
            break;
        }
    }
	CycleCounter+=NatEmuCycles76;
}

void Ldbt(const DecodedInst* inst)
{ //1136 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp8 = MemRead8(dp.Reg | (postword & 0xFF));
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

	if ((temp8 & (1 << Source)) != 0)
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() | (1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] |= (1 << Dest);
            break;
        }
    }
	else
	{
        switch (postbyte)
        {
        case 0 : // CC Reg
            setcc(getcc() & ~(1 << Dest));
            break;
        case 1 : // A Reg
        case 2 : // B Reg
            *ureg8[postbyte-1] &= ~(1 << Dest);
            break;
        }
	}
	CycleCounter+=NatEmuCycles76;
}

void Stbt(const DecodedInst* inst)
{ //1137 6309
	postword = OPERAND_16(inst);
	postbyte = (unsigned char)(postword >> 8);
	temp16 = dp.Reg | (postword & 0xFF);
	temp8 = MemRead8(temp16);
	Source = (postbyte >> 3) & 7;
	Dest = postbyte & 7;
	postbyte >>= 6;

	if (postbyte == 3)
	{
		InvalidInsHandler(nullptr);
		return;
	}

    switch (postbyte)
    {
    case 0: // CC Reg
        postbyte = getcc();
        break;
    case 1: // A Reg
    case 2: // B Reg
        postbyte = *ureg8[postbyte-1];
        break;
    }

	if ((postbyte & (1 << Source)) != 0)
	{
		temp8 |= (1 << Dest);
	}
	else
	{
		temp8 &= ~(1 << Dest);
	}
	MemWrite8(temp8, temp16);
	CycleCounter+=NatEmuCycles87;
}

void Tfm1(const DecodedInst* inst)
{ //1138 TFM R+,R+ 6309
	postbyte = OPERAND_8(inst);

	if (W_REG == 0)
	{
		CycleCounter += 6;
		DoingTFM = false;
		return;
	}
	DoingTFM = true;

	Source=postbyte>>4;
	Dest=postbyte&15;

	if (Source > 4 || Dest > 4)
	{
		InvalidInsHandler(nullptr);
		return;
	}
  
  temp8 = MemRead8(*xfreg16[Source]);
  (*xfreg16[Source])++;
  MemWrite8(temp8, *xfreg16[Dest]);
  (*xfreg16[Dest])++;
  W_REG--;
	CycleCounter += 3;
	PC_REG -= (inst ? inst->length : 3);
}

void Tfm2(const DecodedInst* inst)
{ //1139 TFM R-,R- Phase 3 6309
	postbyte = OPERAND_8(inst);

	if (W_REG == 0)
	{
		CycleCounter+=6;
		DoingTFM = false;
		return;
	}			
	DoingTFM = true;

	Source=postbyte>>4;
	Dest=postbyte&15;

	if (Source > 4 || Dest > 4)
	{
		InvalidInsHandler(nullptr);
		return;
	}

  temp8 = MemRead8(*xfreg16[Source]);
  (*xfreg16[Source])--;
  MemWrite8(temp8, *xfreg16[Dest]);
  (*xfreg16[Dest])--;

  W_REG--;
	CycleCounter+=3;
	PC_REG -= (inst ? inst->length : 3);
}

void Tfm3(const DecodedInst* inst)
{ //113A 6309 TFM R+,R 6309
	postbyte = OPERAND_8(inst);

	if (W_REG == 0)
	{
		CycleCounter+=6;
		DoingTFM = false;
		return;
	}			
	DoingTFM = true;

	Source = postbyte >> 4;
	Dest = postbyte & 15;

	if (Source > 4 || Dest > 4)
	{
		InvalidInsHandler(nullptr);
		return;
	}

  temp8 = MemRead8(*xfreg16[Source]);
  (*xfreg16[Source])++;
  MemWrite8(temp8, *xfreg16[Dest]);

  W_REG--;
	PC_REG -= (inst ? inst->length : 3); // Hit the same instruction on the next loop if not done copying
	CycleCounter += 3;
}

void Tfm4(const DecodedInst* inst)
{ //113B TFM R,R+ 6309 
	postbyte = OPERAND_8(inst);

	if (W_REG == 0)
	{
		CycleCounter+=6;
		DoingTFM = false;
		return;
	}			
	DoingTFM = true;

	Source=postbyte>>4;
	Dest=postbyte&15;

	if (Source > 4 || Dest > 4)
	{
		InvalidInsHandler(nullptr);
		return;
	}

  temp8 = MemRead8(*xfreg16[Source]);
  MemWrite8(temp8, *xfreg16[Dest]);
  (*xfreg16[Dest])++;
  W_REG--;
	PC_REG -= (inst ? inst->length : 3); // Hit the same instruction on the next loop if not done copying
	CycleCounter+=3;
}

void Bitmd_M(const DecodedInst* inst)
{ //113C  6309
	postbyte = OPERAND_8(inst) & 0xC0;
	temp8 = getmd() & postbyte;
	cc[Z] = ZTEST(temp8);
	if (temp8 & 0x80) md[7] = 0;
	if (temp8 & 0x40) md[6] = 0;
	CycleCounter+=4;
}

void Ldmd_M(const DecodedInst* inst)
{ //113D DONE 6309
	mdbits= OPERAND_8(inst)&0x03;
	setmd(mdbits);
	CycleCounter+=5;
}

void Swi3_I(const DecodedInst* inst)
{ //113F
	cc[E]=1;
	MemWrite8( pc.B.lsb,--S_REG);
	MemWrite8( pc.B.msb,--S_REG);
	MemWrite8( u.B.lsb,--S_REG);
	MemWrite8( u.B.msb,--S_REG);
	MemWrite8( y.B.lsb,--S_REG);
	MemWrite8( y.B.msb,--S_REG);
	MemWrite8( x.B.lsb,--S_REG);
	MemWrite8( x.B.msb,--S_REG);
	MemWrite8( dp.B.msb,--S_REG);
	if (md[NATIVE6309])
	{
		MemWrite8((F_REG),--S_REG);
		MemWrite8((E_REG),--S_REG);
		CycleCounter+=2;
	}
	MemWrite8(B_REG,--S_REG);
	MemWrite8(A_REG,--S_REG);
	MemWrite8(getcc(),--S_REG);
	PC_REG=MemRead16(VSWI3);
	CycleCounter+=20;
}

void Come_I(const DecodedInst* inst)
{ //1143 6309 Untested
	E_REG = 0xFF- E_REG;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Dece_I(const DecodedInst* inst)
{ //114A 6309
	E_REG--;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = E_REG==0x7F;
	CycleCounter+=NatEmuCycles32;
}

void Ince_I(const DecodedInst* inst)
{ //114C 6309
	E_REG++;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = E_REG==0x80;
	CycleCounter+=NatEmuCycles32;
}

void Tste_I(const DecodedInst* inst)
{ //114D 6309 Untested TESTED NITRO
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Clre_I(const DecodedInst* inst)
{ //114F 6309
	E_REG= 0;
	cc[C] = 0;
	cc[V] = 0;
	cc[N] = 0;
	cc[Z] = 1;
	CycleCounter+=NatEmuCycles32;
}

void Comf_I(const DecodedInst* inst)
{ //1153 6309 Untested
	F_REG= 0xFF- F_REG;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Decf_I(const DecodedInst* inst)
{ //115A 6309
	F_REG--;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = F_REG==0x7F;
	CycleCounter += NatEmuCycles32;
}

void Incf_I(const DecodedInst* inst)
{ //115C 6309 Untested
	F_REG++;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = F_REG==0x80;
	CycleCounter+=NatEmuCycles32;
}

void Tstf_I(const DecodedInst* inst)
{ //115D 6309
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles32;
}

void Clrf_I(const DecodedInst* inst)
{ //115F 6309 Untested wcreate
	F_REG= 0;
	cc[C] = 0;
	cc[V] = 0;
	cc[N] = 0;
	cc[Z] = 1;
	CycleCounter+=NatEmuCycles32;
}

void Sube_M(const DecodedInst* inst)
{ //1180 6309 Untested
	postbyte=OPERAND_8(inst);
	temp16 = E_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	CycleCounter+=3;
}

void Cmpe_M(const DecodedInst* inst)
{ //1181 6309
	postbyte=OPERAND_8(inst);
	temp8= E_REG-postbyte;
	cc[C] = temp8 > E_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,E_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=3;
}

void Cmpu_M(const DecodedInst* inst)
{ //1183
	postword=OPERAND_16(inst);
	temp16 = U_REG-postword;
	cc[C] = temp16 > U_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,U_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles54;
}

void Lde_M(const DecodedInst* inst)
{ //1186 6309
	E_REG= OPERAND_8(inst);
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=3;
}

void Adde_M(const DecodedInst* inst)
{ //118B 6309
	postbyte=OPERAND_8(inst);
	temp16=E_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((E_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] =OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[N] = NTEST8(E_REG);
	cc[Z] = ZTEST(E_REG);
	CycleCounter+=3;
}

void Cmps_M(const DecodedInst* inst)
{ //118C
	postword=OPERAND_16(inst);
	temp16 = S_REG-postword;
	cc[C] = temp16 > S_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,S_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles54;
}

void Divd_M(const DecodedInst* inst)
{ //118D 6309
	postbyte = OPERAND_8(inst);

	if (postbyte == 0)
	{
		CycleCounter+=3;
		DivbyZero(nullptr);
		return;			
	}

	postword = D_REG;
	stemp16 = (signed short)postword / (signed char)postbyte;

	if ((stemp16 > 255) || (stemp16 < -256)) //Abort
	{
		cc[V] = 1;
		cc[N] = 0;
		cc[Z] = 0;
		cc[C] = 0;
		CycleCounter+=17;
		return;
	}

	A_REG = (unsigned char)((signed short)postword % (signed char)postbyte);
	B_REG = (unsigned char) stemp16;

	if ((stemp16 > 127) || (stemp16 < -128)) 
	{
		cc[V] = 1;
		cc[N] = 1;
	}
	else
	{
		cc[Z] = ZTEST(B_REG);
		cc[N] = NTEST8(B_REG);
		cc[V] = 0;
	}
	cc[C] = B_REG & 1;
	CycleCounter+=25;
}

void Divq_M(const DecodedInst* inst)
{ //118E 6309
	postword = OPERAND_16(inst);

	if(postword == 0)
	{
		CycleCounter+=4;
		DivbyZero(nullptr);
		return;			
	}

	temp32 = Q_REG;
	// 64 bits: $80000000 / -1 does not fit in 32, and x86 hosts trap on it
	const long long quotient = (long long)(signed int)temp32 / (signed short int)postword;

	if ((quotient > 65535) || (quotient < -65536)) //Abort
	{
		cc[V] = 1;
		cc[N] = 0;
		cc[Z] = 0;
		cc[C] = 0;
		CycleCounter+=34-21;
		return;
	}

	D_REG = (unsigned short)((signed int)temp32 % (signed short int)postword);
	W_REG = (unsigned short)quotient;
	if ((quotient > 32767) || (quotient < -32768)) 
	{
		cc[V] = 1;
		cc[N] = 1;
		cc[Z] = 0;
	}
	else
	{
		cc[Z] = ZTEST(W_REG);
		cc[N] = NTEST16(W_REG);
		cc[V] = 0;
	}
	cc[C] = F_REG & 1;
	CycleCounter+=34;
}

void Muld_M(const DecodedInst* inst)
{ //118F Phase 5 6309
	Q_REG =  (signed short)D_REG * (signed short)OPERAND_16(inst);
	cc[C] = 0; 
	cc[Z] = ZTEST(Q_REG);
	cc[V] = 0;
	cc[N] = NTEST32(Q_REG);
	CycleCounter+=28;
}

void Sube_D(const DecodedInst* inst)
{ //1190 6309 Untested HERE
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp16 = E_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpe_D(const DecodedInst* inst)
{ //1191 6309 Untested
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp8= E_REG-postbyte;
	cc[C] = temp8 > E_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,E_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles54;
}

void Cmpu_D(const DecodedInst* inst)
{ //1193
	postword=MemRead16(DPAGE_ADDR(inst));
	temp16= U_REG - postword ;
	cc[C] = temp16 > U_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,U_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
	}

void Lde_D(const DecodedInst* inst)
{ //1196 6309
	E_REG= MemRead8(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Ste_D(const DecodedInst* inst)
{ //1197 Phase 5 6309
	MemWrite8(E_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Adde_D(const DecodedInst* inst)
{ //119B 6309 Untested
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp16=E_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((E_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[N] = NTEST8(E_REG);
	cc[Z] =ZTEST(E_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmps_D(const DecodedInst* inst)
{ //119C
	postword=MemRead16(DPAGE_ADDR(inst));
	temp16= S_REG - postword ;
	cc[C] = temp16 > S_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,S_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
}

void Divd_D(const DecodedInst* inst)
{ //119D 6309 02292008
	postbyte = MemRead8(DPAGE_ADDR(inst));

	if (postbyte == 0)
	{
		CycleCounter+=3;
		DivbyZero(nullptr);
		return;			
	}

	postword = D_REG;
	stemp16 = (signed short)postword / (signed char)postbyte;

	if ((stemp16 > 255) || (stemp16 < -256)) //Abort
	{
		cc[V] = 1;
		cc[N] = 0;
		cc[Z] = 0;
		cc[C] = 0;
		CycleCounter+=19;
		return;
	}

	A_REG = (unsigned char)((signed short)postword % (signed char)postbyte);
	B_REG = (unsigned char) stemp16;

	if ((stemp16 > 127) || (stemp16 < -128)) 
	{
		cc[V] = 1;
		cc[N] = 1;
	}
	else
	{
		cc[Z] = ZTEST(B_REG);
		cc[N] = NTEST8(B_REG);
		cc[V] = 0;
	}
	cc[C] = B_REG & 1;
	CycleCounter += NatEmuCycles2726;
}

void Divq_D(const DecodedInst* inst)
{ //119E 6309
	postword = MemRead16(DPAGE_ADDR(inst));

	if(postword == 0)
	{
		CycleCounter+=4;
		DivbyZero(nullptr);
		return;			
	}

	temp32 = Q_REG;
	// 64 bits: $80000000 / -1 does not fit in 32, and x86 hosts trap on it
	const long long quotient = (long long)(signed int)temp32 / (signed short int)postword;

	if ((quotient > 65535) || (quotient < -65536)) //Abort
	{
		cc[V] = 1;
		cc[N] = 0;
		cc[Z] = 0;
		cc[C] = 0;
		CycleCounter+=NatEmuCycles3635-21;
		return;
	}

	D_REG = (unsigned short)((signed int)temp32 % (signed short int)postword);
	W_REG = (unsigned short)quotient;
	if ((quotient > 32767) || (quotient < -32768)) 
	{
		cc[V] = 1;
		cc[N] = 1;
		cc[Z] = 0;
	}
	else
	{
		cc[Z] = ZTEST(W_REG);
		cc[N] = NTEST16(W_REG);
		cc[V] = 0;
	}
	cc[C] = F_REG & 1;
  CycleCounter+=NatEmuCycles3635;
}

void Muld_D(const DecodedInst* inst)
{ //119F 6309 02292008
	Q_REG = (signed short)D_REG * (signed short)MemRead16(DPAGE_ADDR(inst));
	cc[C] = 0;
	cc[Z] = ZTEST(Q_REG);
	cc[V] = 0;
	cc[N] = NTEST32(Q_REG);
	CycleCounter+=NatEmuCycles3029;
}

void Sube_X(const DecodedInst* inst)
{ //11A0 6309 Untested
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16 = E_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	CycleCounter+=5;
}

void Cmpe_X(const DecodedInst* inst)
{ //11A1 6309
	postbyte=MemRead8(INDEXED_EA(inst));
	temp8= E_REG-postbyte;
	cc[C] = temp8 > E_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,E_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=5;
}

void Cmpu_X(const DecodedInst* inst)
{ //11A3
	postword=MemRead16(INDEXED_EA(inst));
	temp16= U_REG - postword ;
	cc[C] = temp16 > U_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,U_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles76;
}

void Lde_X(const DecodedInst* inst)
{ //11A6 6309
	E_REG= MemRead8(INDEXED_EA(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Ste_X(const DecodedInst* inst)
{ //11A7 6309
	MemWrite8(E_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Adde_X(const DecodedInst* inst)
{ //11AB 6309 Untested
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16=E_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((E_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] =OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[N] = NTEST8(E_REG);
	cc[Z] = ZTEST(E_REG);
	CycleCounter+=5;
}

void Cmps_X(const DecodedInst* inst)
{  //11AC
	postword=MemRead16(INDEXED_EA(inst));
	temp16= S_REG - postword ;
	cc[C] = temp16 > S_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,S_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles76;
}

void Divd_X(const DecodedInst* inst)
{ //11AD wcreate  6309
	postbyte = MemRead8(INDEXED_EA(inst));

  if (postbyte == 0)
  {
    CycleCounter += 3;
    DivbyZero(nullptr);
    return;
  }

  postword = D_REG;
  stemp16 = (signed short)postword / (signed char)postbyte;

  if ((stemp16 > 255) || (stemp16 < -256)) //Abort
  {
    cc[V] = 1;
    cc[N] = 0;
    cc[Z] = 0;
    cc[C] = 0;
    CycleCounter += 19;
    return;
  }

  A_REG = (unsigned char)((signed short)postword % (signed char)postbyte);
  B_REG = (unsigned char) stemp16;

  if ((stemp16 > 127) || (stemp16 < -128))
  {
    cc[V] = 1;
    cc[N] = 1;
  }
  else
  {
    cc[Z] = ZTEST(B_REG);
    cc[N] = NTEST8(B_REG);
    cc[V] = 0;
  }
  cc[C] = B_REG & 1;
  CycleCounter += 27;
}

void Divq_X(const DecodedInst* inst)
{ //11AE Phase 5 6309 CHECK
	postword = MemRead16(INDEXED_EA(inst));

  if (postword == 0)
  {
    CycleCounter += 4;
    DivbyZero(nullptr);
    return;
  }

  temp32 = Q_REG;
  // 64 bits: $80000000 / -1 does not fit in 32, and x86 hosts trap on it
	const long long quotient = (long long)(signed int)temp32 / (signed short int)postword;

  if ((quotient > 65535) || (quotient < -65536)) //Abort
  {
    cc[V] = 1;
    cc[N] = 0;
    cc[Z] = 0;
    cc[C] = 0;
    CycleCounter += 36 - 21;
    return;
  }

  D_REG = (unsigned short)((signed int)temp32 % (signed short int)postword);
  W_REG = (unsigned short)quotient;
  if ((quotient > 32767) || (quotient < -32768))
  {
    cc[V] = 1;
    cc[N] = 1;
    cc[Z] = 0;
  }
  else
  {
    cc[Z] = ZTEST(W_REG);
    cc[N] = NTEST16(W_REG);
    cc[V] = 0;
  }
  cc[C] = F_REG & 1;
  CycleCounter += 36;
}

void Muld_X(const DecodedInst* inst)
{ //11AF 6309 CHECK
	Q_REG=  (signed short)D_REG * (signed short)MemRead16(INDEXED_EA(inst));
	cc[C] = 0;
	cc[Z] = ZTEST(Q_REG);
	cc[V] = 0;
	cc[N] = NTEST32(Q_REG);
	CycleCounter+=30;
}

void Sube_E(const DecodedInst* inst)
{ //11B0 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp16 = E_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	CycleCounter+=NatEmuCycles65;
}

void Cmpe_E(const DecodedInst* inst)
{ //11B1 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp8= E_REG-postbyte;
	cc[C] = temp8 > E_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,E_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles65;
}

void Cmpu_E(const DecodedInst* inst)
{ //11B3
	postword=MemRead16(EXTENDED_ADDR(inst));
	temp16 = U_REG-postword;
	cc[C] = temp16 > U_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,U_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles86;
}

void Lde_E(const DecodedInst* inst)
{ //11B6 6309
	E_REG= MemRead8(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Ste_E(const DecodedInst* inst)
{ //11B7 6309
	MemWrite8(E_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(E_REG);
	cc[N] = NTEST8(E_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Adde_E(const DecodedInst* inst)
{ //11BB 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp16=E_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((E_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,E_REG);
	E_REG= (unsigned char)temp16;
	cc[N] = NTEST8(E_REG);
	cc[Z] = ZTEST(E_REG);
	CycleCounter+=NatEmuCycles65;
}

void Cmps_E(const DecodedInst* inst)
{ //11BC
	postword=MemRead16(EXTENDED_ADDR(inst));
	temp16 = S_REG-postword;
	cc[C] = temp16 > S_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,S_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles86;
}

void Divd_E(const DecodedInst* inst)
{ //11BD 6309 02292008 Untested
	postbyte = MemRead8(EXTENDED_ADDR(inst));

  if (postbyte == 0)
  {
    CycleCounter += 3;
    DivbyZero(nullptr);
    return;
  }

  postword = D_REG;
  stemp16 = (signed short)postword / (signed char)postbyte;

  if ((stemp16 > 255) || (stemp16 < -256)) //Abort
  {
    cc[V] = 1;
    cc[N] = 0;
    cc[Z] = 0;
    cc[C] = 0;
    CycleCounter += 17;
    return;
  }

  A_REG = (unsigned char)((signed short)postword % (signed char)postbyte);
  B_REG = (unsigned char) stemp16;

  if ((stemp16 > 127) || (stemp16 < -128))
  {
    cc[V] = 1;
    cc[N] = 1;
  }
  else
  {
    cc[Z] = ZTEST(B_REG);
    cc[N] = NTEST8(B_REG);
    cc[V] = 0;
  }
  cc[C] = B_REG & 1;
  CycleCounter += NatEmuCycles2827;
}

void Divq_E(const DecodedInst* inst)
{ //11BE Phase 5 6309 CHECK
	postword = MemRead16(EXTENDED_ADDR(inst));

  if (postword == 0)
  {
    CycleCounter += 4;
    DivbyZero(nullptr);
    return;
  }

  temp32 = Q_REG;
  // 64 bits: $80000000 / -1 does not fit in 32, and x86 hosts trap on it
	const long long quotient = (long long)(signed int)temp32 / (signed short int)postword;

  if ((quotient > 65535) || (quotient < -65536)) //Abort
  {
    cc[V] = 1;
    cc[N] = 0;
    cc[Z] = 0;
    cc[C] = 0;
    CycleCounter += NatEmuCycles3736 - 21;
    return;
  }

  D_REG = (unsigned short)((signed int)temp32 % (signed short int)postword);
  W_REG = (unsigned short)quotient;
  if ((quotient > 32767) || (quotient < -32768))
  {
    cc[V] = 1;
    cc[N] = 1;
    cc[Z] = 0;
  }
  else
  {
    cc[Z] = ZTEST(W_REG);
    cc[N] = NTEST16(W_REG);
    cc[V] = 0;
  }
  cc[C] = F_REG & 1;
  CycleCounter += NatEmuCycles3736;
}

void Muld_E(const DecodedInst* inst)
{ //11BF 6309
	Q_REG=  (signed short)D_REG * (signed short)MemRead16(EXTENDED_ADDR(inst));
	cc[C] = 0;
	cc[Z] = ZTEST(Q_REG);
	cc[V] = 0;
	cc[N] = NTEST32(Q_REG);
	CycleCounter+=NatEmuCycles3130;
}

void Subf_M(const DecodedInst* inst)
{ //11C0 6309 Untested
	postbyte=OPERAND_8(inst);
	temp16 = F_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	CycleCounter+=3;
}

void Cmpf_M(const DecodedInst* inst)
{ //11C1 6309
	postbyte=OPERAND_8(inst);
	temp8= F_REG-postbyte;
	cc[C] = temp8 > F_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,F_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=3;
}

void Ldf_M(const DecodedInst* inst)
{ //11C6 6309
	F_REG= OPERAND_8(inst);
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=3;
}

void Addf_M(const DecodedInst* inst)
{ //11CB 6309 Untested
	postbyte=OPERAND_8(inst);
	temp16=F_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((F_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[N] = NTEST8(F_REG);
	cc[Z] = ZTEST(F_REG);
	CycleCounter+=3;
}

void Subf_D(const DecodedInst* inst)
{ //11D0 6309 Untested
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp16 = F_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpf_D(const DecodedInst* inst)
{ //11D1 6309 Untested
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp8= F_REG-postbyte;
	cc[C] = temp8 > F_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,F_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles54;
}

void Ldf_D(const DecodedInst* inst)
{ //11D6 6309 Untested wcreate
	F_REG= MemRead8(DPAGE_ADDR(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Stf_D(const DecodedInst* inst)
{ //11D7 Phase 5 6309
	MemWrite8(F_REG,DPAGE_ADDR(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Addf_D(const DecodedInst* inst)
{ //11DB 6309 Untested
	postbyte=MemRead8(DPAGE_ADDR(inst));
	temp16=F_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((F_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] =OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[N] = NTEST8(F_REG);
	cc[Z] = ZTEST(F_REG);
	CycleCounter+=NatEmuCycles54;
}

void Subf_X(const DecodedInst* inst)
{ //11E0 6309 Untested
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16 = F_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	CycleCounter+=5;
}

void Cmpf_X(const DecodedInst* inst)
{ //11E1 6309 Untested
	postbyte=MemRead8(INDEXED_EA(inst));
	temp8= F_REG-postbyte;
	cc[C] = temp8 > F_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,F_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=5;
}

void Ldf_X(const DecodedInst* inst)
{ //11E6 6309
	F_REG=MemRead8(INDEXED_EA(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Stf_X(const DecodedInst* inst)
{ //11E7 Phase 5 6309
	MemWrite8(F_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Addf_X(const DecodedInst* inst)
{ //11EB 6309 Untested
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16=F_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((F_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[N] = NTEST8(F_REG);
	cc[Z] = ZTEST(F_REG);
	CycleCounter+=5;
}

void Subf_E(const DecodedInst* inst)
{ //11F0 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp16 = F_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	CycleCounter+=NatEmuCycles65;
}

void Cmpf_E(const DecodedInst* inst)
{ //11F1 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp8= F_REG-postbyte;
	cc[C] = temp8 > F_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,F_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles65;
}

void Ldf_E(const DecodedInst* inst)
{ //11F6 6309
	F_REG= MemRead8(EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Stf_E(const DecodedInst* inst)
{ //11F7 Phase 5 6309
	MemWrite8(F_REG,EXTENDED_ADDR(inst));
	cc[Z] = ZTEST(F_REG);
	cc[N] = NTEST8(F_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Addf_E(const DecodedInst* inst)
{ //11FB 6309 Untested
	postbyte=MemRead8(EXTENDED_ADDR(inst));
	temp16=F_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((F_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,F_REG);
	F_REG= (unsigned char)temp16;
	cc[N] = NTEST8(F_REG);
	cc[Z] = ZTEST(F_REG);
	CycleCounter+=NatEmuCycles65;
}

void Nop_I(const DecodedInst* inst)
{	//12
	CycleCounter+=NatEmuCycles21;
}

void Sync_I(const DecodedInst* inst)
{ //13
	// SYNC waits for a line to be asserted, not to change: with one
	// already asserted, masked or not, it goes straight on.
	if (InterruptLineOR)
	{
		CycleCounter+=4;
		return;
	}
	CycleCounter=gCycleFor;
	SyncWaiting=1;
	RecomputeChainBreak();
}

void Sexw_I(const DecodedInst* inst)
{ //14 6309 CHECK
	if (W_REG & 32768)
		D_REG=0xFFFF;
	else
		D_REG=0;
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=4;
}

void Lbra_R(const DecodedInst* inst)
{ //16
	*spostword = (signed short)OPERAND_16(inst);
	PC_REG += *spostword;
	CycleCounter+=NatEmuCycles54;
}

void Lbsr_R(const DecodedInst* inst)
{ //17
	const unsigned short sPC_REG = PC_REG - 1;
	*spostword = (signed short)OPERAND_16(inst);
	const unsigned short nPC_REG = PC_REG;
	S_REG--;
	MemWrite8(pc.B.lsb,S_REG--);
	MemWrite8(pc.B.msb,S_REG);
	PC_REG += *spostword;
	CycleCounter+=NatEmuCycles97;
	IDEBUG(Call(PC_REG, sPC_REG, nPC_REG));
}

void Daa_I(const DecodedInst* inst)
{ //19
	static unsigned char msn, lsn;

	msn=(A_REG & 0xF0) ;
	lsn=(A_REG & 0xF);
	temp8=0;
	if ( cc[H] ||  (lsn >9) )
		temp8 |= 0x06;

	if ( (msn>0x80) && (lsn>9)) 
		temp8|=0x60;
	
	if ( (msn>0x90) || cc[C] )
		temp8|=0x60;

	temp16= A_REG+temp8;
	cc[C]|= ((temp16 & 0x100)>>8);
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Orcc_M(const DecodedInst* inst)
{ //1A
	postbyte=OPERAND_8(inst);
	temp8=getcc();
	temp8 = (temp8 | postbyte);
	setcc(temp8);
	CycleCounter+=NatEmuCycles32;
}

void Andcc_M(const DecodedInst* inst)
{ //1C
	postbyte=OPERAND_8(inst);
	temp8=getcc();
	temp8 = (temp8 & postbyte);
	setcc(temp8);
	CycleCounter+=3;
}

void Sex_I(const DecodedInst* inst)
{ //1D
	A_REG= 0-(B_REG>>7);
	cc[Z] = ZTEST(D_REG);
	cc[N] = D_REG >> 15;
	CycleCounter+=NatEmuCycles21;
}

void Exg_M(const DecodedInst* inst)
{ //1E
	postbyte = OPERAND_8(inst);
	Source = postbyte >> 4;
	Dest = postbyte & 15;

	ccbits = getcc();
	if ((Source & 0x08) == (Dest & 0x08)) //Verify like size registers
	{
		if (Dest & 0x08) //8 bit EXG
		{
			Source &= 0x07;
			Dest &= 0x07;
			temp8 = (*ureg8[Source]);
			*ureg8[Source] = (*ureg8[Dest]);
			*ureg8[Dest] = temp8;
			O_REG = 0;
		}
		else // 16 bit EXG
		{
			Source &= 0x07;
			Dest &= 0x07;
			temp16 = (*xfreg16[Source]);
			(*xfreg16[Source]) = (*xfreg16[Dest]);
			(*xfreg16[Dest]) = temp16;
		}
	}
	else
	{
		if (Dest & 0x08) // Swap 16 to 8 bit exchange to be 8 to 16 bit exchange (for convenience)
		{
			temp8 = Dest; Dest = Source; Source = temp8;
		}

		Source &= 0x07;
		Dest &= 0x07;

		switch (Source)
		{
		case 0x04: // Z
		case 0x05: // Z
			(*xfreg16[Dest]) = 0; // Source is Zero reg. Just zero the Destination.
			break;
		case 0x00: // A
		case 0x03: // DP
		case 0x06: // E
			temp8 = *ureg8[Source];
			temp16 = (temp8 << 8) | temp8;
			(*ureg8[Source]) = (*xfreg16[Dest]) >> 8; // A, DP, E get high byte of 16 bit Dest
			(*xfreg16[Dest]) = temp16; // Place 8 bit source in both halves of 16 bit Dest
			break;
		case 0x01: // B
		case 0x02: // CC
		case 0x07: // F
			temp8 = *ureg8[Source];
			temp16 = (temp8 << 8) | temp8;
			(*ureg8[Source]) = (*xfreg16[Dest]) & 0xFF; // B, CC, F get low byte of 16 bit Dest
			(*xfreg16[Dest]) = temp16; // Place 8 bit source in both halves of 16 bit Dest
			break;
		}
	}
	setcc(ccbits);
	CycleCounter += NatEmuCycles85;
}

void Tfr_M(const DecodedInst* inst)
{ //1F
	postbyte=OPERAND_8(inst);
	Source= postbyte>>4;
	Dest=postbyte & 15;

	if (Dest < 8)
	{
		if (Source < 8)
			*xfreg16[Dest] = *xfreg16[Source];
		else
			*xfreg16[Dest] = (*ureg8[Source & 7] << 8) | *ureg8[Source & 7];
	}
	else
	{
		ccbits = getcc();
		Dest &= 7;

		if (Source < 8)
			switch (Dest)
			{
			case 0:  // A
			case 3: // DP
			case 6: // E
				*ureg8[Dest] = *xfreg16[Source] >> 8;
				break;
			case 1:  // B
			case 2: // CC
			case 7: // F
				*ureg8[Dest] = *xfreg16[Source] & 0xFF;
				break;
			}
		else
			*ureg8[Dest] = *ureg8[Source & 7];

		O_REG = 0;
		setcc(ccbits);
	}
	
	CycleCounter+=NatEmuCycles64;
}

void Bra_R(const DecodedInst* inst)
{ //20
	*spostbyte = (signed char)OPERAND_8(inst);
	PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Brn_R(const DecodedInst* inst)
{ //21
	(void)OPERAND_8(inst);
	CycleCounter+=3;
}

void Bhi_R(const DecodedInst* inst)
{ //22
	*spostbyte = (signed char)OPERAND_8(inst);
	if  (!(cc[C] | cc[Z]))
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bls_R(const DecodedInst* inst)
{ //23
	*spostbyte = (signed char)OPERAND_8(inst);
	if (cc[C] | cc[Z])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bhs_R(const DecodedInst* inst)
{ //24
	*spostbyte = (signed char)OPERAND_8(inst);
	if (!cc[C])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Blo_R(const DecodedInst* inst)
{ //25
	*spostbyte = (signed char)OPERAND_8(inst);
	if (cc[C])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bne_R(const DecodedInst* inst)
{ //26
	*spostbyte = (signed char)OPERAND_8(inst);
	if (!cc[Z])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Beq_R(const DecodedInst* inst)
{ //27
	*spostbyte = (signed char)OPERAND_8(inst);
	if (cc[Z])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bvc_R(const DecodedInst* inst)
{ //28
	*spostbyte = (signed char)OPERAND_8(inst);
	if (!cc[V])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bvs_R(const DecodedInst* inst)
{ //29
	*spostbyte = (signed char)OPERAND_8(inst);
	if ( cc[V])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bpl_R(const DecodedInst* inst)
{ //2A
	*spostbyte = (signed char)OPERAND_8(inst);
	if (!cc[N])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bmi_R(const DecodedInst* inst)
{ //2B
	*spostbyte = (signed char)OPERAND_8(inst);
	if ( cc[N])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bge_R(const DecodedInst* inst)
{ //2C
	*spostbyte = (signed char)OPERAND_8(inst);
	if (! (cc[N] ^ cc[V]))
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Blt_R(const DecodedInst* inst)
{ //2D
	*spostbyte = (signed char)OPERAND_8(inst);
	if ( cc[V] ^ cc[N])
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Bgt_R(const DecodedInst* inst)
{ //2E
	*spostbyte = (signed char)OPERAND_8(inst);
	if ( !( cc[Z] | (cc[N]^cc[V] ) ))
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Ble_R(const DecodedInst* inst)
{ //2F
	*spostbyte = (signed char)OPERAND_8(inst);
	if ( cc[Z] | (cc[N]^cc[V]) )
		PC_REG += *spostbyte;
	CycleCounter+=3;
}

void Leax_X(const DecodedInst* inst)
{ //30
	X_REG=INDEXED_EA(inst);
	cc[Z] = ZTEST(X_REG);
	CycleCounter+=4;
}

void Leay_X(const DecodedInst* inst)
{ //31
	Y_REG=INDEXED_EA(inst);
	cc[Z] = ZTEST(Y_REG);
	CycleCounter+=4;
}

void Leas_X(const DecodedInst* inst)
{ //32
	S_REG=INDEXED_EA(inst);
	CycleCounter+=4;
}

void Leau_X(const DecodedInst* inst)
{ //33
	U_REG=INDEXED_EA(inst);
	CycleCounter+=4;
}

void Pshs_M(const DecodedInst* inst)
{ //34
	postbyte=OPERAND_8(inst);
	if (postbyte & 0x80)
	{
		MemWrite8( pc.B.lsb,--S_REG);
		MemWrite8( pc.B.msb,--S_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x40)
	{
		MemWrite8( u.B.lsb,--S_REG);
		MemWrite8( u.B.msb,--S_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x20)
	{
		MemWrite8( y.B.lsb,--S_REG);
		MemWrite8( y.B.msb,--S_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x10)
	{
		MemWrite8( x.B.lsb,--S_REG);
		MemWrite8( x.B.msb,--S_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x08)
	{
		MemWrite8( dp.B.msb,--S_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x04)
	{
		MemWrite8(B_REG,--S_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x02)
	{
		MemWrite8(A_REG,--S_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x01)
	{
		MemWrite8(getcc(),--S_REG);
		CycleCounter+=1;
	}

	CycleCounter+=NatEmuCycles54;
}

void Puls_M(const DecodedInst* inst)
{ //35
	postbyte=OPERAND_8(inst);
	if (postbyte & 0x01)
	{
		setcc(MemRead8(S_REG++));
		CycleCounter+=1;
	}
	if (postbyte & 0x02)
	{
		A_REG=MemRead8(S_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x04)
	{
		B_REG=MemRead8(S_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x08)
	{
		dp.B.msb=MemRead8(S_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x10)
	{
		x.B.msb=MemRead8( S_REG++);
		x.B.lsb=MemRead8( S_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x20)
	{
		y.B.msb=MemRead8( S_REG++);
		y.B.lsb=MemRead8( S_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x40)
	{
		u.B.msb=MemRead8( S_REG++);
		u.B.lsb=MemRead8( S_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x80)
	{
		const unsigned short oPC_REG = PC_REG;
		pc.B.msb=MemRead8( S_REG++);
		pc.B.lsb=MemRead8( S_REG++);
		CycleCounter+=2;
		IDEBUG(Return(PC_REG, oPC_REG));
	}
	CycleCounter+=NatEmuCycles54;
}

void Pshu_M(const DecodedInst* inst)
{ //36
	postbyte=OPERAND_8(inst);
	if (postbyte & 0x80)
	{
		MemWrite8( pc.B.lsb,--U_REG);
		MemWrite8( pc.B.msb,--U_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x40)
	{
		MemWrite8( s.B.lsb,--U_REG);
		MemWrite8( s.B.msb,--U_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x20)
	{
		MemWrite8( y.B.lsb,--U_REG);
		MemWrite8( y.B.msb,--U_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x10)
	{
		MemWrite8( x.B.lsb,--U_REG);
		MemWrite8( x.B.msb,--U_REG);
		CycleCounter+=2;
	}
	if (postbyte & 0x08)
	{
		MemWrite8( dp.B.msb,--U_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x04)
	{
		MemWrite8(B_REG,--U_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x02)
	{
		MemWrite8(A_REG,--U_REG);
		CycleCounter+=1;
	}
	if (postbyte & 0x01)
	{
		MemWrite8(getcc(),--U_REG);
		CycleCounter+=1;
	}
	CycleCounter+=NatEmuCycles54;
}

void Pulu_M(const DecodedInst* inst)
{ //37
	postbyte=OPERAND_8(inst);
	if (postbyte & 0x01)
	{
		setcc(MemRead8(U_REG++));
		CycleCounter+=1;
	}
	if (postbyte & 0x02)
	{
		A_REG=MemRead8(U_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x04)
	{
		B_REG=MemRead8(U_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x08)
	{
		dp.B.msb=MemRead8(U_REG++);
		CycleCounter+=1;
	}
	if (postbyte & 0x10)
	{
		x.B.msb=MemRead8( U_REG++);
		x.B.lsb=MemRead8( U_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x20)
	{
		y.B.msb=MemRead8( U_REG++);
		y.B.lsb=MemRead8( U_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x40)
	{
		s.B.msb=MemRead8( U_REG++);
		s.B.lsb=MemRead8( U_REG++);
		CycleCounter+=2;
	}
	if (postbyte & 0x80)
	{
		pc.B.msb=MemRead8( U_REG++);
		pc.B.lsb=MemRead8( U_REG++);
		CycleCounter+=2;
	}
	CycleCounter+=NatEmuCycles54;
}

void Rts_I(const DecodedInst* inst)
{ //39
	const unsigned short oPC_REG = PC_REG;
	pc.B.msb=MemRead8(S_REG++);
	pc.B.lsb=MemRead8(S_REG++);
	CycleCounter += NatEmuCycles54;
	IDEBUG(Return(PC_REG, oPC_REG));
}

void Abx_I(const DecodedInst* inst)
{ //3A
	X_REG=X_REG+B_REG;
	CycleCounter+=NatEmuCycles31;
}

void Rti_I(const DecodedInst* inst)
{ //3B
	setcc(MemRead8(S_REG++));
	CycleCounter+=6;
	if (cc[E])
	{
		A_REG=MemRead8(S_REG++);
		B_REG=MemRead8(S_REG++);
		if (md[NATIVE6309])
		{
			(E_REG)=MemRead8(S_REG++);
			(F_REG)=MemRead8(S_REG++);
			CycleCounter+=2;
		}
		dp.B.msb=MemRead8(S_REG++);
		x.B.msb=MemRead8(S_REG++);
		x.B.lsb=MemRead8(S_REG++);
		y.B.msb=MemRead8(S_REG++);
		y.B.lsb=MemRead8(S_REG++);
		u.B.msb=MemRead8(S_REG++);
		u.B.lsb=MemRead8(S_REG++);
		CycleCounter+=9;
	}
	const unsigned short oPC_REG = PC_REG;
	pc.B.msb=MemRead8(S_REG++);
	pc.B.lsb=MemRead8(S_REG++);
	IDEBUG(Return(PC_REG, oPC_REG));
}

// Stack the whole machine state with E set, as IRQ, NMI and CWAI do.
static void PushEntireState()
{
	cc[E] = 1;
	MemWrite8(pc.B.lsb, --S_REG);
	MemWrite8(pc.B.msb, --S_REG);
	MemWrite8(u.B.lsb, --S_REG);
	MemWrite8(u.B.msb, --S_REG);
	MemWrite8(y.B.lsb, --S_REG);
	MemWrite8(y.B.msb, --S_REG);
	MemWrite8(x.B.lsb, --S_REG);
	MemWrite8(x.B.msb, --S_REG);
	MemWrite8(dp.B.msb, --S_REG);
	if (md[NATIVE6309])
	{
		MemWrite8((F_REG), --S_REG);
		MemWrite8((E_REG), --S_REG);
	}
	MemWrite8(B_REG, --S_REG);
	MemWrite8(A_REG, --S_REG);
	MemWrite8(getcc(), --S_REG);
}

void Cwai_I(const DecodedInst* inst)
{ //3C
	postbyte=OPERAND_8(inst);
	ccbits=getcc();
	ccbits = ccbits & postbyte;
	setcc(ccbits);
	// The state is stacked now, before the wait, so the interrupt that
	// ends it (FIRQ included) only has to vector.
	PushEntireState();
	CwaiWaiting=1;
	// Nothing to wait for, the dispatch loop delivers it.
	if (InterruptDeliverable())
	{
		CycleCounter+=md[NATIVE6309] ? 19 : 17;	// 15 to stack, 2 to wake
		RecomputeChainBreak();
		return;
	}
	CycleCounter=gCycleFor;
	SyncWaiting=1;
	RecomputeChainBreak();
}

void Mul_I(const DecodedInst* inst)
{ //3D
	D_REG = A_REG * B_REG;
	cc[C] = B_REG >0x7F;
	cc[Z] = ZTEST(D_REG);
	CycleCounter+=NatEmuCycles1110;
}

void Reset(const DecodedInst* inst) // 3E
{	//Undocumented
	HD6309Reset();
}

void Swi1_I(const DecodedInst* inst)
{ //3F
	cc[E]=1;
	MemWrite8( pc.B.lsb,--S_REG);
	MemWrite8( pc.B.msb,--S_REG);
	MemWrite8( u.B.lsb,--S_REG);
	MemWrite8( u.B.msb,--S_REG);
	MemWrite8( y.B.lsb,--S_REG);
	MemWrite8( y.B.msb,--S_REG);
	MemWrite8( x.B.lsb,--S_REG);
	MemWrite8( x.B.msb,--S_REG);
	MemWrite8( dp.B.msb,--S_REG);
	if (md[NATIVE6309])
	{
		MemWrite8((F_REG),--S_REG);
		MemWrite8((E_REG),--S_REG);
		CycleCounter+=2;
	}
	MemWrite8(B_REG,--S_REG);
	MemWrite8(A_REG,--S_REG);
	MemWrite8(getcc(),--S_REG);
	PC_REG=MemRead16(VSWI);
	CycleCounter+=19;
	cc[I]=1;
	cc[F]=1;
	RecomputeChainBreak();
}

void Nega_I(const DecodedInst* inst)
{ //40
	temp8= 0-A_REG;
	cc[C] = temp8>0;
	cc[V] = A_REG==0x80; //cc[C] ^ ((A_REG^temp8)>>7);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	A_REG= temp8;
	CycleCounter+=NatEmuCycles21;
}

void Coma_I(const DecodedInst* inst)
{ //43
	A_REG= 0xFF- A_REG;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Lsra_I(const DecodedInst* inst)
{ //44
	cc[C] = A_REG & 1;
	A_REG= A_REG>>1;
	cc[Z] = ZTEST(A_REG);
	cc[N] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Rora_I(const DecodedInst* inst)
{ //46
	postbyte=cc[C]<<7;
	cc[C] = A_REG & 1;
	A_REG= (A_REG>>1) | postbyte;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Asra_I(const DecodedInst* inst)
{ //47
	cc[C] = A_REG & 1;
	A_REG= (A_REG & 0x80) | (A_REG >> 1);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Asla_I(const DecodedInst* inst)
{ //48
	cc[C] = A_REG > 0x7F;
	cc[V] =  cc[C] ^((A_REG & 0x40)>>6);
	A_REG= A_REG<<1;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Rola_I(const DecodedInst* inst)
{ //49
	postbyte=cc[C];
	cc[C] = A_REG > 0x7F;
	cc[V] = cc[C] ^ ((A_REG & 0x40)>>6);
	A_REG= (A_REG<<1) | postbyte;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Deca_I(const DecodedInst* inst)
{ //4A
	A_REG--;
	cc[Z] = ZTEST(A_REG);
	cc[V] = A_REG==0x7F;
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Inca_I(const DecodedInst* inst)
{ //4C
	A_REG++;
	cc[Z] = ZTEST(A_REG);
	cc[V] = A_REG==0x80;
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles21;
}

void Tsta_I(const DecodedInst* inst)
{ //4D
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Clra_I(const DecodedInst* inst)
{ //4F
	A_REG= 0;
	cc[C] =0;
	cc[V] = 0;
	cc[N] =0;
	cc[Z] =1;
	CycleCounter+=NatEmuCycles21;
}

void Negb_I(const DecodedInst* inst)
{ //50
	temp8= 0-B_REG;
	cc[C] = temp8>0;
	cc[V] = B_REG == 0x80;	
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	B_REG= temp8;
	CycleCounter+=NatEmuCycles21;
}

void Comb_I(const DecodedInst* inst)
{ //53
	B_REG= 0xFF- B_REG;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[C] = 1;
	cc[V] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Lsrb_I(const DecodedInst* inst)
{ //54
	cc[C] = B_REG & 1;
	B_REG= B_REG>>1;
	cc[Z] = ZTEST(B_REG);
	cc[N] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Rorb_I(const DecodedInst* inst)
{ //56
	postbyte=cc[C]<<7;
	cc[C] = B_REG & 1;
	B_REG= (B_REG>>1) | postbyte;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Asrb_I(const DecodedInst* inst)
{ //57
	cc[C] = B_REG & 1;
	B_REG= (B_REG & 0x80) | (B_REG >> 1);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Aslb_I(const DecodedInst* inst)
{ //58
	cc[C] = B_REG > 0x7F;
	cc[V] =  cc[C] ^((B_REG & 0x40)>>6);
	B_REG= B_REG<<1;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Rolb_I(const DecodedInst* inst)
{ //59
	postbyte=cc[C];
	cc[C] = B_REG > 0x7F;
	cc[V] = cc[C] ^ ((B_REG & 0x40)>>6);
	B_REG= (B_REG<<1) | postbyte;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Decb_I(const DecodedInst* inst)
{ //5A
	B_REG--;
	cc[Z] = ZTEST(B_REG);
	cc[V] = B_REG==0x7F;
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Incb_I(const DecodedInst* inst)
{ //5C
	B_REG++;
	cc[Z] = ZTEST(B_REG);
	cc[V] = B_REG==0x80; 
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles21;
}

void Tstb_I(const DecodedInst* inst)
{ //5D
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles21;
}

void Clrb_I(const DecodedInst* inst)
{ //5F
	B_REG=0;
	cc[C] =0;
	cc[N] =0;
	cc[V] = 0;
	cc[Z] =1;
	CycleCounter+=NatEmuCycles21;
}

void Neg_X(const DecodedInst* inst)
{ //60
	temp16=INDEXED_EA(inst);	
	postbyte=MemRead8(temp16);
	temp8= 0-postbyte;
	cc[C] = temp8>0;
	cc[V] = postbyte == 0x80;
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Oim_X(const DecodedInst* inst)
{ //61 6309 DONE
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = INDEXED_EA(inst);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = CalculateEA(MemFetch8(PC_REG++)); // OIM: can't use INDEXED_EA (extra imm byte)
	}
	postbyte |= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter += 7;
}

void Aim_X(const DecodedInst* inst)
{ //62 6309
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = INDEXED_EA(inst);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = CalculateEA(MemFetch8(PC_REG++)); // AIM: can't use INDEXED_EA (extra imm byte)
	}
	postbyte &= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter += 7;
}

void Com_X(const DecodedInst* inst)
{ //63
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	temp8= 0xFF-temp8;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = 0;
	cc[C] = 1;
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Lsr_X(const DecodedInst* inst)
{ //64
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8= temp8 >>1;
	cc[Z] = ZTEST(temp8);
	cc[N] = 0;
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Eim_X(const DecodedInst* inst)
{ //65 6309 Untested TESTED NITRO
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = INDEXED_EA(inst);
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp16 = CalculateEA(MemFetch8(PC_REG++)); // EIM: can't use INDEXED_EA (extra imm byte)
	}
	postbyte ^= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Ror_X(const DecodedInst* inst)
{ //66
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	postbyte=cc[C]<<7;
	cc[C] = (temp8 & 1);
	temp8= (temp8>>1) | postbyte;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Asr_X(const DecodedInst* inst)
{ //67
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8= (temp8 & 0x80) | (temp8 >>1);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Asl_X(const DecodedInst* inst)
{ //68 
	temp16=INDEXED_EA(inst);
	temp8= MemRead8(temp16);
	cc[C] = temp8 > 0x7F;
	cc[V] = cc[C] ^ ((temp8 & 0x40)>>6);
	temp8= temp8<<1;
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);	
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Rol_X(const DecodedInst* inst)
{ //69
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	postbyte=cc[C];
	cc[C] = temp8 > 0x7F;
	cc[V] = ( cc[C] ^ ((temp8 & 0x40)>>6));
	temp8= ((temp8<<1) | postbyte);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Dec_X(const DecodedInst* inst)
{ //6A
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	temp8--;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = (temp8==0x7F);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Tim_X(const DecodedInst* inst)
{ //6B 6309
	if (inst)
	{
		postbyte = inst->aux;
		temp8 = MemRead8(INDEXED_EA(inst));
	}
	else
	{
		postbyte = OPERAND_8(inst);
		temp8 = MemRead8(CalculateEA(MemFetch8(PC_REG++))); // TIM: can't use INDEXED_EA (extra imm byte)
	}
	postbyte&=temp8;
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Inc_X(const DecodedInst* inst)
{ //6C
	temp16=INDEXED_EA(inst);
	temp8=MemRead8(temp16);
	temp8++;
	cc[V] = (temp8 == 0x80);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=6;
}

void Tst_X(const DecodedInst* inst)
{ //6D
	temp8=MemRead8(INDEXED_EA(inst));
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Jmp_X(const DecodedInst* inst)
{ //6E
	PC_REG=INDEXED_EA(inst);
	CycleCounter+=3;
}

void Clr_X(const DecodedInst* inst)
{ //6F
	MemWrite8(0,INDEXED_EA(inst));
	cc[C] = 0;
	cc[N] = 0;
	cc[V] = 0;
	cc[Z] = 1; 
	CycleCounter+=6;
}

void Neg_E(const DecodedInst* inst)
{ //70
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp8=0-postbyte;
	cc[C] = temp8>0;
	cc[V] = postbyte == 0x80;
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Oim_E(const DecodedInst* inst)
{ //71 6309 Phase 2
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = EXTENDED_ADDR(inst);
	}
	else
	{
		postbyte = MemFetch8(PC_REG++);
		temp16 = IMMADDRESS(PC_REG);
		PC_REG += 2;
	}
	postbyte|= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Aim_E(const DecodedInst* inst)
{ //72 6309 Untested CHECK NITRO
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = EXTENDED_ADDR(inst);
	}
	else
	{
		postbyte = MemFetch8(PC_REG++);
		temp16 = IMMADDRESS(PC_REG);
		PC_REG += 2;
	}
	postbyte&= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Com_E(const DecodedInst* inst)
{ //73
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	temp8=0xFF-temp8;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[C] = 1;
	cc[V] = 0;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Lsr_E(const DecodedInst* inst)
{  //74
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8= temp8>>1;
	cc[Z] = ZTEST(temp8);
	cc[N] = 0;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Eim_E(const DecodedInst* inst)
{ //75 6309 Untested CHECK NITRO
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = EXTENDED_ADDR(inst);
	}
	else
	{
		postbyte = MemFetch8(PC_REG++);
		temp16 = IMMADDRESS(PC_REG);
		PC_REG += 2;
	}
	postbyte^= MemRead8(temp16);
	MemWrite8(postbyte,temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Ror_E(const DecodedInst* inst)
{ //76
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	postbyte=cc[C]<<7;
	cc[C] = temp8 & 1;
	temp8= (temp8>>1) | postbyte;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Asr_E(const DecodedInst* inst)
{ //77
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	cc[C] = temp8 & 1;
	temp8= (temp8 & 0x80) | (temp8 >>1);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Asl_E(const DecodedInst* inst)
{ //78 6309
	temp16=OPERAND_16(inst);
	temp8= MemRead8(temp16);
	cc[C] = temp8 > 0x7F;
	cc[V] = cc[C] ^ ((temp8 & 0x40)>>6);
	temp8= temp8<<1;
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Rol_E(const DecodedInst* inst)
{ //79
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	postbyte=cc[C];
	cc[C] = temp8 > 0x7F;
	cc[V] = cc[C] ^  ((temp8 & 0x40)>>6);
	temp8 = ((temp8<<1) | postbyte);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Dec_E(const DecodedInst* inst)
{ //7A
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	temp8--;
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = temp8==0x7F;
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Tim_E(const DecodedInst* inst)
{ //7B 6309 NITRO 
	if (inst)
	{
		postbyte = inst->aux;
		temp16 = EXTENDED_ADDR(inst);
	}
	else
	{
		postbyte = MemFetch8(PC_REG++);
		temp16 = IMMADDRESS(PC_REG);
		PC_REG += 2;
	}
	postbyte&=MemRead8(temp16);
	cc[N] = NTEST8(postbyte);
	cc[Z] = ZTEST(postbyte);
	cc[V] = 0;
	CycleCounter+=7;
}

void Inc_E(const DecodedInst* inst)
{ //7C
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	temp8++;
	cc[Z] = ZTEST(temp8);
	cc[V] = temp8==0x80;
	cc[N] = NTEST8(temp8);
	MemWrite8(temp8,temp16);
	CycleCounter+=NatEmuCycles76;
}

void Tst_E(const DecodedInst* inst)
{ //7D
	temp16=OPERAND_16(inst);
	temp8=MemRead8(temp16);
	cc[Z] = ZTEST(temp8);
	cc[N] = NTEST8(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles75;
}

void Jmp_E(const DecodedInst* inst)
{ //7E
	PC_REG=OPERAND_16(inst);
	CycleCounter+=NatEmuCycles43;
}

void Clr_E(const DecodedInst* inst)
{ //7F
	temp16=OPERAND_16(inst);
	MemWrite8(0,temp16);
	cc[C] = 0;
	cc[N] = 0;
	cc[V] = 0;
	cc[Z] = 1;
	CycleCounter+=NatEmuCycles76;
}

void Suba_M(const DecodedInst* inst)
{ //80
	postbyte=OPERAND_8(inst);
	temp16 = A_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=2;
}

void Cmpa_M(const DecodedInst* inst)
{ //81
	postbyte=OPERAND_8(inst);
	temp8= A_REG-postbyte;
	cc[C] = temp8 > A_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,A_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=2;
}

void Sbca_M(const DecodedInst* inst)
{  //82
	postbyte=OPERAND_8(inst);
	temp16=A_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=2;
}

void Subd_M(const DecodedInst* inst)
{ //83
	temp16=OPERAND_16(inst);
	temp32=D_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG = temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles43;
}

void Anda_M(const DecodedInst* inst)
{ //84
	A_REG = A_REG & OPERAND_8(inst);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Bita_M(const DecodedInst* inst)
{ //85
	temp8 = A_REG & OPERAND_8(inst);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=2;
}

void Lda_M(const DecodedInst* inst)
{ //86
	A_REG = OPERAND_8(inst);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Eora_M(const DecodedInst* inst)
{ //88
	A_REG = A_REG ^ OPERAND_8(inst);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Adca_M(const DecodedInst* inst)
{ //89
	postbyte=OPERAND_8(inst);
	temp16= A_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	cc[H] = ((A_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=2;
}

void Ora_M(const DecodedInst* inst)
{ //8A
	A_REG = A_REG | OPERAND_8(inst);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Adda_M(const DecodedInst* inst)
{ //8B
	postbyte=OPERAND_8(inst);
	temp16=A_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((A_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=2;
}

void Cmpx_M(const DecodedInst* inst)
{ //8C
	postword=OPERAND_16(inst);
	temp16 = X_REG-postword;
	cc[C] = temp16 > X_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,X_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles43;
}

void Bsr_R(const DecodedInst* inst)
{ //8D
	const unsigned short sPC_REG = PC_REG - 1;
	*spostbyte = (signed char)OPERAND_8(inst);
	const unsigned short nPC_REG = PC_REG;
	S_REG--;
	MemWrite8(pc.B.lsb,S_REG--);
	MemWrite8(pc.B.msb,S_REG);
	PC_REG += *spostbyte;
	CycleCounter+=NatEmuCycles76;
	IDEBUG(Call(PC_REG, sPC_REG, nPC_REG));
}

void Ldx_M(const DecodedInst* inst)
{ //8E
	X_REG = OPERAND_16(inst);
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=3;
}

void Suba_D(const DecodedInst* inst)
{ //90
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16 = A_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles43;
}

void Cmpa_D(const DecodedInst* inst)
{ //91
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp8 = A_REG-postbyte;
	cc[C] = temp8 > A_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,A_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles43;
}

void Scba_D(const DecodedInst* inst)
{ //92
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16=A_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles43;
}

void Subd_D(const DecodedInst* inst)
{ //93
	temp16 = DPAGE_ADDR(inst);
	temp16= MemRead16(temp16);
	temp32= D_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG = temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles64;
}

void Anda_D(const DecodedInst* inst)
{ //94
	temp16 = DPAGE_ADDR(inst);
	A_REG = A_REG & MemRead8(temp16);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Bita_D(const DecodedInst* inst)
{ //95
	temp16 = DPAGE_ADDR(inst);
	temp8 = A_REG & MemRead8(temp16);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Lda_D(const DecodedInst* inst)
{ //96
	temp16 = DPAGE_ADDR(inst);
	A_REG = MemRead8(temp16);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Sta_D(const DecodedInst* inst)
{ //97
	temp16 = DPAGE_ADDR(inst);
	MemWrite8(A_REG,temp16);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Eora_D(const DecodedInst* inst)
{ //98
	temp16 = DPAGE_ADDR(inst);
	A_REG= A_REG ^ MemRead8(temp16);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Adca_D(const DecodedInst* inst)
{ //99
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16= A_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	cc[H] = ((A_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles43;
}

void Ora_D(const DecodedInst* inst)
{ //9A
	temp16 = DPAGE_ADDR(inst);
	A_REG = A_REG | MemRead8(temp16);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Adda_D(const DecodedInst* inst)
{ //9B
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16=A_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((A_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles43;
}

void Cmpx_D(const DecodedInst* inst)
{ //9C
	temp16 = DPAGE_ADDR(inst);
	postword=MemRead16(temp16);
	temp16= X_REG - postword ;
	cc[C] = temp16 > X_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,X_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles64;
}

void Jsr_D(const DecodedInst* inst)
{ //9D
	const unsigned short sPC_REG = PC_REG - 1;
	temp16 = DPAGE_ADDR(inst);
	const unsigned short nPC_REG = PC_REG;
	S_REG--;
	MemWrite8(pc.B.lsb,S_REG--);
	MemWrite8(pc.B.msb,S_REG);
	PC_REG=temp16;
	CycleCounter+=NatEmuCycles76;
	IDEBUG(Call(PC_REG, sPC_REG, nPC_REG));
}

void Ldx_D(const DecodedInst* inst)
{ //9E
	temp16 = DPAGE_ADDR(inst);
	X_REG=MemRead16(temp16);
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Stx_D(const DecodedInst* inst)
{ //9F
	temp16 = DPAGE_ADDR(inst);
	MemWrite16(X_REG,temp16);
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Suba_X(const DecodedInst* inst)
{ //A0
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16 = A_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=4;
}	

void Cmpa_X(const DecodedInst* inst)
{ //A1
	postbyte=MemRead8(INDEXED_EA(inst));
	temp8= A_REG-postbyte;
	cc[C] = temp8 > A_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,A_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=4;
}

void Sbca_X(const DecodedInst* inst)
{ //A2
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16=A_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=4;
}

void Subd_X(const DecodedInst* inst)
{ //A3
	temp16= MemRead16(INDEXED_EA(inst));
	temp32= D_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG = temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles65;
}

void Anda_X(const DecodedInst* inst)
{ //A4
	A_REG = A_REG & MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Bita_X(const DecodedInst* inst)
{  //A5
	temp8 = A_REG & MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=4;
}

void Lda_X(const DecodedInst* inst)
{ //A6
	A_REG = MemRead8(INDEXED_EA(inst));
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Sta_X(const DecodedInst* inst)
{ //A7
	MemWrite8(A_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Eora_X(const DecodedInst* inst)
{ //A8
	A_REG= A_REG ^ MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Adca_X(const DecodedInst* inst)
{ //A9	
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16= A_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	cc[H] = ((A_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=4;
}

void Ora_X(const DecodedInst* inst)
{ //AA
	A_REG= A_REG | MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Adda_X(const DecodedInst* inst)
{ //AB
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16= A_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((A_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=4;
}

void Cmpx_X(const DecodedInst* inst)
{ //AC
	postword=MemRead16(INDEXED_EA(inst));
	temp16= X_REG - postword ;
	cc[C] = temp16 > X_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,X_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles65;
}

void Jsr_X(const DecodedInst* inst)
{ //AD
	const unsigned short sPC_REG = PC_REG - 1;
	temp16=INDEXED_EA(inst);
	const unsigned short nPC_REG = PC_REG;
	S_REG--;
	MemWrite8(pc.B.lsb,S_REG--);
	MemWrite8(pc.B.msb,S_REG);
	PC_REG=temp16;
	CycleCounter+=NatEmuCycles76;
	IDEBUG(Call(PC_REG, sPC_REG, nPC_REG));
}

void Ldx_X(const DecodedInst* inst)
{ //AE
	X_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Stx_X(const DecodedInst* inst)
{ //AF
	MemWrite16(X_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Suba_E(const DecodedInst* inst)
{ //B0
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16 = A_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpa_E(const DecodedInst* inst)
{ //B1
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp8= A_REG-postbyte;
	cc[C] = temp8 > A_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,A_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles54;
}

void Sbca_E(const DecodedInst* inst)
{ //B2
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16=A_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles54;
}

void Subd_E(const DecodedInst* inst)
{ //B3
	temp16=OPERAND_16(inst);
	temp16=MemRead16(temp16);
	temp32=D_REG-temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG= temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles75;
}

void Anda_E(const DecodedInst* inst)
{ //B4
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	A_REG = A_REG & postbyte;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Bita_E(const DecodedInst* inst)
{ //B5
	temp16=OPERAND_16(inst);
	temp8 = A_REG & MemRead8(temp16);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Lda_E(const DecodedInst* inst)
{ //B6
	temp16=OPERAND_16(inst);
	A_REG= MemRead8(temp16);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Sta_E(const DecodedInst* inst)
{ //B7
	temp16=OPERAND_16(inst);
	MemWrite8(A_REG,temp16);
	cc[Z] = ZTEST(A_REG);
	cc[N] = NTEST8(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Eora_E(const DecodedInst* inst)
{  //B8
	temp16=OPERAND_16(inst);
	A_REG = A_REG ^ MemRead8(temp16);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Adca_E(const DecodedInst* inst)
{ //B9
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16= A_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	cc[H] = ((A_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	A_REG= (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles54;
}

void Ora_E(const DecodedInst* inst)
{ //BA
	temp16=OPERAND_16(inst);
	A_REG = A_REG | MemRead8(temp16);
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Adda_E(const DecodedInst* inst)
{ //BB
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16=A_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((A_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,A_REG);
	A_REG = (unsigned char)temp16;
	cc[N] = NTEST8(A_REG);
	cc[Z] = ZTEST(A_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpx_E(const DecodedInst* inst)
{ //BC
	temp16=OPERAND_16(inst);
	postword=MemRead16(temp16);
	temp16 = X_REG-postword;
	cc[C] = temp16 > X_REG;
	cc[V] = OVERFLOW16(cc[C],postword,temp16,X_REG);
	cc[N] = NTEST16(temp16);
	cc[Z] = ZTEST(temp16);
	CycleCounter+=NatEmuCycles75;
}

void Bsr_E(const DecodedInst* inst)
{ //BD
	const unsigned short sPC_REG = PC_REG - 1;
	postword=OPERAND_16(inst);
	const unsigned short nPC_REG = PC_REG;
	S_REG--;
	MemWrite8(pc.B.lsb,S_REG--);
	MemWrite8(pc.B.msb,S_REG);
	PC_REG=postword;
	CycleCounter+=NatEmuCycles87;
	IDEBUG(Call(PC_REG, sPC_REG, nPC_REG));
}

void Ldx_E(const DecodedInst* inst)
{ //BE
	temp16=OPERAND_16(inst);
	X_REG=MemRead16(temp16);
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Stx_E(const DecodedInst* inst)
{ //BF
	temp16=OPERAND_16(inst);
	MemWrite16(X_REG,temp16);
	cc[Z] = ZTEST(X_REG);
	cc[N] = NTEST16(X_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Subb_M(const DecodedInst* inst)
{ //C0
	postbyte=OPERAND_8(inst);
	temp16 = B_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=2;
}

void Cmpb_M(const DecodedInst* inst)
{ //C1
	postbyte=OPERAND_8(inst);
	temp8= B_REG-postbyte;
	cc[C] = temp8 > B_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,B_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=2;
}

void Sbcb_M(const DecodedInst* inst)
{ //C2
	postbyte=OPERAND_8(inst);
	temp16=B_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=2;
}

void Addd_M(const DecodedInst* inst)
{ //C3
	temp16=OPERAND_16(inst);
	temp32= D_REG+ temp16;
	cc[C] = (temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG= temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles43;
}

void Andb_M(const DecodedInst* inst)
{ //C4 LOOK
	B_REG = B_REG & OPERAND_8(inst);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Bitb_M(const DecodedInst* inst)
{ //C5
	temp8 = B_REG & OPERAND_8(inst);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=2;
}

void Ldb_M(const DecodedInst* inst)
{ //C6
	B_REG=OPERAND_8(inst);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Eorb_M(const DecodedInst* inst)
{ //C8
	B_REG = B_REG ^ OPERAND_8(inst);
	cc[N] =NTEST8(B_REG);
	cc[Z] =ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Adcb_M(const DecodedInst* inst)
{ //C9
	postbyte=OPERAND_8(inst);
	temp16= B_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	cc[H] = ((B_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	B_REG= (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=2;
}

void Orb_M(const DecodedInst* inst)
{ //CA
	B_REG= B_REG | OPERAND_8(inst);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=2;
}

void Addb_M(const DecodedInst* inst)
{ //CB
	postbyte=OPERAND_8(inst);
	temp16=B_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((B_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG= (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=2;
}

void Ldd_M(const DecodedInst* inst)
{ //CC
	D_REG=OPERAND_16(inst);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=3;
}

void Ldq_M(const DecodedInst* inst)
{ //CD 6309 WORK
	// 5-byte instruction: opcode + 4 immediate bytes.
	// Block path: PC already past all 5 bytes; read 4 bytes behind PC.
	// Non-block path: read at PC and advance by 4.
	if (inst)
		Q_REG = MemRead32(PC_REG - 4);
	else
	{
		Q_REG = MemRead32(PC_REG);
		PC_REG += 4;
	}
	cc[Z] = ZTEST(Q_REG);
	cc[N] = NTEST32(Q_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Ldu_M(const DecodedInst* inst)
{ //CE
	U_REG = OPERAND_16(inst);
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=3;
}

void Subb_D(const DecodedInst* inst)
{ //D0
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16 = B_REG - postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles43;
}

void Cmpb_D(const DecodedInst* inst)
{ //D1
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp8= B_REG-postbyte;
	cc[C] = temp8 > B_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,B_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles43;
}

void Sbcb_D(const DecodedInst* inst)
{ //D2
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16=B_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles43;
}

void Addd_D(const DecodedInst* inst)
{ //D3
	temp16 = DPAGE_ADDR(inst);
	temp16=MemRead16(temp16);
	temp32= D_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG= temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles64;
}

void Andb_D(const DecodedInst* inst)
{ //D4 
	temp16 = DPAGE_ADDR(inst);
	B_REG = B_REG & MemRead8(temp16);
	cc[N] =NTEST8(B_REG);
	cc[Z] =ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Bitb_D(const DecodedInst* inst)
{ //D5
	temp16 = DPAGE_ADDR(inst);
	temp8 = B_REG & MemRead8(temp16);
	cc[N] = NTEST8(temp8);
	cc[Z] =ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Ldb_D(const DecodedInst* inst)
{ //D6
	temp16 = DPAGE_ADDR(inst);
	B_REG= MemRead8(temp16);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Stb_D(const DecodedInst* inst)
{ //D7
	temp16 = DPAGE_ADDR(inst);
	MemWrite8(B_REG,temp16);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Eorb_D(const DecodedInst* inst)
{ //D8	
	temp16 = DPAGE_ADDR(inst);
	B_REG = B_REG ^ MemRead8(temp16);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Adcb_D(const DecodedInst* inst)
{ //D9
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16= B_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	cc[H] = ((B_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles43;
}

void Orb_D(const DecodedInst* inst)
{ //DA
	temp16 = DPAGE_ADDR(inst);
	B_REG = B_REG | MemRead8(temp16);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles43;
}

void Addb_D(const DecodedInst* inst)
{ //DB
	temp16 = DPAGE_ADDR(inst);
	postbyte=MemRead8(temp16);
	temp16= B_REG+postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[H] = ((B_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles43;
}

void Ldd_D(const DecodedInst* inst)
{ //DC
	temp16 = DPAGE_ADDR(inst);
	D_REG = MemRead16(temp16);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Std_D(const DecodedInst* inst)
{ //DD
	temp16 = DPAGE_ADDR(inst);
	MemWrite16(D_REG,temp16);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Ldu_D(const DecodedInst* inst)
{ //DE
	temp16 = DPAGE_ADDR(inst);
	U_REG = MemRead16(temp16);
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Stu_D(const DecodedInst* inst)
{ //DF
	temp16 = DPAGE_ADDR(inst);
	MemWrite16(U_REG,temp16);
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Subb_X(const DecodedInst* inst)
{ //E0
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16 = B_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8; 
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=4;
}

void Cmpb_X(const DecodedInst* inst)
{ //E1
	postbyte=MemRead8(INDEXED_EA(inst));
	temp8 = B_REG-postbyte;
	cc[C] = temp8 > B_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,B_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=4;
}

void Sbcb_X(const DecodedInst* inst)
{ //E2
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16=B_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=4;
}

void Addd_X(const DecodedInst* inst)
{ //E3 
	temp16=MemRead16(INDEXED_EA(inst));
	temp32= D_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG= temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter+=NatEmuCycles65;
}

void Andb_X(const DecodedInst* inst)
{ //E4
	B_REG = B_REG & MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Bitb_X(const DecodedInst* inst)
{ //E5 
	temp8 = B_REG & MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=4;
}

void Ldb_X(const DecodedInst* inst)
{ //E6
	B_REG=MemRead8(INDEXED_EA(inst));
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Stb_X(const DecodedInst* inst)
{ //E7
	MemWrite8(B_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Eorb_X(const DecodedInst* inst)
{ //E8
	B_REG= B_REG ^ MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Adcb_X(const DecodedInst* inst)
{ //E9
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16= B_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	cc[H] = ((B_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	B_REG= (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=4;
}

void Orb_X(const DecodedInst* inst)
{ //EA 
	B_REG = B_REG | MemRead8(INDEXED_EA(inst));
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=4;
}

void Addb_X(const DecodedInst* inst)
{ //EB
	postbyte=MemRead8(INDEXED_EA(inst));
	temp16=B_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((B_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=4;
}

void Ldd_X(const DecodedInst* inst)
{ //EC
	D_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Std_X(const DecodedInst* inst)
{ //ED
	MemWrite16(D_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Ldu_X(const DecodedInst* inst)
{ //EE
	U_REG=MemRead16(INDEXED_EA(inst));
	cc[Z] =ZTEST(U_REG);
	cc[N] =NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Stu_X(const DecodedInst* inst)
{ //EF
	MemWrite16(U_REG,INDEXED_EA(inst));
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=5;
}

void Subb_E(const DecodedInst* inst)
{ //F0
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16 = B_REG - postbyte;
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG= (unsigned char)temp16;
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	CycleCounter+=NatEmuCycles54;
}

void Cmpb_E(const DecodedInst* inst)
{ //F1
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp8= B_REG-postbyte;
	cc[C] = temp8 > B_REG;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp8,B_REG);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	CycleCounter+=NatEmuCycles54;
}

void Sbcb_E(const DecodedInst* inst)
{ //F2
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16=B_REG-postbyte-cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG = (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles54;
}

void Addd_E(const DecodedInst* inst)
{ //F3
	temp16=OPERAND_16(inst);
	temp16=MemRead16(temp16);
	temp32= D_REG+ temp16;
	cc[C] =(temp32 & 0x10000)>>16;
	cc[V] = OVERFLOW16(cc[C],temp32,temp16,D_REG);
	D_REG = temp32;
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	CycleCounter += NatEmuCycles75;
}

void Andb_E(const DecodedInst* inst)
{  //F4
	temp16=OPERAND_16(inst);
	B_REG = B_REG & MemRead8(temp16);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Bitb_E(const DecodedInst* inst)
{ //F5
	temp16=OPERAND_16(inst);
	temp8 = B_REG & MemRead8(temp16);
	cc[N] = NTEST8(temp8);
	cc[Z] = ZTEST(temp8);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Ldb_E(const DecodedInst* inst)
{ //F6
	temp16=OPERAND_16(inst);
	B_REG=MemRead8(temp16);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Stb_E(const DecodedInst* inst)
{ //F7
	temp16=OPERAND_16(inst);
	MemWrite8(B_REG,temp16);
	cc[Z] = ZTEST(B_REG);
	cc[N] = NTEST8(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Eorb_E(const DecodedInst* inst)
{ //F8
	temp16=OPERAND_16(inst);
	B_REG = B_REG ^ MemRead8(temp16);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Adcb_E(const DecodedInst* inst)
{ //F9
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16= B_REG + postbyte + cc[C];
	cc[C] = (temp16 & 0x100)>>8;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	cc[H] = ((B_REG ^ temp16 ^ postbyte) & 0x10)>>4;
	B_REG= (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	CycleCounter+=NatEmuCycles54;
}

void Orb_E(const DecodedInst* inst)
{ //FA
	temp16=OPERAND_16(inst);
	B_REG = B_REG | MemRead8(temp16);
	cc[N] = NTEST8(B_REG);
	cc[Z] = ZTEST(B_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles54;
}

void Addb_E(const DecodedInst* inst)
{ //FB
	temp16=OPERAND_16(inst);
	postbyte=MemRead8(temp16);
	temp16=B_REG+postbyte;
	cc[C] =(temp16 & 0x100)>>8;
	cc[H] = ((B_REG ^ postbyte ^ temp16) & 0x10)>>4;
	cc[V] = OVERFLOW8(cc[C],postbyte,temp16,B_REG);
	B_REG= (unsigned char)temp16;
	cc[N] = NTEST8(B_REG);
	cc[Z] =ZTEST(B_REG);
	CycleCounter+=NatEmuCycles54;
}

void Ldd_E(const DecodedInst* inst)
{ //FC
	temp16=OPERAND_16(inst);
	D_REG=MemRead16(temp16);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Std_E(const DecodedInst* inst)
{ //FD
	temp16=OPERAND_16(inst);
	MemWrite16(D_REG,temp16);
	cc[Z] = ZTEST(D_REG);
	cc[N] = NTEST16(D_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Ldu_E(const DecodedInst* inst)
{ //FE
	temp16=OPERAND_16(inst);
	U_REG= MemRead16(temp16);
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Stu_E(const DecodedInst* inst)
{ //FF
	temp16=OPERAND_16(inst);
	MemWrite16(U_REG,temp16);
	cc[Z] = ZTEST(U_REG);
	cc[N] = NTEST16(U_REG);
	cc[V] = 0;
	CycleCounter+=NatEmuCycles65;
}

void Halt(const DecodedInst* inst)
{
	if (blockCache.IsRecording())
		blockCache.CancelRecord();

	if (EmuState.Debugger.Halt_Enabled()) {
		HaltedInsPending = 1;
		RecomputeChainBreak();
		VCC::ApplyHaltpoints(false);
		EmuState.Debugger.Halt();
		PC_REG -= 1;
	} else {
		CycleCounter+=NatEmuCycles21;
	}
}

void Break(const DecodedInst* inst)
{
	if (EmuState.Debugger.Break_Enabled()) {
		EmuState.Debugger.Halt();
	} else {
		CycleCounter+=NatEmuCycles21;
	}
}

InstHandler JmpVec1[256] = {
	Neg_D,		// 00
	Oim_D,		// 01
	Aim_D,		// 02
	Com_D,		// 03
	Lsr_D,		// 04
	Eim_D,		// 05
	Ror_D,		// 06
	Asr_D,		// 07
	Asl_D,		// 08
	Rol_D,		// 09
	Dec_D,		// 0A
	Tim_D,		// 0B
	Inc_D,		// 0C
	Tst_D,		// 0D
	Jmp_D,		// 0E
	Clr_D,		// 0F
	Page_2,		// 10
	Page_3,		// 11
	Nop_I,		// 12
	Sync_I,		// 13
	Sexw_I,		// 14
	Halt,	    // 15
	Lbra_R,		// 16
	Lbsr_R,		// 17
	InvalidInsHandler,	// 18
	Daa_I,		// 19
	Orcc_M,		// 1A
	InvalidInsHandler,	// 1B
	Andcc_M,	// 1C
	Sex_I,		// 1D
	Exg_M,		// 1E
	Tfr_M,		// 1F
	Bra_R,		// 20
	Brn_R,		// 21
	Bhi_R,		// 22
	Bls_R,		// 23
	Bhs_R,		// 24
	Blo_R,		// 25
	Bne_R,		// 26
	Beq_R,		// 27
	Bvc_R,		// 28
	Bvs_R,		// 29
	Bpl_R,		// 2A
	Bmi_R,		// 2B
	Bge_R,		// 2C
	Blt_R,		// 2D
	Bgt_R,		// 2E
	Ble_R,		// 2F
	Leax_X,		// 30
	Leay_X,		// 31
	Leas_X,		// 32
	Leau_X,		// 33
	Pshs_M,		// 34
	Puls_M,		// 35
	Pshu_M,		// 36
	Pulu_M,		// 37
	InvalidInsHandler,	// 38
	Rts_I,		// 39
	Abx_I,		// 3A
	Rti_I,		// 3B
	Cwai_I,		// 3C
	Mul_I,		// 3D
	Reset,		// 3E
	Swi1_I,		// 3F
	Nega_I,		// 40
	InvalidInsHandler,	// 41
	InvalidInsHandler,	// 42
	Coma_I,		// 43
	Lsra_I,		// 44
	InvalidInsHandler,	// 45
	Rora_I,		// 46
	Asra_I,		// 47
	Asla_I,		// 48
	Rola_I,		// 49
	Deca_I,		// 4A
	InvalidInsHandler,	// 4B
	Inca_I,		// 4C
	Tsta_I,		// 4D
	InvalidInsHandler,	// 4E
	Clra_I,		// 4F
	Negb_I,		// 50
	InvalidInsHandler,	// 51
	InvalidInsHandler,	// 52
	Comb_I,		// 53
	Lsrb_I,		// 54
	InvalidInsHandler,	// 55
	Rorb_I,		// 56
	Asrb_I,		// 57
	Aslb_I,		// 58
	Rolb_I,		// 59
	Decb_I,		// 5A
	InvalidInsHandler,	// 5B
	Incb_I,		// 5C
	Tstb_I,		// 5D
	InvalidInsHandler,	// 5E
	Clrb_I,		// 5F
	Neg_X,		// 60
	Oim_X,		// 61
	Aim_X,		// 62
	Com_X,		// 63
	Lsr_X,		// 64
	Eim_X,		// 65
	Ror_X,		// 66
	Asr_X,		// 67
	Asl_X,		// 68
	Rol_X,		// 69
	Dec_X,		// 6A
	Tim_X,		// 6B
	Inc_X,		// 6C
	Tst_X,		// 6D
	Jmp_X,		// 6E
	Clr_X,		// 6F
	Neg_E,		// 70
	Oim_E,		// 71
	Aim_E,		// 72
	Com_E,		// 73
	Lsr_E,		// 74
	Eim_E,		// 75
	Ror_E,		// 76
	Asr_E,		// 77
	Asl_E,		// 78
	Rol_E,		// 79
	Dec_E,		// 7A
	Tim_E,		// 7B
	Inc_E,		// 7C
	Tst_E,		// 7D
	Jmp_E,		// 7E
	Clr_E,		// 7F
	Suba_M,		// 80
	Cmpa_M,		// 81
	Sbca_M,		// 82
	Subd_M,		// 83
	Anda_M,		// 84
	Bita_M,		// 85
	Lda_M,		// 86
	InvalidInsHandler,	// 87
	Eora_M,		// 88
	Adca_M,		// 89
	Ora_M,		// 8A
	Adda_M,		// 8B
	Cmpx_M,		// 8C
	Bsr_R,		// 8D
	Ldx_M,		// 8E
	InvalidInsHandler,	// 8F
	Suba_D,		// 90
	Cmpa_D,		// 91
	Scba_D,		// 92
	Subd_D,		// 93
	Anda_D,		// 94
	Bita_D,		// 95
	Lda_D,		// 96
	Sta_D,		// 97
	Eora_D,		// 98
	Adca_D,		// 99
	Ora_D,		// 9A
	Adda_D,		// 9B
	Cmpx_D,		// 9C
	Jsr_D,		// 9D
	Ldx_D,		// 9E
	Stx_D,		// 9A
	Suba_X,		// A0
	Cmpa_X,		// A1
	Sbca_X,		// A2
	Subd_X,		// A3
	Anda_X,		// A4
	Bita_X,		// A5
	Lda_X,		// A6
	Sta_X,		// A7
	Eora_X,		// a8
	Adca_X,		// A9
	Ora_X,		// AA
	Adda_X,		// AB
	Cmpx_X,		// AC
	Jsr_X,		// AD
	Ldx_X,		// AE
	Stx_X,		// AF
	Suba_E,		// B0
	Cmpa_E,		// B1
	Sbca_E,		// B2
	Subd_E,		// B3
	Anda_E,		// B4
	Bita_E,		// B5
	Lda_E,		// B6
	Sta_E,		// B7
	Eora_E,		// B8
	Adca_E,		// B9
	Ora_E,		// BA
	Adda_E,		// BB
	Cmpx_E,		// BC
	Bsr_E,		// BD
	Ldx_E,		// BE
	Stx_E,		// BF
	Subb_M,		// C0
	Cmpb_M,		// C1
	Sbcb_M,		// C2
	Addd_M,		// C3
	Andb_M,		// C4
	Bitb_M,		// C5
	Ldb_M,		// C6
	InvalidInsHandler,		// C7
	Eorb_M,		// C8
	Adcb_M,		// C9
	Orb_M,		// CA
	Addb_M,		// CB
	Ldd_M,		// CC
	Ldq_M,		// CD
	Ldu_M,		// CE
	InvalidInsHandler,		// CF
	Subb_D,		// D0
	Cmpb_D,		// D1
	Sbcb_D,		// D2
	Addd_D,		// D3
	Andb_D,		// D4
	Bitb_D,		// D5
	Ldb_D,		// D6
	Stb_D,		// D7
	Eorb_D,		// D8
	Adcb_D,		// D9
	Orb_D,		// DA
	Addb_D,		// DB
	Ldd_D,		// DC
	Std_D,		// DD
	Ldu_D,		// DE
	Stu_D,		// DF
	Subb_X,		// E0
	Cmpb_X,		// E1
	Sbcb_X,		// E2
	Addd_X,		// E3
	Andb_X,		// E4
	Bitb_X,		// E5
	Ldb_X,		// E6
	Stb_X,		// E7
	Eorb_X,		// E8
	Adcb_X,		// E9
	Orb_X,		// EA
	Addb_X,		// EB
	Ldd_X,		// EC
	Std_X,		// ED
	Ldu_X,		// EE
	Stu_X,		// EF
	Subb_E,		// F0
	Cmpb_E,		// F1
	Sbcb_E,		// F2
	Addd_E,		// F3
	Andb_E,		// F4
	Bitb_E,		// F5
	Ldb_E,		// F6
	Stb_E,		// F7
	Eorb_E,		// F8
	Adcb_E,		// F9
	Orb_E,		// FA
	Addb_E,		// FB
	Ldd_E,		// FC
	Std_E,		// FD
	Ldu_E,		// FE
	Stu_E,		// FF
};

InstHandler JmpVec2[256] = {
	InvalidInsHandler,		// 00
	InvalidInsHandler,		// 01
	InvalidInsHandler,		// 02
	InvalidInsHandler,		// 03
	InvalidInsHandler,		// 04
	InvalidInsHandler,		// 05
	InvalidInsHandler,		// 06
	InvalidInsHandler,		// 07
	InvalidInsHandler,		// 08
	InvalidInsHandler,		// 09
	InvalidInsHandler,		// 0A
	InvalidInsHandler,		// 0B
	InvalidInsHandler,		// 0C
	InvalidInsHandler,		// 0D
	InvalidInsHandler,		// 0E
	InvalidInsHandler,		// 0F
	InvalidInsHandler,		// 10
	InvalidInsHandler,		// 11
	InvalidInsHandler,		// 12
	InvalidInsHandler,		// 13
	InvalidInsHandler,		// 14
	InvalidInsHandler,		// 15
	InvalidInsHandler,		// 16
	InvalidInsHandler,		// 17
	InvalidInsHandler,		// 18
	InvalidInsHandler,		// 19
	InvalidInsHandler,		// 1A
	InvalidInsHandler,		// 1B
	InvalidInsHandler,		// 1C
	InvalidInsHandler,		// 1D
	InvalidInsHandler,		// 1E
	InvalidInsHandler,		// 1F
	InvalidInsHandler,		// 20
	LBrn_R,		// 21
	LBhi_R,		// 22
	LBls_R,		// 23
	LBhs_R,		// 24
	LBcs_R,		// 25
	LBne_R,		// 26
	LBeq_R,		// 27
	LBvc_R,		// 28
	LBvs_R,		// 29
	LBpl_R,		// 2A
	LBmi_R,		// 2B
	LBge_R,		// 2C
	LBlt_R,		// 2D
	LBgt_R,		// 2E
	LBle_R,		// 2F
	Addr,		// 30
	Adcr,		// 31
	Subr,		// 32
	Sbcr,		// 33
	Andr,		// 34
	Orr,		// 35
	Eorr,		// 36
	Cmpr,		// 37
	Pshsw,		// 38
	Pulsw,		// 39
	Pshuw,		// 3A
	Puluw,		// 3B
	InvalidInsHandler,		// 3C
	InvalidInsHandler,		// 3D
	InvalidInsHandler,		// 3E
	Swi2_I,		// 3F
	Negd_I,		// 40
	InvalidInsHandler,		// 41
	InvalidInsHandler,		// 42
	Comd_I,		// 43
	Lsrd_I,		// 44
	InvalidInsHandler,		// 45
	Rord_I,		// 46
	Asrd_I,		// 47
	Asld_I,		// 48
	Rold_I,		// 49
	Decd_I,		// 4A
	InvalidInsHandler,		// 4B
	Incd_I,		// 4C
	Tstd_I,		// 4D
	InvalidInsHandler,		// 4E
	Clrd_I,		// 4F
	InvalidInsHandler,		// 50
	InvalidInsHandler,		// 51
	InvalidInsHandler,		// 52
	Comw_I,		// 53
	Lsrw_I,		// 54
	InvalidInsHandler,		// 55
	Rorw_I,		// 56
	InvalidInsHandler,		// 57
	InvalidInsHandler,		// 58
	Rolw_I,		// 59
	Decw_I,		// 5A
	InvalidInsHandler,		// 5B
	Incw_I,		// 5C
	Tstw_I,		// 5D
	InvalidInsHandler,		// 5E
	Clrw_I,		// 5F
	InvalidInsHandler,		// 60
	InvalidInsHandler,		// 61
	InvalidInsHandler,		// 62
	InvalidInsHandler,		// 63
	InvalidInsHandler,		// 64
	InvalidInsHandler,		// 65
	InvalidInsHandler,		// 66
	InvalidInsHandler,		// 67
	InvalidInsHandler,		// 68
	InvalidInsHandler,		// 69
	InvalidInsHandler,		// 6A
	InvalidInsHandler,		// 6B
	InvalidInsHandler,		// 6C
	InvalidInsHandler,		// 6D
	InvalidInsHandler,		// 6E
	InvalidInsHandler,		// 6F
	InvalidInsHandler,		// 70
	InvalidInsHandler,		// 71
	InvalidInsHandler,		// 72
	InvalidInsHandler,		// 73
	InvalidInsHandler,		// 74
	InvalidInsHandler,		// 75
	InvalidInsHandler,		// 76
	InvalidInsHandler,		// 77
	InvalidInsHandler,		// 78
	InvalidInsHandler,		// 79
	InvalidInsHandler,		// 7A
	InvalidInsHandler,		// 7B
	InvalidInsHandler,		// 7C
	InvalidInsHandler,		// 7D
	InvalidInsHandler,		// 7E
	InvalidInsHandler,		// 7F
	Subw_M,		// 80
	Cmpw_M,		// 81
	Sbcd_M,		// 82
	Cmpd_M,		// 83
	Andd_M,		// 84
	Bitd_M,		// 85
	Ldw_M,		// 86
	InvalidInsHandler,		// 87
	Eord_M,		// 88
	Adcd_M,		// 89
	Ord_M,		// 8A
	Addw_M,		// 8B
	Cmpy_M,		// 8C
	InvalidInsHandler,		// 8D
	Ldy_M,		// 8E
	InvalidInsHandler,		// 8F
	Subw_D,		// 90
	Cmpw_D,		// 91
	Sbcd_D,		// 92
	Cmpd_D,		// 93
	Andd_D,		// 94
	Bitd_D,		// 95
	Ldw_D,		// 96
	Stw_D,		// 97
	Eord_D,		// 98
	Adcd_D,		// 99
	Ord_D,		// 9A
	Addw_D,		// 9B
	Cmpy_D,		// 9C
	InvalidInsHandler,		// 9D
	Ldy_D,		// 9E
	Sty_D,		// 9F
	Subw_X,		// A0
	Cmpw_X,		// A1
	Sbcd_X,		// A2
	Cmpd_X,		// A3
	Andd_X,		// A4
	Bitd_X,		// A5
	Ldw_X,		// A6
	Stw_X,		// A7
	Eord_X,		// A8
	Adcd_X,		// A9
	Ord_X,		// AA
	Addw_X,		// AB
	Cmpy_X,		// AC
	InvalidInsHandler,		// AD
	Ldy_X,		// AE
	Sty_X,		// AF
	Subw_E,		// B0
	Cmpw_E,		// B1
	Sbcd_E,		// B2
	Cmpd_E,		// B3
	Andd_E,		// B4
	Bitd_E,		// B5
	Ldw_E,		// B6
	Stw_E,		// B7
	Eord_E,		// B8
	Adcd_E,		// B9
	Ord_E,		// BA
	Addw_E,		// BB
	Cmpy_E,		// BC
	InvalidInsHandler,		// BD
	Ldy_E,		// BE
	Sty_E,		// BF
	InvalidInsHandler,		// C0
	InvalidInsHandler,		// C1
	InvalidInsHandler,		// C2
	InvalidInsHandler,		// C3
	InvalidInsHandler,		// C4
	InvalidInsHandler,		// C5
	InvalidInsHandler,		// C6
	InvalidInsHandler,		// C7
	InvalidInsHandler,		// C8
	InvalidInsHandler,		// C9
	InvalidInsHandler,		// CA
	InvalidInsHandler,		// CB
	InvalidInsHandler,		// CC
	InvalidInsHandler,		// CD
	Lds_I,		// CE
	InvalidInsHandler,		// CF
	InvalidInsHandler,		// D0
	InvalidInsHandler,		// D1
	InvalidInsHandler,		// D2
	InvalidInsHandler,		// D3
	InvalidInsHandler,		// D4
	InvalidInsHandler,		// D5
	InvalidInsHandler,		// D6
	InvalidInsHandler,		// D7
	InvalidInsHandler,		// D8
	InvalidInsHandler,		// D9
	InvalidInsHandler,		// DA
	InvalidInsHandler,		// DB
	Ldq_D,		// DC
	Stq_D,		// DD
	Lds_D,		// DE
	Sts_D,		// DF
	InvalidInsHandler,		// E0
	InvalidInsHandler,		// E1
	InvalidInsHandler,		// E2
	InvalidInsHandler,		// E3
	InvalidInsHandler,		// E4
	InvalidInsHandler,		// E5
	InvalidInsHandler,		// E6
	InvalidInsHandler,		// E7
	InvalidInsHandler,		// E8
	InvalidInsHandler,		// E9
	InvalidInsHandler,		// EA
	InvalidInsHandler,		// EB
	Ldq_X,		// EC
	Stq_X,		// ED
	Lds_X,		// EE
	Sts_X,		// EF
	InvalidInsHandler,		// F0
	InvalidInsHandler,		// F1
	InvalidInsHandler,		// F2
	InvalidInsHandler,		// F3
	InvalidInsHandler,		// F4
	InvalidInsHandler,		// F5
	InvalidInsHandler,		// F6
	InvalidInsHandler,		// F7
	InvalidInsHandler,		// F8
	InvalidInsHandler,		// F9
	InvalidInsHandler,		// FA
	InvalidInsHandler,		// FB
	Ldq_E,		// FC
	Stq_E,		// FD
	Lds_E,		// FE
	Sts_E,		// FF
};

InstHandler JmpVec3[256] = {
	InvalidInsHandler,		// 00
	InvalidInsHandler,		// 01
	InvalidInsHandler,		// 02
	InvalidInsHandler,		// 03
	InvalidInsHandler,		// 04
	InvalidInsHandler,		// 05
	InvalidInsHandler,		// 06
	InvalidInsHandler,		// 07
	InvalidInsHandler,		// 08
	InvalidInsHandler,		// 09
	InvalidInsHandler,		// 0A
	InvalidInsHandler,		// 0B
	InvalidInsHandler,		// 0C
	InvalidInsHandler,		// 0D
	InvalidInsHandler,		// 0E
	InvalidInsHandler,		// 0F
	InvalidInsHandler,		// 10
	InvalidInsHandler,		// 11
	InvalidInsHandler,		// 12
	InvalidInsHandler,		// 13
	InvalidInsHandler,		// 14
	InvalidInsHandler,		// 15
	InvalidInsHandler,		// 16
	InvalidInsHandler,		// 17
	InvalidInsHandler,		// 18
	InvalidInsHandler,		// 19
	InvalidInsHandler,		// 1A
	InvalidInsHandler,		// 1B
	InvalidInsHandler,		// 1C
	InvalidInsHandler,		// 1D
	InvalidInsHandler,		// 1E
	InvalidInsHandler,		// 1F
	InvalidInsHandler,		// 20
	InvalidInsHandler,		// 21
	InvalidInsHandler,		// 22
	InvalidInsHandler,		// 23
	InvalidInsHandler,		// 24
	InvalidInsHandler,		// 25
	InvalidInsHandler,		// 26
	InvalidInsHandler,		// 27
	InvalidInsHandler,		// 28
	InvalidInsHandler,		// 29
	InvalidInsHandler,		// 2A
	InvalidInsHandler,		// 2B
	InvalidInsHandler,		// 2C
	InvalidInsHandler,		// 2D
	InvalidInsHandler,		// 2E
	InvalidInsHandler,		// 2F
	Band,		// 30
	Biand,		// 31
	Bor,		// 32
	Bior,		// 33
	Beor,		// 34
	Bieor,		// 35
	Ldbt,		// 36
	Stbt,		// 37
	Tfm1,		// 38
	Tfm2,		// 39
	Tfm3,		// 3A
	Tfm4,		// 3B
	Bitmd_M,	// 3C
	Ldmd_M,		// 3D
	Break,      // 3E
	Swi3_I,		// 3F
	InvalidInsHandler,		// 40
	InvalidInsHandler,		// 41
	InvalidInsHandler,		// 42
	Come_I,		// 43
	InvalidInsHandler,		// 44
	InvalidInsHandler,		// 45
	InvalidInsHandler,		// 46
	InvalidInsHandler,		// 47
	InvalidInsHandler,		// 48
	InvalidInsHandler,		// 49
	Dece_I,		// 4A
	InvalidInsHandler,		// 4B
	Ince_I,		// 4C
	Tste_I,		// 4D
	InvalidInsHandler,		// 4E
	Clre_I,		// 4F
	InvalidInsHandler,		// 50
	InvalidInsHandler,		// 51
	InvalidInsHandler,		// 52
	Comf_I,		// 53
	InvalidInsHandler,		// 54
	InvalidInsHandler,		// 55
	InvalidInsHandler,		// 56
	InvalidInsHandler,		// 57
	InvalidInsHandler,		// 58
	InvalidInsHandler,		// 59
	Decf_I,		// 5A
	InvalidInsHandler,		// 5B
	Incf_I,		// 5C
	Tstf_I,		// 5D
	InvalidInsHandler,		// 5E
	Clrf_I,		// 5F
	InvalidInsHandler,		// 60
	InvalidInsHandler,		// 61
	InvalidInsHandler,		// 62
	InvalidInsHandler,		// 63
	InvalidInsHandler,		// 64
	InvalidInsHandler,		// 65
	InvalidInsHandler,		// 66
	InvalidInsHandler,		// 67
	InvalidInsHandler,		// 68
	InvalidInsHandler,		// 69
	InvalidInsHandler,		// 6A
	InvalidInsHandler,		// 6B
	InvalidInsHandler,		// 6C
	InvalidInsHandler,		// 6D
	InvalidInsHandler,		// 6E
	InvalidInsHandler,		// 6F
	InvalidInsHandler,		// 70
	InvalidInsHandler,		// 71
	InvalidInsHandler,		// 72
	InvalidInsHandler,		// 73
	InvalidInsHandler,		// 74
	InvalidInsHandler,		// 75
	InvalidInsHandler,		// 76
	InvalidInsHandler,		// 77
	InvalidInsHandler,		// 78
	InvalidInsHandler,		// 79
	InvalidInsHandler,		// 7A
	InvalidInsHandler,		// 7B
	InvalidInsHandler,		// 7C
	InvalidInsHandler,		// 7D
	InvalidInsHandler,		// 7E
	InvalidInsHandler,		// 7F
	Sube_M,		// 80
	Cmpe_M,		// 81
	InvalidInsHandler,		// 82
	Cmpu_M,		// 83
	InvalidInsHandler,		// 84
	InvalidInsHandler,		// 85
	Lde_M,		// 86
	InvalidInsHandler,		// 87
	InvalidInsHandler,		// 88
	InvalidInsHandler,		// 89
	InvalidInsHandler,		// 8A
	Adde_M,		// 8B
	Cmps_M,		// 8C
	Divd_M,		// 8D
	Divq_M,		// 8E
	Muld_M,		// 8F
	Sube_D,		// 90
	Cmpe_D,		// 91
	InvalidInsHandler,		// 92
	Cmpu_D,		// 93
	InvalidInsHandler,		// 94
	InvalidInsHandler,		// 95
	Lde_D,		// 96
	Ste_D,		// 97
	InvalidInsHandler,		// 98
	InvalidInsHandler,		// 99
	InvalidInsHandler,		// 9A
	Adde_D,		// 9B
	Cmps_D,		// 9C
	Divd_D,		// 9D
	Divq_D,		// 9E
	Muld_D,		// 9F
	Sube_X,		// A0
	Cmpe_X,		// A1
	InvalidInsHandler,		// A2
	Cmpu_X,		// A3
	InvalidInsHandler,		// A4
	InvalidInsHandler,		// A5
	Lde_X,		// A6
	Ste_X,		// A7
	InvalidInsHandler,		// A8
	InvalidInsHandler,		// A9
	InvalidInsHandler,		// AA
	Adde_X,		// AB
	Cmps_X,		// AC
	Divd_X,		// AD
	Divq_X,		// AE
	Muld_X,		// AF
	Sube_E,		// B0
	Cmpe_E,		// B1
	InvalidInsHandler,		// B2
	Cmpu_E,		// B3
	InvalidInsHandler,		// B4
	InvalidInsHandler,		// B5
	Lde_E,		// B6
	Ste_E,		// B7
	InvalidInsHandler,		// B8
	InvalidInsHandler,		// B9
	InvalidInsHandler,		// BA
	Adde_E,		// BB
	Cmps_E,		// BC
	Divd_E,		// BD
	Divq_E,		// BE
	Muld_E,		// BF
	Subf_M,		// C0
	Cmpf_M,		// C1
	InvalidInsHandler,		// C2
	InvalidInsHandler,		// C3
	InvalidInsHandler,		// C4
	InvalidInsHandler,		// C5
	Ldf_M,		// C6
	InvalidInsHandler,		// C7
	InvalidInsHandler,		// C8
	InvalidInsHandler,		// C9
	InvalidInsHandler,		// CA
	Addf_M,		// CB
	InvalidInsHandler,		// CC
	InvalidInsHandler,		// CD
	InvalidInsHandler,		// CE
	InvalidInsHandler,		// CF
	Subf_D,		// D0
	Cmpf_D,		// D1
	InvalidInsHandler,		// D2
	InvalidInsHandler,		// D3
	InvalidInsHandler,		// D4
	InvalidInsHandler,		// D5
	Ldf_D,		// D6
	Stf_D,		// D7
	InvalidInsHandler,		// D8
	InvalidInsHandler,		// D9
	InvalidInsHandler,		// DA
	Addf_D,		// DB
	InvalidInsHandler,		// DC
	InvalidInsHandler,		// DD
	InvalidInsHandler,		// DE
	InvalidInsHandler,		// DF
	Subf_X,		// E0
	Cmpf_X,		// E1
	InvalidInsHandler,		// E2
	InvalidInsHandler,		// E3
	InvalidInsHandler,		// E4
	InvalidInsHandler,		// E5
	Ldf_X,		// E6
	Stf_X,		// E7
	InvalidInsHandler,		// E8
	InvalidInsHandler,		// E9
	InvalidInsHandler,		// EA
	Addf_X,		// EB
	InvalidInsHandler,		// EC
	InvalidInsHandler,		// ED
	InvalidInsHandler,		// EE
	InvalidInsHandler,		// EF
	Subf_E,		// F0
	Cmpf_E,		// F1
	InvalidInsHandler,		// F2
	InvalidInsHandler,		// F3
	InvalidInsHandler,		// F4
	InvalidInsHandler,		// F5
	Ldf_E,		// F6
	Stf_E,		// F7
	InvalidInsHandler,		// F8
	InvalidInsHandler,		// F9
	InvalidInsHandler,		// FA
	Addf_E,		// FB
	InvalidInsHandler,		// FC
	InvalidInsHandler,		// FD
	InvalidInsHandler,		// FE
	InvalidInsHandler,		// FF
};


// Stepping check for Tfm and step over it
void StepIns(const DecodedInst* inst) {
	JmpVec1[MemFetch8(PC_REG++)](nullptr);
	while (DoingTFM)
		JmpVec1[MemFetch8(PC_REG++)](nullptr);
}

// Returns true if the debugger needs per-instruction attention.
static inline bool DebuggerActive()
{
	return EmuState.Debugger.IsHalted()
		|| EmuState.Debugger.IsStepping()
		|| HaltedInsPending
		|| !CPUBreakpoints.empty()
		|| VCC::IDebug::gDebugSession
		|| EmuState.Debugger.IsTracingEnabled();
}

// Replay a cached block's decoded instructions through the interpreter
// handlers, honoring taken-guard directions: after each instruction the
// CPU must be at the recorded path's next address (fall-through, or the
// branch target for taken_mask bits) or the block exits early - the
// same semantics the emitted thunks implement with guard exits. Stops
// when CycleCounter reaches cycle_limit (pass INT_MAX for a full run);
// the stop PC is always an instruction boundary.
// Diagnostic (VCC_LOG_PC=N): per-instruction PC log for the first N
// instructions on the interpreter paths, comparable across runs
// regardless of block boundaries. Found the taken-trace overlap bug.
static long gPcLogBudget = -1;
static inline void LogPcDiag(unsigned short pc)
{
	if (gInsnStats) ++gInsnCount;
	if (gPcLogBudget != 0)
	{
		if (gPcLogBudget < 0)
		{
			const char* lp = std::getenv("VCC_LOG_PC");
			gPcLogBudget = lp ? std::atol(lp) : 0;
		}
		if (gPcLogBudget > 0)
		{
			--gPcLogBudget;
			fprintf(stderr, "P %04X\n", pc);
		}
	}
}

static inline void ReplayBlock(const CachedBlock* block, int cycle_limit)
{
	const DecodedInst* ip = block->insns;
	const DecodedInst* end = ip + block->num_insns;
	const uint32_t entry_gen = block->generation;
	unsigned short lpc = PC_REG;
	gEndBlockHere = false;

	if (block->taken_mask == 0)
	{
		// Contiguous block (the overwhelmingly common case): no guard
		// direction bookkeeping, no back-edge checks. The generation
		// check stays: a contiguous block can still contain a write to
		// its own later bytes (DECB's CHRGET page-cross path).
		while (ip < end && CycleCounter < cycle_limit)
		{
			LogPcDiag(lpc);
			lpc += ip->length;
			PC_REG = lpc;
			ip->handler(ip);
			if (PC_REG != lpc)
				break;
			ip++;
			if (block->generation != entry_gen || gEndBlockHere)
				break;
		}
		return;
	}

	// Taken-direction trace (VCC_TRACE_TAKEN experiments).
	uint16_t mask = block->taken_mask;
	while (ip < end && CycleCounter < cycle_limit)
	{
		LogPcDiag(lpc);
		lpc += ip->length;
		PC_REG = lpc;
		ip->handler(ip);
		const bool back_edge = (mask & 1u) != 0;
		const unsigned short expect = back_edge
			? (unsigned short)(lpc + (signed char)(ip->operand & 0xFF))
			: lpc;
		if (PC_REG != expect)
			break;
		lpc = expect;
		mask >>= 1;
		ip++;
		// Self-modifying code: if this instruction's write invalidated
		// THIS block (DECB's CHRGET rewrites its own LDA operand every
		// call), the remaining pre-decoded instructions may be stale -
		// stop at this boundary and let the dispatcher re-decode.
		if (block->generation != entry_gen || gEndBlockHere)
			break;
		// Loop back-edge (taken guard): bound interrupt latency to one
		// loop iteration, like the short pre-trace blocks did - an
		// unrolled polling loop must not run 14 instructions past
		// something the dispatcher would act on. ChainBreak is the
		// maintained deliverability byte: masked lines do NOT set it
		// (a masked-but-asserted FIRQ line must not stop the loop).
		if (back_edge && cpu_state.ChainBreak)
			break;
	}
}

extern int CoCoSliceSlack(int most);

int HD6309Exec(int CycleFor)
{
    extern int JS_Ramp_Clock;
	int PrevCycleCount = 0;
	BeginInterruptSlice();
	CycleCounter = WakeCycles;
	WakeCycles = 0;
	gCycleFor = CycleFor;
	cpu_state.ChainSlack = CoCoSliceSlack(BlockJit::kBudgetSlack);
	// A prior HD6309CutSlice may have forced ChainBreak; restore truth.
	RecomputeChainBreak();

	if (DebuggerActive())
		goto debugger_path;

	// Fast path: no debugger overhead, with block execution.
	// The bound reads gCycleFor (not the parameter) so HD6309CutSlice
	// can end the slice from inside a port handler.
	while (CycleCounter < gCycleFor) {


		// One-compare gate: no line asserted and none latched, so every
		// check below would be false. Skip the lot.
		if (!InterruptsQuiet())
		{
			bool interrupted = false;

			LatchInterrupts();

			if (NMI())
			{
				cpu_nmi();
				interrupted = true;
			}
			else if (FIRQ() && !CC(F))
			{
				cpu_firq();
				interrupted = true;
			}
			else if (IRQ() && !CC(I))
			{
				cpu_irq();
				interrupted = true;
			}

			// An interrupt breaks straight-line execution, so abandon any
			// in-progress block recording before executing the ISR stream.
			if (interrupted && blockCache.IsRecording())
				blockCache.CancelRecord();

			// Delivery may have changed the masks, so re-derive
			// ChainBreak: native chains may link again.
			RecomputeChainBreak();
		}

		// Any line ends SYNC, but only an unmasked interrupt ends CWAI
		// (delivery clears CwaiWaiting): keep waiting through a masked one.
		if (CwaiWaiting && !SyncWaiting)
		{
			SyncWaiting = 1;
			RecomputeChainBreak();
		}

		if (SyncWaiting == 1)
		{
			blockCache.CancelRecord();
			return 0;
		}

		// Try block execution: look up a cached block at the current PC.
		{
			const CachedBlock* block = blockCache.Lookup(PC_REG);
			int remaining = gCycleFor - CycleCounter;

			// An interrupt is due as soon as its line is seen: step up to there.
			const bool stepping = CycleCounter < gLineSeenAt && InterruptDeliverable();

			if (block && !stepping && block->total_cycles <= remaining + cpu_state.ChainSlack)
			{
				if (gBudgetStats) ++gDispFit;
				// CRITICAL: if a recording is in progress, end it HERE before
				// the cached sub-block dispatches. The recording's instructions
				// up to this point are sequential from rec_start_pc_, so the
				// decoder will produce correct contents. If we let the cached
				// sub-block run inside an active recording, the recording will
				// continue counting instructions that are NOT sequential from
				// start_pc (the sub-block can branch anywhere), and the decoder
				// will later walk a byte sequence that has no relationship to
				// what was actually executed.
				if (blockCache.IsRecording())
					blockCache.EndRecord(PC_REG, CycleCounter);

				// Cached block fits within budget. Execute all instructions
				// in a tight loop using pre-decoded handlers.
				blockCache.RecordBlockHit(block->num_insns);

				if (block->native_entry)
				{
					// Level-1 JIT path: a single call into the emitted
					// thunk runs the whole block. The thunk pre-sets
					// PC_REG before each handler call and uses
					// __cdecl, exactly matching the loop below.
					// Registerized-state thunks (arm64) must be entered
					// through the backend's runner, which syncs the
					// w21/w22 register convention with cpu_state; the
					// x86 and null backends return no runner and are
					// called directly. Re-queried each dispatch because
					// an arena flush re-emits it.
					const auto RunThunk = [](BlockJit::NativeEntry entry) {
						if (const auto runner = BlockJit::GetThunkRunner())
							runner(entry);
						else
							entry();
					};
					++gJitBlockRuns;

					// Temporary in-vivo differential (VCC_VERIFY_PC):
					// for one designated PURE block, run thunk and
					// interpreter from the same snapshot and compare.
					// verify_any is the single fast-path gate; the
					// per-block compares only run when verification
					// was requested at all.
					static long verify_pc = -1;
					static bool verify_pure = false;
					static const bool verify_any = [] {
						const char* vp = std::getenv("VCC_VERIFY_PC");
						verify_pc = vp ? std::strtol(vp, nullptr, 16) : -1;
						verify_pure = std::getenv("VCC_VERIFY_PURE") != nullptr;
						return vp != nullptr || verify_pure;
					}();
					if (verify_any &&
					    ((long)block->start_pc == verify_pc ||
					     (verify_pure && block->pure_thunk)))
					{
						Hd6309State snap = cpu_state;
						RunThunk(block->native_entry);
						Hd6309State post_jit = cpu_state;
						cpu_state = snap;
						ReplayBlock(block, INT_MAX);
						if (memcmp(&post_jit, &cpu_state, sizeof(Hd6309State)) != 0)
						{
							static int reports = 0;
							if (reports++ < 6)
							{
								fprintf(stderr, "[VERIFY %04X] DIVERGES:\n", block->start_pc);
								fprintf(stderr, "  pre : A=%02X B=%02X CC=%d%d%d%d PC=%04X cyc=%d\n",
									snap.q.Byte.lswmsb, snap.q.Byte.lswlsb,
									snap.cc[0], snap.cc[1], snap.cc[2], snap.cc[3],
									snap.pc.Reg, snap.CycleCounter);
								fprintf(stderr, "  jit : A=%02X B=%02X CC=%d%d%d%d PC=%04X cyc=%d\n",
									post_jit.q.Byte.lswmsb, post_jit.q.Byte.lswlsb,
									post_jit.cc[0], post_jit.cc[1], post_jit.cc[2], post_jit.cc[3],
									post_jit.pc.Reg, post_jit.CycleCounter);
								fprintf(stderr, "  int : A=%02X B=%02X CC=%d%d%d%d PC=%04X cyc=%d\n",
									cpu_state.q.Byte.lswmsb, cpu_state.q.Byte.lswlsb,
									cpu_state.cc[0], cpu_state.cc[1], cpu_state.cc[2], cpu_state.cc[3],
									cpu_state.pc.Reg, cpu_state.CycleCounter);
								for (int di = 0; di < (int)block->num_insns; ++di)
									fprintf(stderr, "  insn[%d]: handler=%p len=%d ea=%02X op=%04X\n",
										di, (void*)block->insns[di].handler,
										block->insns[di].length,
										block->insns[di].ea_info,
										block->insns[di].operand);
							}
						}
						goto jit_block_done;
					}

					RunThunk(block->native_entry);
				jit_block_done:;
				}
				else
				{
					// Temporary measurement (VCC_COUNT_HANDLERS): rank
					// handlers by interpreter-path execution count to
					// steer the JIT inline set. Dumped at exit.
					static int count_handlers = -1;
					if (count_handlers == -1)
						count_handlers = std::getenv("VCC_COUNT_HANDLERS") != nullptr;
					if (count_handlers)
						CountBlockHandlers(*block);

					// Tiering: runtime-recorded blocks earn a thunk
					// once hot. This execution stays interpreted; the
					// thunk serves the next hit. Lookup returns const
					// because readers shouldn't mutate blocks; the
					// dispatch loop owns the tiering state.
					constexpr uint8_t kJitHotThreshold = 16;
					static const bool kLazyEmit = std::getenv("VCC_NO_LAZY") == nullptr;
					CachedBlock* wb = const_cast<CachedBlock*>(block);
					if (kLazyEmit && wb->exec_count < kJitHotThreshold &&
					    ++wb->exec_count == kJitHotThreshold)
					{
						wb->native_entry = BlockJit::EmitBlock(*wb);
						wb->pure_thunk = wb->native_entry && BlockJit::EmitBlockWasPure();
						if (wb->native_entry == nullptr)
						{
							// Arena full? Reclaim: drop every thunk,
							// reset the arena, and let hot blocks
							// re-earn their slots. (A disabled or
							// absent JIT reports arena_size 0 and
							// never gets here with a full arena.)
							const auto js = BlockJit::GetStats();
							if (js.arena_size != 0 &&
							    js.arena_used + (js.arena_size / 16) > js.arena_size)
							{
								blockCache.ClearAllNativeEntries();
								BlockJit::Reset();
								++gJitArenaFlushes;
								wb->native_entry = BlockJit::EmitBlock(*wb);
								wb->pure_thunk = wb->native_entry && BlockJit::EmitBlockWasPure();
							}
						}
						if (wb->native_entry)
						{
							++gJitBlockRuns;
							if (const auto runner = BlockJit::GetThunkRunner())
								runner(wb->native_entry);
							else
								wb->native_entry();
							if (JS_Ramp_Clock < 0xFFFF)
								JS_Ramp_Clock += CycleCounter - PrevCycleCount;
							PrevCycleCount = CycleCounter;
							if (HaltedInsPending)
								goto debugger_path;
							continue;
						}
					}

					ReplayBlock(block, INT_MAX);
				}

				if (JS_Ramp_Clock < 0xFFFF)
					JS_Ramp_Clock += CycleCounter - PrevCycleCount;
				PrevCycleCount = CycleCounter;

				if (HaltedInsPending)
					goto debugger_path;
				continue;
			}

			// Known block, insufficient budget: replay its decoded
			// instructions until the budget runs out. This is exactly
			// what the single-step path below would execute, minus the
			// recording machinery - important for superblocks, whose
			// larger total_cycles fail the budget check more often near
			// slice boundaries. The stop PC lands on an instruction
			// boundary; if that address is hot, a suffix block records
			// there through the normal path on a later visit.
			if (block)
			{
				if (gBudgetStats)
				{
					++gDispOver;
					gDispOverCycles += block->total_cycles;
					gDispOverRemaining += (remaining > 0) ? remaining : 0;
				}
				if (blockCache.IsRecording())
					blockCache.EndRecord(PC_REG, CycleCounter);

				ReplayBlock(block, stepping && gLineSeenAt < gCycleFor ? gLineSeenAt : gCycleFor);

				if (JS_Ramp_Clock < 0xFFFF)
					JS_Ramp_Clock += CycleCounter - PrevCycleCount;
				PrevCycleCount = CycleCounter;
				if (HaltedInsPending)
					goto debugger_path;
				continue;
			}

			// No cached block: single-step and record.
			if (gBudgetStats) ++gDispUnknown;
			if (!blockCache.IsRecording())
			{
				blockCache.BeginRecord(PC_REG);
				blockCache.SetCycleStart(CycleCounter);
			}

			blockCache.RecordSingleStep();
			uint16_t insn_pc = PC_REG;
			unsigned char opcode = MemFetch8(insn_pc); // peek, don't consume
			// Taken-direction traces: every short branch (0x20 BRA
			// through 0x2F) is "guardable" - it never ends a recording.
			// Observed NOT-taken it guards the fall-through; observed
			// TAKEN the trace FOLLOWS the branch (a taken_mask bit
			// records the direction), which is what lets hot loops
			// unroll into a single block. Replay (interpreter and thunk
			// alike) exits a block early whenever a guard's runtime
			// outcome diverges from its recorded direction.
			static const bool no_trace = std::getenv("VCC_NO_TRACE") != nullptr;
			// Taken-direction tracing (following taken branches to
			// unroll loops) is ON by default. It measured as a loss
			// until two hidden taxes fell: recordings now survive
			// slice boundaries (RebaseCycles) instead of being
			// cancelled at ~50% odds, and the budget checks carry
			// kBudgetSlack so large trace blocks run as thunks near
			// slice ends instead of falling to interpreter replay.
			// With those fixed, interleaved A/B on the compiled-C
			// sieve measures ~14% FOR traces. VCC_NO_TAKEN=1 disables
			// for A/B runs.
			static const bool trace_taken = std::getenv("VCC_NO_TAKEN") == nullptr;
			const bool is_guardable = !no_trace &&
				(opcode >= (trace_taken ? 0x20 : 0x21)) && opcode <= 0x2F;
			bool is_terminator = IsBlockTerminator(insn_pc, opcode) && !is_guardable;
			uint16_t expected_next_pc = (uint16_t)(insn_pc + GetInstructionLengthAt(insn_pc));
			gEndBlockHere = false;
			LogPcDiag(insn_pc);
			PC_REG = insn_pc + 1;
			JmpVec1[opcode](nullptr);
			// An instruction that wrote over cached code ends the block:
			// anything decoded after it must be re-decoded post-write
			// (self-modifying sequences like DECB's CHRGET). So does one
			// that cut the slice: it may have scheduled an interrupt the
			// rest of the block would run past.
			if (gEndBlockHere)
				is_terminator = true;

			if (blockCache.IsRecording())
			{
				// A non-terminating instruction in a recording must fall through
				// to its statically decoded next PC. If it does not, some hidden
				// control flow or decode-table mismatch exists; drop the recording
				// rather than caching a block that cannot be replayed safely.
				// Exception: a guardable branch observed at its (verified)
				// taken target continues the trace with a taken_mask bit.
				bool taken_guard = false;
				if (!is_terminator && PC_REG != expected_next_pc)
				{
					// Short branch handlers can only produce fall-through
					// or their taken target, so a diverging guardable
					// branch IS a taken branch. With taken-tracing off,
					// it closes the block as its final instruction.
					if (is_guardable && trace_taken)
						taken_guard = true;
					else if (is_guardable)
						is_terminator = true;
					else
					{
						blockCache.CancelRecord();
						continue;
					}
				}

				if (!blockCache.RecordInstruction(PC_REG, CycleCounter, taken_guard))
				{
					// Max block size reached
				}
				else if (is_terminator)
				{
					blockCache.EndRecord(PC_REG, CycleCounter);
				}
			}
		}

		if (JS_Ramp_Clock < 0xFFFF) {
			JS_Ramp_Clock += CycleCounter-PrevCycleCount;
		}
		PrevCycleCount = CycleCounter;

		if (HaltedInsPending)
			goto debugger_path;

	} // End fast instruction loop

	// Budget exhausted mid-recording: keep the recording alive across
	// the slice boundary (see BlockCache::RebaseCycles). Interrupts
	// delivered at the seam cancel through the dispatch loop's normal
	// interrupted-while-recording path.
	blockCache.RebaseCycles(CycleCounter);

	return(CycleFor-CycleCounter);

debugger_path:
	blockCache.CancelRecord();

	// Slow path: full debugger support
	while (CycleCounter < gCycleFor) {

		// CPU is halted.
		if (EmuState.Debugger.IsHalted())
		{
			return(CycleFor - CycleCounter);
		}

		// CPU is stepping.
		if (EmuState.Debugger.IsStepping())
		{
			StepIns(nullptr);
			EmuState.Debugger.Halt();
			return(CycleFor - CycleCounter);
		}

		IDEBUG(CheckBreakpoints(PC_REG));

		// Halted instruction pending.
		if (HaltedInsPending) {
			VCC::ApplyHaltpoints(false);
			StepIns(nullptr);
			VCC::ApplyHaltpoints(true);
			HaltedInsPending = 0;
			RecomputeChainBreak();
			return(CycleFor - CycleCounter);
		}

		LatchInterrupts();

		if (NMI())
			cpu_nmi();
		else if (FIRQ() && !CC(F))
			cpu_firq();
		else if (IRQ() && !CC(I))
			cpu_irq();

		// Any line ends SYNC, but only an unmasked interrupt ends CWAI
		// (delivery clears CwaiWaiting): keep waiting through a masked one.
		if (CwaiWaiting && !SyncWaiting)
		{
			SyncWaiting = 1;
			RecomputeChainBreak();
		}

		if (SyncWaiting == 1)
		{
			blockCache.CancelRecord();
			return 0;
		}

		// Any CPU Breakpoints set?
		if (!EmuState.Debugger.IsStepping() && !CPUBreakpoints.empty())
		{
			if(find(CPUBreakpoints.begin(), CPUBreakpoints.end(), pc.Reg) != CPUBreakpoints.end())
			{
				EmuState.Debugger.Halt();
				return(CycleFor - CycleCounter);
			}
		}

		// Is the execution trace enabled - but currently not running?
		if (EmuState.Debugger.IsTracingEnabled() && !EmuState.Debugger.IsTracing())
		{
			if (!CPUTraceTriggers.empty())
			{
				if (find(CPUTraceTriggers.begin(), CPUTraceTriggers.end(), pc.Reg) != CPUTraceTriggers.end())
				{
					EmuState.Debugger.TraceStart();
				}
			}
			else
			{
				EmuState.Debugger.TraceStart();
			}
		}

		// Trace is running.
		if (EmuState.Debugger.IsTracing())
		{
			EmuState.Debugger.TraceCaptureBefore(CycleCounter, HD6309GetState());
		}

		JmpVec1[MemFetch8(PC_REG++)](nullptr);

		if (EmuState.Debugger.IsTracing())
		{
			EmuState.Debugger.TraceCaptureAfter(CycleCounter, HD6309GetState());
		}

		if (JS_Ramp_Clock < 0xFFFF) {
			JS_Ramp_Clock += CycleCounter-PrevCycleCount;
		}
		PrevCycleCount = CycleCounter;

		// Debug-server commands (single step among them) run between
		// instructions, as in upstream's frame loop.
		if (VCC::IDebug::gDebugSession && VCC::gEmuCommand.Size())
			VCC::gEmuCommand.ExecuteNext();

	}//End While

	return(CycleFor - CycleCounter);
}

void Page_2(const DecodedInst* inst) //10
{
	if (inst)
	{
		assert(inst->length >= 2);

		// Block path enters with PC_REG at the end of the full prefixed
		// instruction. Rewind to the legacy operand position so the existing
		// page-2 handlers can consume their operands unchanged.
		PC_REG -= (inst->length - 2);
		JmpVec2[(unsigned char)inst->operand](nullptr);
	}
	else
	{
		JmpVec2[MemFetch8(PC_REG++)](nullptr); // Execute instruction pointed to by PC_REG
	}
}

void Page_3(const DecodedInst* inst) //11
{
	if (inst)
	{
		assert(inst->length >= 2);

		// Block path enters with PC_REG at the end of the full prefixed
		// instruction. Rewind to the legacy operand position so the existing
		// page-3 handlers can consume their operands unchanged.
		PC_REG -= (inst->length - 2);
		JmpVec3[(unsigned char)inst->operand](nullptr);
	}
	else
	{
		JmpVec3[MemFetch8(PC_REG++)](nullptr); // Execute instruction pointed to by PC_REG
	}
}

void cpu_firq()
{
	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptServicing(INT_FIRQ, CycleCounter, HD6309GetState());

	const unsigned short sPC_REG = PC_REG;
	if (CwaiWaiting)
	{
		// CWAI already stacked everything.
		CwaiWaiting = 0;
		CycleCounter += 7;
	}
	else if (md[FIRQMODE])	//6309
	{
		PushEntireState();
		CycleCounter += md[NATIVE6309] ? 21 : 19;
	}
	else
	{
		cc[E] = 0; // Turn E flag off
		MemWrite8(pc.B.lsb, --S_REG);
		MemWrite8(pc.B.msb, --S_REG);
		MemWrite8(getcc(), --S_REG);
		CycleCounter += 10;
	}
	cc[I] = 1;
	cc[F] = 1;
	RecomputeChainBreak();
	PC_REG = MemRead16(VFIRQ);
	IDEBUG(Call(PC_REG, sPC_REG, sPC_REG));

	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptExecuting(INT_FIRQ, CycleCounter, HD6309GetState());
}

void cpu_irq()
{
	// Temporary diagnostic (VCC_LOG_IRQ): delivery index, PC, and
	// intra-slice cycle position - to compare delivery points between
	// runs.
	static const bool log_irq = std::getenv("VCC_LOG_IRQ") != nullptr;
	if (log_irq)
	{
		static uint64_t irq_n = 0;
		fprintf(stderr, "I %llu %04X %d\n",
		        (unsigned long long)++irq_n, PC_REG, CycleCounter);
	}

	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptServicing(INT_IRQ, CycleCounter, HD6309GetState());

	const unsigned short sPC_REG = PC_REG;
	if (!CwaiWaiting)
	{
		PushEntireState();
		CycleCounter += md[NATIVE6309] ? 14 : 12;
	}
	CwaiWaiting = 0;
	CycleCounter += 7;
	PC_REG = MemRead16(VIRQ);
	IDEBUG(Call(PC_REG, sPC_REG, sPC_REG));
	cc[I] = 1;
	RecomputeChainBreak();

	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptExecuting(INT_IRQ, CycleCounter, HD6309GetState());
}

void cpu_nmi()
{
	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptServicing(INT_NMI, CycleCounter, HD6309GetState());

	const unsigned short sPC_REG = PC_REG;
	if (!CwaiWaiting)
	{
		PushEntireState();
		CycleCounter += md[NATIVE6309] ? 14 : 12;
	}
	CwaiWaiting = 0;
	CycleCounter += 7;
	cc[I] = 1;
	cc[F] = 1;
	RecomputeChainBreak();
	PC_REG = MemRead16(VNMI);
	IDEBUG(Call(PC_REG, sPC_REG, sPC_REG));

	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptExecuting(INT_NMI, CycleCounter, HD6309GetState());

	ClearNMI();
	RecomputeChainBreak();
}

//--- Pre-decoded EA calculators for the block execution path ---
// Each function computes the effective address for one indexed sub-mode.
// Parameters:
//   reg:     pointer to the index register (X, Y, U, or S)
//   operand: pre-decoded offset/address from DecodedInst
// All functions access CPU globals (CycleCounter, accumulators) directly.

#include "EAModes.h"

// Direct (non-indirect) modes
static unsigned short EA_Fn_PostInc1(unsigned short* reg, unsigned short operand)
{ unsigned short ea = *reg; (*reg)++; CycleCounter += NatEmuCycles21; return ea; }

static unsigned short EA_Fn_PostInc2(unsigned short* reg, unsigned short operand)
{ unsigned short ea = *reg; (*reg) += 2; CycleCounter += NatEmuCycles32; return ea; }

static unsigned short EA_Fn_PreDec1(unsigned short* reg, unsigned short operand)
{ (*reg)--; CycleCounter += NatEmuCycles21; return *reg; }

static unsigned short EA_Fn_PreDec2(unsigned short* reg, unsigned short operand)
{ (*reg) -= 2; CycleCounter += NatEmuCycles32; return *reg; }

static unsigned short EA_Fn_NoOffset(unsigned short* reg, unsigned short operand)
{ return *reg; }

static unsigned short EA_Fn_OffsetB(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed char)B_REG; }

static unsigned short EA_Fn_OffsetA(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed char)A_REG; }

static unsigned short EA_Fn_OffsetE(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed char)E_REG; }

static unsigned short EA_Fn_Offset8(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed char)(operand & 0xFF); }

static unsigned short EA_Fn_Offset16(unsigned short* reg, unsigned short operand)
{ CycleCounter += NatEmuCycles43; return *reg + operand; }

static unsigned short EA_Fn_OffsetF(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed char)F_REG; }

static unsigned short EA_Fn_OffsetD(unsigned short* reg, unsigned short operand)
{ CycleCounter += NatEmuCycles42; return *reg + D_REG; }

static unsigned short EA_Fn_PC8(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return operand; } // pre-computed at decode time

static unsigned short EA_Fn_PC16(unsigned short* reg, unsigned short operand)
{ CycleCounter += NatEmuCycles53; return operand; } // pre-computed at decode time

static unsigned short EA_Fn_OffsetW(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return *reg + W_REG; }

static unsigned short EA_Fn_5Bit(unsigned short* reg, unsigned short operand)
{ CycleCounter += 1; return *reg + (signed short)operand; }

static unsigned short EA_Fn_WNoOffset(unsigned short* reg, unsigned short operand)
{ return W_REG; }

static unsigned short EA_Fn_WOffset16(unsigned short* reg, unsigned short operand)
{ CycleCounter += 2; return W_REG + operand; }

static unsigned short EA_Fn_WPostInc(unsigned short* reg, unsigned short operand)
{ unsigned short ea = W_REG; W_REG += 2; CycleCounter += 1; return ea; }

static unsigned short EA_Fn_WPreDec(unsigned short* reg, unsigned short operand)
{ W_REG -= 2; CycleCounter += 1; return W_REG; }

// Indirect modes (dereference through MemRead16)
static unsigned short EA_Fn_IPostInc2(unsigned short* reg, unsigned short operand)
{ unsigned short ea = *reg; (*reg) += 2; CycleCounter += 6; return MemRead16(ea); }

static unsigned short EA_Fn_IIllegal(unsigned short* reg, unsigned short operand)
{ CycleCounter += 6; return 0; }

static unsigned short EA_Fn_IPreDec2(unsigned short* reg, unsigned short operand)
{ (*reg) -= 2; CycleCounter += 6; return MemRead16(*reg); }

static unsigned short EA_Fn_INoOffset(unsigned short* reg, unsigned short operand)
{ CycleCounter += 3; return MemRead16(*reg); }

static unsigned short EA_Fn_IOffsetB(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(*reg + (signed char)B_REG); }

static unsigned short EA_Fn_IOffsetA(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(*reg + (signed char)A_REG); }

static unsigned short EA_Fn_IOffsetE(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(*reg + (signed char)E_REG); }

static unsigned short EA_Fn_IOffset8(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(*reg + (signed char)(operand & 0xFF)); }

static unsigned short EA_Fn_IOffset16(unsigned short* reg, unsigned short operand)
{ CycleCounter += 7; return MemRead16(*reg + operand); }

static unsigned short EA_Fn_IOffsetF(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(*reg + (signed char)F_REG); }

static unsigned short EA_Fn_IOffsetD(unsigned short* reg, unsigned short operand)
{ CycleCounter += 7; return MemRead16(*reg + D_REG); }

static unsigned short EA_Fn_IPC8(unsigned short* reg, unsigned short operand)
{ CycleCounter += 4; return MemRead16(operand); } // pre-computed addr

static unsigned short EA_Fn_IPC16(unsigned short* reg, unsigned short operand)
{ CycleCounter += 8; return MemRead16(operand); } // pre-computed addr

static unsigned short EA_Fn_IOffsetW(unsigned short* reg, unsigned short operand)
{ CycleCounter += 7; return MemRead16(*reg + W_REG); }

static unsigned short EA_Fn_IWNoOffset(unsigned short* reg, unsigned short operand)
{ CycleCounter += 3; return MemRead16(W_REG); }

static unsigned short EA_Fn_IWOffset16(unsigned short* reg, unsigned short operand)
{ CycleCounter += 5; return MemRead16(W_REG + operand); }

static unsigned short EA_Fn_IWPostInc(unsigned short* reg, unsigned short operand)
{ unsigned short ea = MemRead16(W_REG); W_REG += 2; CycleCounter += 4; return ea; }

static unsigned short EA_Fn_IWPreDec(unsigned short* reg, unsigned short operand)
{ W_REG -= 2; CycleCounter += 4; return MemRead16(W_REG); }

static unsigned short EA_Fn_IExt(unsigned short* reg, unsigned short operand)
{ CycleCounter += NatEmuCycles54; return MemRead16(operand); }

// Dispatch table indexed by EAMode enum
static EACalcFunc EACalcTable[EA_MODE_COUNT] = {
    EA_Fn_PostInc1,     // EA_POST_INC1
    EA_Fn_PostInc2,     // EA_POST_INC2
    EA_Fn_PreDec1,      // EA_PRE_DEC1
    EA_Fn_PreDec2,      // EA_PRE_DEC2
    EA_Fn_NoOffset,     // EA_NO_OFFSET
    EA_Fn_OffsetB,      // EA_OFFSET_B
    EA_Fn_OffsetA,      // EA_OFFSET_A
    EA_Fn_OffsetE,      // EA_OFFSET_E
    EA_Fn_Offset8,      // EA_OFFSET_8
    EA_Fn_Offset16,     // EA_OFFSET_16
    EA_Fn_OffsetF,      // EA_OFFSET_F
    EA_Fn_OffsetD,      // EA_OFFSET_D
    EA_Fn_PC8,          // EA_PC_8
    EA_Fn_PC16,         // EA_PC_16
    EA_Fn_OffsetW,      // EA_OFFSET_W
    EA_Fn_5Bit,         // EA_5BIT
    EA_Fn_WNoOffset,    // EA_W_NO_OFFSET
    EA_Fn_WOffset16,    // EA_W_OFFSET_16
    EA_Fn_WPostInc,     // EA_W_POST_INC
    EA_Fn_WPreDec,      // EA_W_PRE_DEC
    EA_Fn_IPostInc2,    // EA_I_POST_INC2
    EA_Fn_IIllegal,     // EA_I_ILLEGAL
    EA_Fn_IPreDec2,     // EA_I_PRE_DEC2
    EA_Fn_INoOffset,    // EA_I_NO_OFFSET
    EA_Fn_IOffsetB,     // EA_I_OFFSET_B
    EA_Fn_IOffsetA,     // EA_I_OFFSET_A
    EA_Fn_IOffsetE,     // EA_I_OFFSET_E
    EA_Fn_IOffset8,     // EA_I_OFFSET_8
    EA_Fn_IOffset16,    // EA_I_OFFSET_16
    EA_Fn_IOffsetF,     // EA_I_OFFSET_F
    EA_Fn_IOffsetD,     // EA_I_OFFSET_D
    EA_Fn_IPC8,         // EA_I_PC_8
    EA_Fn_IPC16,        // EA_I_PC_16
    EA_Fn_IOffsetW,     // EA_I_OFFSET_W
    EA_Fn_IWNoOffset,   // EA_I_W_NO_OFFSET
    EA_Fn_IWOffset16,   // EA_I_W_OFFSET_16
    EA_Fn_IWPostInc,    // EA_I_W_POST_INC
    EA_Fn_IWPreDec,     // EA_I_W_PRE_DEC
    EA_Fn_IExt,         // EA_I_EXT
};

// Helper: compute EA from a pre-decoded DecodedInst (block execution path)
static inline unsigned short CalcEA_PreDecoded(const DecodedInst* inst)
{
    return EACalcTable[EA_MODE(inst->ea_info)](
        xfreg16[EA_REG(inst->ea_info) + 1],
        inst->operand);
}

static unsigned short CalculateEA(unsigned char postbyte)
{
	static unsigned short int ea = 0;
	static signed char byte = 0;
	static unsigned char Register;

	Register = ((postbyte >> 5) & 3) + 1;

	if (postbyte & 0x80)
	{
		switch (postbyte & 0x1F)
		{
		case 0: // Post inc by 1
			ea = (*xfreg16[Register]);
			(*xfreg16[Register])++;
			CycleCounter += NatEmuCycles21;
			break;

		case 1: // post in by 2
			ea = (*xfreg16[Register]);
			(*xfreg16[Register]) += 2;
			CycleCounter += NatEmuCycles32;
			break;

		case 2: // pre dec by 1
			(*xfreg16[Register]) -= 1;
			ea = (*xfreg16[Register]);
			CycleCounter += NatEmuCycles21;
			break;

		case 3: // pre dec by 2
			(*xfreg16[Register]) -= 2;
			ea = (*xfreg16[Register]);
			CycleCounter += NatEmuCycles32;
			break;

		case 4: // no offset
			ea = (*xfreg16[Register]);
			break;

		case 5: // B reg offset
			ea = (*xfreg16[Register]) + ((signed char)B_REG);
			CycleCounter += 1;
			break;

		case 6: // A reg offset
			ea = (*xfreg16[Register]) + ((signed char)A_REG);
			CycleCounter += 1;
			break;

		case 7: // E reg offset 
			ea = (*xfreg16[Register]) + ((signed char)E_REG);
			CycleCounter += 1;
			break;

		case 8: // 8 bit offset
			ea = (*xfreg16[Register]) + (signed char)MemFetch8(PC_REG++);
			CycleCounter += 1;
			break;

		case 9: // 16 bit offset
			ea = (*xfreg16[Register]) + IMMADDRESS(PC_REG);
			CycleCounter += NatEmuCycles43;
			PC_REG += 2;
			break;

		case 10: // F reg offset
			ea = (*xfreg16[Register]) + ((signed char)F_REG);
			CycleCounter += 1;
			break;

		case 11: // D reg offset 
			ea = (*xfreg16[Register]) + D_REG; //Changed to unsigned 03/14/2005 NG Was signed
			CycleCounter += NatEmuCycles42;
			break;

		case 12: // 8 bit PC relative
			ea = (signed short)PC_REG + (signed char)MemRead8(PC_REG) + 1;
			CycleCounter += 1;
			PC_REG++;
			break;

		case 13: // 16 bit PC relative
			ea = PC_REG + IMMADDRESS(PC_REG) + 2;
			CycleCounter += NatEmuCycles53;
			PC_REG += 2;
			break;

		case 14: // W reg offset
			ea = (*xfreg16[Register]) + W_REG;
			CycleCounter += 4;
			break;

		case 15: // W reg
			byte = (postbyte >> 5) & 3;
			switch (byte)
			{
			case 0: // No offset from W reg
				ea = W_REG;
				break;
			case 1: // 16 bit offset from W reg
				ea = W_REG + IMMADDRESS(PC_REG);
				PC_REG += 2;
				CycleCounter += 2;
				break;
			case 2: // Post inc by 2 from W reg
				ea = W_REG;
				W_REG += 2;
				CycleCounter += 1;
				break;
			case 3: // Pre dec by 2 from W reg
				W_REG -= 2;
				ea = W_REG;
				CycleCounter += 1;
				break;
			}
			break;

		case 16: // W reg
			byte = (postbyte >> 5) & 3;
			switch (byte)
			{
			case 0: // Indirect no offset from W reg
				ea = MemRead16(W_REG);
				CycleCounter += 3;
				break;
			case 1: // Indirect 16 bit offset from W reg
				ea = MemRead16(W_REG + IMMADDRESS(PC_REG));
				PC_REG += 2;
				CycleCounter += 5;
				break;
			case 2: // Indirect post inc by 2 from W reg
				ea = MemRead16(W_REG);
				W_REG += 2;
				CycleCounter += 4;
				break;
			case 3: // Indirect pre dec by 2 from W reg
				W_REG -= 2;
				ea = MemRead16(W_REG);
				CycleCounter += 4;
				break;
			}
			break;

		case 17: // Indirect post inc by 2 
			ea = (*xfreg16[Register]);
			(*xfreg16[Register]) += 2;
			ea = MemRead16(ea);
			CycleCounter += 6;
			break;

		case 18: // possibly illegal instruction
			CycleCounter += 6;
			break;

		case 19: // Indirect pre dec by 2
			(*xfreg16[Register]) -= 2;
			ea = (*xfreg16[Register]);
			ea = MemRead16(ea);
			CycleCounter += 6;
			break;

		case 20: // Indirect no offset 
			ea = (*xfreg16[Register]);
			ea = MemRead16(ea);
			CycleCounter += 3;
			break;

		case 21: // Indirect B reg offset
			ea = (*xfreg16[Register]) + ((signed char)B_REG);
			ea = MemRead16(ea);
			CycleCounter += 4;
			break;

		case 22: // indirect A reg offset
			ea = (*xfreg16[Register]) + ((signed char)A_REG);
			ea = MemRead16(ea);
			CycleCounter += 4;
			break;

		case 23: // indirect E reg offset
			ea = (*xfreg16[Register]) + ((signed char)E_REG);
			ea = MemRead16(ea);
			CycleCounter += 4;
			break;

		case 24: // indirect 8 bit offset
			ea = (*xfreg16[Register]) + (signed char)MemFetch8(PC_REG++);
			ea = MemRead16(ea);
			CycleCounter += 4;
			break;

		case 25: // indirect 16 bit offset
			ea = (*xfreg16[Register]) + IMMADDRESS(PC_REG);
			ea = MemRead16(ea);
			CycleCounter += 7;
			PC_REG += 2;
			break;

		case 26: // indirect F reg offset
			ea = (*xfreg16[Register]) + ((signed char)F_REG);
			ea = MemRead16(ea);
			CycleCounter += 4;
			break;

		case 27: // indirect D reg offset
			ea = (*xfreg16[Register]) + D_REG;
			ea = MemRead16(ea);
			CycleCounter += 7;
			break;

		case 28: // indirect 8 bit PC relative
			ea = (signed short)PC_REG + (signed char)MemRead8(PC_REG) + 1;
			ea = MemRead16(ea);
			CycleCounter += 4;
			PC_REG++;
			break;

		case 29: //indirect 16 bit PC relative
			ea = PC_REG + IMMADDRESS(PC_REG) + 2;
			ea = MemRead16(ea);
			CycleCounter += 8;
			PC_REG += 2;
			break;

		case 30: // indirect W reg offset
			ea = (*xfreg16[Register]) + W_REG;
			ea = MemRead16(ea);
			CycleCounter += 7;
			break;

		case 31: // extended indirect
			ea = IMMADDRESS(PC_REG);
			ea = MemRead16(ea);
			CycleCounter += NatEmuCycles54;
			PC_REG += 2;
			break;

		} //END Switch
	}
	else // 5 bit offset
	{
		byte = (postbyte & 31);
		byte = (byte << 3);
		byte = byte / 8;
		ea = *xfreg16[Register] + byte; //Was signed
		CycleCounter += 1;
	}
	return ea;
}

void setcc (unsigned char bincc)
{
	unsigned char bit;
	ccbits = bincc;
	for (bit=0;bit<=7;bit++)
		cc[bit]=!!(bincc & (1<<bit));
	// The F/I masks may just have changed: a pending line can become
	// deliverable (ANDCC/RTI/CWAI unmask), and a native chain must see
	// that through ChainBreak or delivery waits for the next budget
	// bail - a whole scanline burst in the worst case.
	RecomputeChainBreak();
}

unsigned char getcc()
{
	unsigned char bincc=0,bit=0;
	for (bit=0;bit<=7;bit++)
		if (cc[bit])
			bincc=bincc | (1<<bit);
		return bincc;
}

void setmd (unsigned char binmd)
{
	unsigned char bit;
	for (bit=0;bit<=1;bit++)
		md[bit]=!!(binmd & (1<<bit));

	for(short i = 0 ; i < 25 ; i++)
	{
		*NatEmuCycles[i] = InsCycles[md[NATIVE6309]][i];
	}
	return;
}

unsigned char getmd()
{
	unsigned char binmd=0,bit=0;
	for (bit=6;bit<=7;bit++)
		if (md[bit])
			binmd=binmd | (1<<bit);
		return binmd;
}
	
void HD6309AssertInterupt(InterruptSource src, Interrupt interrupt)
{
	assert(src >= IS_NMI && src < IS_MAX);
	assert(interrupt >= INT_IRQ && interrupt <= INT_NMI);

	if (!(InterruptLineOR & Bit(interrupt)))
		SeeLineLater();
	InterruptLine[src] |= Bit(interrupt);
	InterruptLineOR |= Bit(interrupt);
	if (InterruptDeliverable())
		gEndBlockHere = true;
	RecomputeChainBreak();
	if (SyncWaiting || interrupt == INT_NMI)
		LatchInterrupts();
	if (SyncWaiting)
		ChargeWake();
	SyncWaiting = 0;
	RecomputeChainBreak();

	if (EmuState.Debugger.IsTracing())
		EmuState.Debugger.TraceCaptureInterruptRequest(interrupt, CycleCounter, HD6309GetState());
}

void HD6309DeAssertInterupt(InterruptSource src, Interrupt interrupt)
{
	assert(src >= IS_NMI && src < IS_MAX);
	assert(interrupt >= INT_IRQ && interrupt <= INT_NMI);

	InterruptLine[src] &= BitMask(interrupt);
	RecomputeInterruptOR();
	RecomputeChainBreak();
}

void InvalidInsHandler(const DecodedInst* inst)
{	
	md[ILLEGAL]=1;
	mdbits=getmd();
	ErrorVector(nullptr);
	return;
}

void DivbyZero(const DecodedInst* inst)
{
	md[ZERODIV]=1;
	mdbits=getmd();
	ErrorVector(nullptr);
	return;
}

void ErrorVector(const DecodedInst* inst)
{
	cc[E]=1;
	MemWrite8( pc.B.lsb,--S_REG);
	MemWrite8( pc.B.msb,--S_REG);
	MemWrite8( u.B.lsb,--S_REG);
	MemWrite8( u.B.msb,--S_REG);
	MemWrite8( y.B.lsb,--S_REG);
	MemWrite8( y.B.msb,--S_REG);
	MemWrite8( x.B.lsb,--S_REG);
	MemWrite8( x.B.msb,--S_REG);
	MemWrite8( dp.B.msb,--S_REG);
	if (md[NATIVE6309])
	{
		MemWrite8((F_REG),--S_REG);
		MemWrite8((E_REG),--S_REG);
		CycleCounter+=2;
	}
	MemWrite8(B_REG,--S_REG);
	MemWrite8(A_REG,--S_REG);
	MemWrite8(getcc(),--S_REG);
	PC_REG=MemRead16(VTRAP);
	CycleCounter+=(12 + NatEmuCycles54);	//One for each byte +overhead? Guessing from PSHS
	return;
}

unsigned char GetSorceReg(unsigned char Tmp)
{
	unsigned char Source=(Tmp>>4);
	unsigned char Dest= Tmp & 15;

	if ( (Source & 8) == (Dest & 8) ) //like size registers
		return Source;
return 0;
}

void HD6309ForcePC(unsigned short NewPC)
{
	ClearInterrupts();
	PC_REG=NewPC;
	SyncWaiting=0;
	CwaiWaiting=0;
	WakeCycles=0;
	return;
}

/*****************************************************************
* 32 bit memory handling routines                                *
*****************************************************************/

unsigned int MemRead32(unsigned short addr)
{
	return (MemRead16(addr) << 16 | MemRead16(addr + 2));
}

void MemWrite32(unsigned int data, unsigned short addr)
{
	MemWrite16(data >> 16, addr);
	MemWrite16(data & 0xFFFF, addr + 2);
	return;
}
