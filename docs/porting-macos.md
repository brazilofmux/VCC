# Porting VCC off Windows (macOS / Linux)

Assessment written 2026-08-18 on Kagura (x86-64 Linux) after the last local
Windows dev box was decommissioned; revised the same day on the Macbook
after surveying the sibling DBT projects (see "Prior art" below). Windows
binaries are still produced by GitHub Actions (`BuildAll.bat`), but there
is no local machine that can run them natively. The daily driver is an
Apple Silicon Macbook, and that is the port target: **native arm64**. No
x86 translation layer (Rosetta, Wine) is part of the plan of record.

**Bottom line: this is a shell port, not a redevelopment — and the JIT is
a backend port, not a redesign.** Roughly 35–40k of the ~55k lines in root
+ `libcommon/` are portable C++, and that portable core is where all of
this fork's performance work lives (block cache, threaded interpreter,
decoded instructions, event heap, Level-1/2 JIT infrastructure, ROM
analyzer/database). The Windows-specific surface is concentrated and
enumerable, the two hardest refactors — display and cartridge-loading
abstractions — were already done upstream, and the arm64 emitter that
first read as "the one real architecture problem" turns out to be mostly
solved by donor code in sibling repos on this machine.

## What is already portable

- CPU cores: `hd6309.cpp` (no `windows.h` at all), `mc6809.cpp` (include is
  inert), plus `BlockCache.h`, `BlockDecoder.h`, `DecodedInst.h`,
  `EventHeap.h`, `OpDecoder.cpp`, `OpCodeTables.cpp`.
- Chipset: `tcc1014mmu.cpp`, `tcc1014graphics.cpp`, `tcc1014registers.cpp`,
  `mc6821.cpp`, `coco3.cpp`, `iobus.cpp`. These include `windows.h` (mostly
  via `defines.h`) but actual Win32 usage is ~9 `MessageBox` calls total
  (8 of them in `coco3.cpp`) — verified by grepping for real API calls,
  not includes.
- `libcommon/` (bus/devices/util), including `RomAnalyzer`, `RomDatabase`,
  `RomBlockStore`.
- Display seam: `IDisplay.h` abstraction with an OpenGL renderer
  (`OpenGL.cpp`, Craig Allsop, 2025) plus `DisplayNone.h` / `DisplayNull.h`
  headless stubs.
- Cartridge seam: `libcommon/src/bus/cartridge_loader.cpp` and the cartridge
  interface — `pakinterface.cpp` no longer calls `LoadLibrary` directly.

## The Windows-bound surface (~7.3k lines of shell + cart-module dialogs)

| Area | Files | Replacement |
|---|---|---|
| Message loop, menus, dialogs | `Vcc.cpp`, `config.cpp`, `Vcc.rc`, `keyboardEdit.cpp` | SDL event loop; drive config from `vcc.ini` + `CommandLine.cpp`; defer GUI config |
| Audio | `Audio.cpp` (DirectSound, ~300 lines of real API use) | SDL audio |
| Timing | `throttle.cpp` (QueryPerformanceCounter, `Sleep`) | `std::chrono` + `std::this_thread::sleep_for` — trivial |
| Threading | `_beginthreadex` in `Vcc.cpp` | `std::thread` |
| Video | `DirectDrawInterface.cpp`, `DirectX.cpp` | Drop; host the existing OpenGL renderer in an SDL window |
| Input | `keyboard.cpp` raw input, `joystickinput.cpp` | SDL keyboard/joystick events |
| Config storage | `GetPrivateProfile*` INI calls | Small shim over the same `.ini` format so existing configs carry over |
| Cart modules as DLLs | `FD502/`, `mpi/`, `HardDisk/`, `sdc/`, `becker/`, `acia/`, `GMC/`, `orch90/`, `Ramdisk/`, `SuperIDE/` (~10k lines, much of it config dialogs) | Statically link behind the existing cartridge interface (or `dlopen`); replace dialogs with ini settings |
| Build system | `Vcc.sln` / `.vcxproj` | CMake alongside; keep MSBuild files untouched so `BuildAll.bat` CI keeps working |

## The Level-1/2 JIT: retire the x86 backend, port to arm64

`BlockJit.cpp` emits x86 machine code and deliberately leans on x86 flag
semantics (V captured from `inc`/`dec`/`neg`/`shl`, C from CF after
`neg`/`shl`/`shr`/`sar`, N/Z from SF/ZF after `test al,al`). Two
corrections to the original assessment:

- **The x86 backend is ILP32-only, on every OS.** Every helper bakes
  `(uint32_t)(uintptr_t)addr` into disp32 absolute forms, and the
  `mod=00, r/m=101` encoding used throughout *changes meaning* in 64-bit
  mode (it becomes RIP-relative); the `A0`/`A2` moffs forms and
  `push imm32` __cdecl frames are 32-bit idioms too. There is no "audit
  it for 64-bit and keep it alive on Intel" option — the emitter lives
  and dies with `Win32|x86` builds. On any 64-bit target the forward
  path is a new backend.
- **The valuable parts of `BlockJit.cpp` are target-independent** and
  carry over unchanged: the cc[] liveness/DSE pass
  (`AnalyzeFlagLiveness`, `InlinedHandlerWritesMask`), PC-write
  skipping, the inline-vs-call policy in `EmitBlock`, and the stats.
  What is x86-specific is ~30 tiny byte-writer primitives and the per-op
  emitters that sequence them. Split a backend interface at that seam
  and the level-2 logic ports as-is.

Gate the tiers behind arch/platform `#if`s and make "interpreter + block
cache only" a first-class configuration. That configuration alone is
already overkill for a 2.88 MHz 6309 on an M-series core — the arm64
backend is about craft and headroom, not necessity.

## Prior art: most of the arm64 backend exists in sibling repos

Three sibling projects are built and running as native arm64 Mach-O
binaries on the Macbook, and among them they solve every hard problem the
arm64 backend faces:

| Donor | What to take |
|---|---|
| `~/z80/dbt/emit_a64.h` (1.2k lines) | Complete self-contained AArch64 encoder: MOVZ/MOVK immediate materialization, logical-immediate encoder, LDRB/STRB with imm and register offsets, ANDS/SUBS/CSET, BFI/UBFX, B/BL/BLR emission with patch-up. Plain-C static-inline, no dependencies, already "lifted from `~/riscv/dbt`" by design — it is meant to travel. Drop in verbatim; replaces every `Emit*` byte-writer. |
| `~/z80/dbt/dbt.h` (W^X block) | The macOS JIT-memory machinery as a three-liner: `MAP_JIT` mmap flags, `pthread_jit_write_protect_np` bracketing via `dbt_jit_writable_begin/end`, `#ifdef` fallback for Linux/Intel. Replaces `VirtualAlloc`. |
| `~/z80/dbt/dbt_a64.c` | Icache discipline (`__builtin___clear_cache` after emission, per-site 4-byte flushes when patching link sites — mandatory on ARM, unlike x86); register-pinning convention (X19 = CPU state, X20 = guest mem, X21 = block cache, X24 = aux tables) entered through a small emitted trampoline; `emit_alu_inline`'s `fmask`-driven flag DSE — the same liveness idea as our `flag_mask` — with the identities the 6309 will need when inlining extends to ADD/ADC/SUB/CMP: H from bit 4 of `a^b^res`, V from the sign-xor formula, C from bit 8 of the widened result. |
| `~/z80/dbt/dbt_common.c` | The `-V` shadow-verify harness: run each JIT block on the real CPU, step a shadow copy through the reference interpreter by the same instruction count, compare full register state + memory, dump a focused divergence report. The validation harness for a fresh emitter. |
| `~/riscv/dbt` | Same encoder lineage proven on a second guest ISA; performance reference. |
| `~/slow-32` (tools/dbt, selfhost/stage08) | Third DBT on the same conventions, plus an arm64 cross compiler whose generated code matches gcc's hot-path speed to three significant digits — evidence the codegen idioms are mature. |

Performance context: on this hardware the riscv DBT runs at ~9.3 BIPS and
the z80 at ~4 BIPS — the Z80's flag bits and internal state (X/Y flags,
memptr, q) are expensive to model, and the 6809/6309's much cleaner flag
model should land nearer the riscv end. Any of these numbers is thousands
of times a 2.88 MHz guest; the status-bar effective-MHz readout is the
scoreboard.

VCC is actually *easier* than the Z80 donor in one respect: cc[] is
already unpacked bytes, so there is no packed-F assembly step — each live
flag is one CSET (or computed bit) plus a STRB, and "C preserved" ops
(INC/DEC) need no flag-preservation gymnastics: just don't store cc[0].

### Prerequisite refactor (portable — do it during the headless stage)

x86-32 addressed `hd6309.cpp`'s scattered statics via disp32 absolute
forms for free; on arm64 each separate address is a 4-instruction
MOVZ/MOVK materialization. Gather the CPU state the JIT touches (PC,
A/B/D, X/Y/U/S, dp, cc[8], CycleCounter, the NatEmuCycles* bytes) into
one contiguous struct and pin a callee-saved register (x19) at its base —
every access becomes one `ldrb`/`strb`/`ldrh`/`strh [x19, #imm]`.
`BlockJit::CpuAddrs` already collects exactly these addresses at Init;
the change is making them contiguous. Pure portable C++ with no Windows
dependency, and the x86 backend reads the addresses through `CpuAddrs`
regardless of layout, so CI stays green while it lands.

### Shape of the arm64 backend

- Level-1 trampoline per instruction: STRH the baked post-insn PC,
  MOVZ/MOVK `&insn` into x0, BLR the handler. Handler calls go through
  MOVZ/MOVK + BLR because a `MAP_JIT` arena won't reliably sit within
  BL's ±128 MB of the text segment. Each block thunk gets a real frame
  (`stp x29, x30`) since it calls out; AAPCS64 args in w0/w1 replace the
  push / `add esp` dance. Days of work with the encoder dropped in, not
  a project.
- Level-2: port the ~15 inline emitters onto `emit_a64.h`, driven by the
  existing liveness masks. Where x86 gave us flags for free (`inc m8`
  setting OF on 0x7F→0x80), arm64 computes the bit explicitly or uses
  the donor identities — the DSE pass already minimizes how often that
  happens.
- Validation: adopt a z80-style shadow-verify lockstep mode alongside
  the existing smoke tests. Blocks whose handlers touch I/O need the
  same escape the donor uses (fall back to the interpreter path), which
  is an escape VCC's block model already has.
- If the app is ever signed/notarized, the hardened runtime needs the
  `com.apple.security.cs.allow-jit` entitlement; plain local builds
  (like the three donors) do not.

## Recommended staging

1. **Headless first:** get root + `libcommon` compiling with clang/CMake
   using `DisplayNull`, no audio, no carts. This flushes out `defines.h`,
   the stray `MessageBox` calls (route through a small host-services
   header), and MSVC-isms. Fold in the CPU-state struct refactor above
   while this code is being touched. Doable on the Mac itself.
2. **Carts** *(done, headless-first)*: MPI + FD502 + HardDisk build as
   dlopen-able shared libraries behind the existing LoadLibrary seam —
   truer to the DLL architecture than static linking, and MPI's slot
   loading works unchanged. `vcc-headless` boots NitrOS-9/6309 Level 2
   and Basic09 from the Hatsuhara vcc.ini via a scripted keyboard.
   Remaining modules (sdc, becker, GMC, orch90, acia, Ramdisk,
   SuperIDE) follow the same pattern; becker needs its winsock code
   ported to BSD sockets.
3. **SDL shell** *(done)*: `vcc-sdl` - an SDL2 window streaming the
   GIME renderer's 640x480 XRGB8888 surface, a character-level
   host-keyboard-to-CoCo-matrix mapping (shift synthesized or
   suppressed per the CoCo layout), SDL audio fed from the core's
   per-frame sample buffer, a 60 fps pacer with F8 turbo, and a
   self-screenshot hook (F12 / VCC_SHOT_FILE) that doubles as the
   automated visual test. Machine bootstrap is shared with
   vcc-headless in shell/machine.cpp; the same vcc.ini drives both.
4. **arm64 JIT backend:** drop in `emit_a64.h`, split the backend seam in
   `BlockJit.cpp`, emit level-1 trampolines, then port the level-2
   inline emitters; bring up shadow-verify before trusting either.
5. **Beyond** *(block linking done; Abrash arc 2026-08-18)*: profile-
   driven overhead removal roughly doubled both benchmark workloads
   (NitrOS-9 boot+idle 2513x -> ~4900x realtime, DECB busy-poll 830x ->
   ~1540x): CPUCycle slice-loop thinning + LTO, demand-driven pak
   heartbeat (PakHsyncDemand module export - the idle FDC tick chain was
   22% of wall), one CPU burst per scanline when no hsync IRQ is armed,
   an interrupt quiet-gate in the dispatch loop, block linking through a
   shared chain stub (indirect via the live cache slot, so invalidation
   severs links for free; operands live in Hd6309State so the stub runs
   base-relative), and the indexed inline family unblocked (its
   writes-masks were missing, which had also hidden a W1-clobber bug in
   the indexed store emitters and a purity-flag gap - found by rank
   bisection + VCC_VERIFY_PURE). Diagnostics added along the way:
   VCC_PAK_STATS, VCC_CYCLE_STATS, VCC_NO_LINK, chain:N in the stats
   line. Next levers: registerized block state across chains (the chain
   stub is now the hottest single PC cluster), trace formation /
   superblocks, and the CPUCycle metronome floor.

   *Registerized-state arc (same day):* DECB 1540x -> ~1950x (+27%),
   OS-9 ~5150x. (1) Stub diet: the five bail flags packed into one
   zero-padded quadword in Hd6309State (one 64-bit load), generation
   mirrored into cpu_state, CachedBlock alignas(256) so slot indexing
   is a shift, chain counter behind VCC_JIT_STATS. (2) The chain
   register convention, established by an emitted runner the
   dispatcher enters thunks through (BlockJit::GetThunkRunner; x86 and
   null backends return null): w21 = CycleCounter (every cycle-add is
   now one instruction; handler call sites spill/reload around the
   BLR), w22 = CycleFor, x23 = &cpu_state, x24 = slot base - the stub
   runs with zero materializations and register-compare budget checks,
   and thunk prologues load x19 from x23. Negative result, reverted:
   passing the exit PC in w15 to skip the stub's PC load measured as
   noise - the load hides behind branch resolution. Thunk bodies are
   now ~5% of wall; hop FREQUENCY is the cost, so the next real lever
   is superblock traces (record through predictable branches with
   guard exits), then the dispatcher-entry and metronome floors.

   *Superblock arc (same day):* DECB ~2105x, OS-9 ~5165x (+8%).
   Conditional short branches observed not-taken become mid-block
   guards; blocks stay contiguous; the arm64 emitter inlines guards
   with exit snippets that leave through the chain stub; the x86
   backend refuses guarded blocks (replay covers them); RomAnalyzer
   extends prebuilt blocks the same way; MAX_BLOCK_INSNS 14. Two
   fixes the benchmarks demanded: superblock subsumption in
   FinishRecord (a taken-guard re-record is a prefix of the cached
   superblock - keep the longer form and its thunk, else MMU-driven
   re-records flush thunks on every bias flip) and partial replay on
   budget misses (identical instruction stream and timing as the old
   single-step fallback, minus the recording machinery - without it
   longer blocks made slice tails MORE expensive and superblocks were
   a wash). Honest residue: loop-bottom branches are TAKEN, so hot
   loops still hop once per iteration - absorbing them needs
   taken-direction traces (non-contiguous blocks, multi-range
   invalidation), a full arc of its own.

   *Taken-trace arc (same day):* the full machinery landed - taken
   branches recorded via a per-block taken_mask, mask-following
   decode/validate, per-range reverse-map maintenance, guard emission
   for both directions with loop back-edge interrupt bounds - but it
   ships DEFAULT-OFF (VCC_TRACE_TAKEN=1 to experiment): loop unrolling
   measured as a net LOSS here because trace blocks overlap staggered
   entry points and the write-invalidation map holds one owner per
   address. An eager kill-the-previous-claimant invariant was correct
   but dismantled the prepopulated ROM fabric (Microsoft deliberately
   overlapped instruction decodings in the ROM to save space, so dense
   overlap is a design fact, not an accident). What the arc left
   behind PERMANENTLY: three real correctness fixes found by write-
   stream and per-instruction differential tracing - (1) ReplayBlock
   stops when the block's own generation changes mid-run (a block can
   contain a write to its own later bytes: DECB's CHRGET rewrites its
   LDA operand, latent in the fall-only design on page crossings),
   (2) the recorder ends a recording after any instruction that
   invalidated cached code, restoring the write-then-execute split,
   (3) owner-aware reverse-map bookkeeping (a trace block's secondary
   ranges were claimed under the RANGE start, not the block start,
   silently orphaning their invalidation). The hole this
   left - a write invalidated only the mapped owner while an unmapped
   overlapping block went stale - turned out to be real (GIMESCOR
   V0.5 on a 6309: a wrong character where a BASIC program crossed a
   page). Since 2026-12-24 every block is on its pages' lists, and a
   write drops all the blocks that cover the byte. Interrupt-latency
   lesson: guard loops need back-edge deliverable-interrupt checks or polling code observes the latency
   (DECB's keyboard debounce did). Cost of the hardening: ~2-5% vs
   the prior peak; benchmarks ~1985x DECB / ~4980x OS-9.

   *Epoch/benchmark arc (2026-08-19):* per-page trace registration
   replaced the claim-kill invariant (precise write invalidation for
   overlapping traces at zero hot-path cost), and the raw pending
   word in the chain stub / loop back-edges became ChainBreak - a
   maintained "would the dispatcher act now" byte that masked-but-
   asserted lines (FD502's CART FIRQ sits asserted forever under
   DECB) no longer trip. New tooling: tests/bench/run.sh compiles a
   C sieve with the cmoc podman container onto a DECB disk and runs
   it headless (VCC_INI config override; the headless keyboard can
   type shifted characters now, so LOADM"SIEVE works). FINAL verdict
   on taken-direction traces after full correctness: interleaved A/B
   on compiled C still measures ~19% against, so default-off stands
   on data from its best-case workload. Next levers if wanted: guard
   cost reduction (single flags-register condition instead of cc[]
   byte loads), MAX_BLOCK_INSNS growth (512-byte slots), or spending
   the effort on user-facing shell features instead.

   *The two hidden taxes (same day, one more honest shot):* guard
   cost was never the problem. Profiling the long sieve showed
   ReplayBlock itself as the top consumer - trace blocks were running
   through the INTERPRETER: (1) the exec-end path cancelled any
   recording in progress, and trace-length recordings crossed the
   ~114-cycle slice seam at coin-flip odds (32,000 cancels/run -> 5
   after BlockCache::RebaseCycles lets recordings survive seams);
   (2) large blocks failed the slice-budget check near every slice
   end and the budget-miss path replays interpretively - fixed by
   kBudgetSlack=48 in both budget checks, with CPUCycle's drift
   accounting absorbing the bounded overshoot exactly as it always
   absorbed last-instruction overshoot. Taken traces now DEFAULT ON
   (VCC_NO_TAKEN=1 to disable): interleaved A/B measures sieve +14%,
   DECB +22%, OS-9 parity - and the taxes were general, lifting
   traces-off DECB +32% by themselves. DECB record: 3203x realtime,
   ~2.9 GHz effective. Lesson for the notebook: when a feature that
   should win keeps losing, profile the LOSING configuration before
   redesigning the feature - both taxes were dispatch-policy bugs
   visible in one sample profile, not properties of the feature.

   *Platform arc (2026-08-19):* the decoration sprint. Cmd+V/Cmd+C
   through shell/text_codec (libutf tr_ascii approximation in, VDG
   semigraphics -> Unicode quadrant blocks out; VCC_SHOT_TEXT tests it
   headlessly). tools/coco-run: one command from .c/.asm/.bas to a
   running CoCo - DECB via cmoc/lwasm/writecocofile, and --os9 builds
   a NitrOS-9 module onto a ToolShed-formatted floppy riding /d1
   (VCC_DISK0-3 env overrides; the cmoc container at ~/g/cmoc now
   carries os9/decb with musl build fixes). VCC.app: double-clickable
   bundle, modules+ROMs inside, DECB boot screen as the icon.
   Joystick: joystickinput.cpp joined the portable core (_WIN32
   guards around DirectInput), shells merge vccJoystickGetScan like
   Windows keyboard.cpp, vcc-sdl maps the mouse to the stick -
   JOYSTK reads 31s at center through the real DAC comparator.
   Becker: BSD-socket half added behind the winsock names,
   COMBINE_BECKER everywhere, plus an upstream retry-flag fix (a
   failed first connect wedged dw_status forever). Loopback-verified
   DW OK. Remaining decoration ideas: SDL game-controller mapping,
   BASIC09 workflow sugar (b09 source -> pack -> run), a DriveWire
   server integration test, Cmd+C of graphics screens as PNG.

## The x86-64 backend arc (Windows/Hatsuhara, 2026-08-19)

Back on a Windows box (Hatsuhara) to verify the Windows side and fill
the missing backend. `BlockJitX64.cpp` + `emit_x64.h` are the arm64
backend's 1:1 sibling on x86-64 — Win64 AND SysV ABIs (arg registers
and shadow space are the only differences, decided at compile time):

- Pinned registers (callee-saved on both ABIs, established by the
  emitted thunk runner): r13 = &cpu_state, ebx = CycleCounter,
  r12d = CycleFor, r15 = slot base, r14 = per-thunk &insns[0].
- Same chain stub, guard exits, ChainBreak back-edge checks, branch
  terminators, indexed EA family, and cc[] liveness DSE as arm64.
- Where arm64 computes 6309 flags explicitly, x86 recovers the old
  32-bit backend's tricks base-relative: byte RMW directly on state
  memory + setcc into cc[] (inc/dec OF = the exact V wraps, neg's
  CF/OF = the NEG rules, 1-bit shl OF = the ASL V formula, add/sub/cmp
  give C,V,Z,N in one instruction). Only ADD's half-carry H needs
  arithmetic (no setcc reads AF).
- The encoder (`emit_x64.h`) is adapted from ~/riscv/dbt/emit_x64.h:
  general [base+disp] operands replace the donor's RBX/R12 SIB forms;
  handles the RSP/R12-needs-SIB and RBP/R13-needs-disp8 ModRM
  irregularities.
- Arena: VirtualAlloc RWX on Windows, mmap elsewhere; x86 icache is
  coherent, so no flush/W^X bracketing. No Win64 unwind info is
  registered (nothing throws through emitted frames).

CMake picks the backend by processor (arm64 -> A64, x86_64/AMD64 ->
X64, else null), and the same CMakeLists now builds vcc-headless and
vcc-sdl on Windows x64 with MSVC (NOMINMAX, module .rc resources so
PakGetName works, ws2_32/dinput8, SDL2 from external/). Validation on
Hatsuhara: DECB boot + BASIC identical across interpreter/JIT/no-inline/
no-link/no-taken, VCC_VERIFY_PURE clean over DECB and NitrOS-9 boots,
NitrOS-9/6309 Level 2 boots to Shell+ and mdir matches the interpreter
byte-for-byte. Quick DECB idle A/B on this AWS instance: interpreter
368x -> JIT 587x realtime, taken traces +8% — same shape as the Mac
results, though these were short frameskip runs (boot + renderer in
the denominator), not the tests/bench methodology behind the M5's
4.9 GHz / ~0.9 BIPS figure; a proper sieve benchmark here still wants
the cmoc container.

Two latent core bugs the Windows verification flushed out (both
platform-independent, both now fixed):

- **MmuReset never mapped the ROM.** It zeroes RomMap/MapType directly,
  then calls SetRomMap(0)/SetMapType(0) — which early-return on "no
  change" (a this-fork optimization) — so UpdateMmuArray never ran and
  8000-FFFF stayed RAM after every reset. The 6309 masked it: the
  prepopulated block cache executes the boot ROM from decoded blocks
  (no fetches) until the GIME writes rebuild the map. The 6809 fetches
  honestly and derailed on instruction one into a NEG-<direct> march
  through zeroed RAM. MmuReset now calls UpdateMmuArray directly.
- **op_JMP_E jumped two bytes past every target**: `pc.Reg =
  EA_EXTENDED()` where the macro's second statement `pc.Reg += 2` runs
  after the assignment. The 6809 threaded-handler table had never been
  exercised (every test config is CpuType=1).

Diagnostics added: VCC_LOG_PC in vcc-headless (once-a-second register
dump + bytes at PC) and a first-24-fetches trace in MC6809Exec behind
the same variable.

## The scanline-burst arc (2026-08-25): the Amdahl lever

The per-scanline Exec slice (~57 cycles, two dozen instructions, then
back through the dispatch loop) was the standing serial fraction. The
measurement pass found something better than overhead: **the slice was
gating the JIT tier itself.** A block whose total_cycles exceeds
remaining+kBudgetSlack cannot run as a native thunk, and taken-trace
superblocks exist precisely to be big - on the compiled-C sieve, 28%
of all dispatcher entries were known-but-over-budget and fell into
interpreter replay (VCC_BUDGET_STATS: over avg_block=76.6cyc vs
avg_remaining=13.7cyc). The interpreter crumbs at 20-30x the cost per
cycle dominated the wall-clock profile, and taken traces measured as a
LOSS on that workload for exactly this reason.

The fix: when nothing software-visible needs per-line service, run a
whole section of lines as ONE CPUCycle call. Everything event-driven
(GIME timer, audio sampling) already fires at exact nanosecond
deadlines inside a slice of any length. The per-line residue - the PIA
hsync flag and cartridge ticks - is materialized on demand: any guest
access to PIA0, the GIME control block ($FF90-$FF97), or a cartridge
port fires the owed HSYNC edge triples before the access proceeds
(CoCoLineObserve). A mid-burst state change that creates a per-line
obligation (arming the hsync IRQ, FDC motor-on raising tick demand)
additionally hands the remaining lines to a per-line event-heap event
and cuts the CPU slice (HD6309CutSlice: gCycleFor=CycleCounter plus a
forced ChainBreak, healed at next exec entry; the unexecuted cycles
return to CPUCycle as positive drift and re-run against the new
deadline). Drawn frames keep the exact per-line render path - at
FrameSkip=1 (SDL, realtime) nothing changes but the never-drawn
blanking regions.

Interleaved results: NitrOS-9 boot 4819x -> 9008x (+87%), compiled-C
sieve 1801x -> 2755x (+53%), DECB boot flat (never budget-bound).
Cycles per CPUExec went 49.7 -> 1541; over-budget replay dispatches
fell 39x. VCC_VERIFY_PURE lockstep stays clean over both DECB and
NitrOS-9 boots, and the full regression suite (becker, journal,
drivewire) passes. VCC_NO_BURST is the kill switch.

Next levers, from the post-change profile: MemRead8/MemWrite8 helper
calls (inline coverage is 33%), BlockCache::InvalidateIfCached on the
store path, and UpdateScreen32 costing ~5% even at VCC_FRAMESKIP=100.

## The fastmem + inline-family arc (2026-08-25, same day as bursts)

With bursts landed, the profile's shopping list was memory-helper
calls (inline coverage 33%), the per-store invalidation check, and
rendering-at-frameskip. The x86-64 backend had meanwhile grown ~80
inline families to arm64's ~59 plus an inlined RAM fast path - the
donor for this arc was our own sibling backend.

Three chunks, each verified before the next:

1. **RAM fast path** (EmitMemRead8FP/Write8FP/Read16FP/Write16FP):
   bank-table indirect loads (address>>13, null bank -> C helper),
   watch-bitmap fast-reject folded into stores, MMU rebuilds propagate
   with no re-emission. Slow paths sync w21 to cpu_state first, which
   also closes the burst-observer staleness gap on port I/O. All five
   existing memory-op emitters retrofitted. Sieve 2831x -> 4240x.
2. **16-bit families**: LDD/LDX/LDU + STD/STX/STU dp/ext,
   ADDD/SUBD/CMPD/CMPX/CMPY/CMPU with imm/dp/idx/ext operands, flag
   math straight from the handlers (V = C ^ bit15(res^old^opnd) -
   OVERFLOW16 is XOR-symmetric). Blocked at first by the backend's
   private InlinedHandlerWritesMask table: an unlisted handler is
   CC_UNKNOWN and the structural guard refuses it - the masks are part
   of a family's port, not an optional extra. Sieve -> 5330x, inline
   coverage 51%.
3. **8-bit memory-ALU + RMW families** (alu8_mem[7][3], rmw8_mem[10][3]),
   with a JitScratch16 spill slot in the state block so an RMW's EA
   survives a slow-path read. Inline coverage 78%.

**The bug that mattered:** the memory ROR/ROL rotate the carry IN, and
the liveness walk (live &= ~writes) silently assumed every known op
reads nothing - so upstream C-stores were elided as dead and chained
long rotates saw stale carries. VCC_VERIFY_PURE could not catch it:
side-effecting blocks are excluded from pure verification by design.
What caught it was tests/journal.sh - ChaCha20 decrypting garbage is a
merciless flag-semantics detector. Fix: InlinedHandlerReadsMask feeding
`live |=` in the walk (converging on the design the x86-64 backend
already carried). Lesson recorded: a crypto round-trip in the guest is
a better verifier for flag semantics than any boot.

Day's total (interleaved A/B): compiled-C sieve 1801x -> ~5330x
(2.96x), NitrOS-9 boot 4819x -> ~11,400x (2.4x), effective clock on
the short bench ~2.6 -> ~3.2 GHz; steady-state sieve runs at ~4.8 GHz
equivalent. (Measured properly on 2026-09-18 with VCC_INSN_STATS: the
sieve executes 1.072e9 instructions in 5.92e9 cycles, CPI 5.52, so
the best-day 4.9 GHz clock is ~0.89 BIPS - not the 1.08 an assumed
4.5 CPI had suggested. The NitrOS-9 boot is CPI 137: idle-dominated,
~130 MIPS, so its 10,000x multiplier is not an instruction-rate
claim.) Post-arc profile is dominated by anonymous JIT frames -
the named residue is the batched line edges, UpdateScreen at
frameskip, and the watch-bitmap slow path. Kill switches:
VCC_NO_FASTMEM, VCC_NO_BURST, VCC_NO_INLINE, plus per-family gates
(VCC_NO_FAM_*) kept for bisection.

## Second upstream sync (2026-10-19): the cartridge router

34 upstream commits, the bulk of them a refactor of the cartridge
system: libcommon's include/ and src/ trees merged into one vcc/ tree,
and the MultiPak no longer loads its slot cartridges. pakinterface now
owns five slots (0 = boot, 1-4 = MPI) behind a PakRouter that
dispatches ports, ticks and audio, and the MultiPak DLL asks the host
to load/unload/select slots with WM_VCC_* window messages.

Three things carried over by hand:

- **Messages need a host off Windows.** Our SendMessage shim was a
  deliberate no-op, so after the merge the MultiPak loaded with every
  slot empty (Extended BASIC 2.0, no disk, no NitrOS-9) - a silent
  failure, caught by booting the user's real configuration. A non-null
  HWND off Windows now points to a VccHostWindow whose dispatch
  function shell/machine.cpp provides, with the same cases as Vcc.cpp's
  window procedure; EmuState.hMsgProxy is set to it before the boot
  cartridge loads. Synchronous, like SendMessage to a same-thread
  window. The old shim comment had anticipated exactly this hook.
- **Tick demand moved to the router.** Our wants_horizontal_sync()
  aggregation lived in the deleted multipak_cartridge; it is now
  PakRouter::wants_horizontal_sync(), using the same slot rules as
  horizontal_sync() so a skipped tick is exactly a no-op. Every
  pakinterface function that changes slot contents or the active slot
  re-derives demand on all exit paths via a scope guard (the pak lock
  is recursive). Idle DECB: 0 ticks / 785,745 skips; NitrOS-9 boot
  ticks 22,269 lines while the FDC is busy.
- **The ROM-block callback** (cartridge DLLs pre-populating the JIT's
  block cache) moved into upstream's new plugin_callbacks.h, appended
  after their four fields so their layout is unchanged.

Plus portability for upstream's new Win32 calls (strcpy_s, Sleep,
GetVersionInfo, the MPI configuration dialog) and clang's rejection
of an extra-qualified constructor in pakrouter.h. Verified: lockstep
clean; IRQs 874 / 29,914 and the same screen hash as before the merge
across all six tiers; smoke, gimetimer, becker, journal, drivewire
pass; NitrOS-9 boot at parity, sieve ~1% lower.

## Third upstream sync (2026-11-18): cycle-stepped timing, compiled out

Eight commits. The SDC floppy-mode refactor and streaming fixes, the
logger additions, and the cartridge-audio fix after DAC output merged
cleanly. The large one is upstream's "Improve sync and display
rendering, timer" (564cf47). It adds `USE_NEWTIMING` (BuildConfig.h):
its own event queue (Event.cpp, a vector of std::function), a CPU that
calls `Cycles(n)` after every micro-step to tick that queue, and a GIME
that renders and raises interrupts against it mid-line. Timing advances
inside instructions, which can't coexist with block JIT or scanline
bursts. Those run whole blocks and settle timing at slice edges on the
event heap.

Upstream kept the classic path behind `#if !USE_NEWTIMING`, and our
engine descends from it, so this fork defines `USE_NEWTIMING false`.
Upstream's new code stays in the tree compiled out, which keeps later
merges small. Resolution:

- hd6309.cpp, mc6809.cpp, CpuCommon.h, coco3.cpp: ours. The upstream
  changes there are the `Cycles()` rewrite, a SYNC-wait loop that
  ticks the queue, and the new frame loop, all new-timing machinery.
- Interrupt latch: upstream replaced the `VCC::DFF` latch with a plain
  byte, unconditionally, and deleted the type. With per-cycle ticking
  an IRQ raised mid-instruction is visible at its end; with
  instruction-granular timing the one-instruction delay is what lines
  recognition up with real hardware. DFF is restored in defines.h.
- Adopted, applies to the classic path: writing $FF92/$FF93 clears the
  pending flags only when the value is zero (upstream's notes 3.3/3.8;
  previously `flags &= data`). IRQ reference counts are unchanged.
- Adopted: `RenderFrame(SystemState*, LARGE_INTEGER& now)`; off Windows
  host_services.h shims LARGE_INTEGER and QueryPerformanceCounter/
  Frequency on the steady clock. SoftReset now clears turbo and the
  CPU multiplier as upstream does, with CPUReset still after LoadRom.
  The border-draw members lost `const`; gGimeGpu moved to coco3.cpp.

Verified: lockstep clean; IRQs 874 / 29,914 across all six tiers;
smoke, gimetimer, becker, journal, drivewire pass; interleaved A/B at
frameskip 250 is at parity (OS-9 boot +2%, sieve -1%).

## GIME line log (experiment, 2026-12-10)

One GIME for two CPUs. Upstream's new timing logs each palette, border
and mode write with the time it was made and replays the log while
drawing the line, so a change lands at the right pixel. That half does
not depend on how the CPU is stepped, only on good timestamps, and the
JIT already syncs its cycle count before every port access. So it now has
its own switch, USE_GIME_LINELOG (BuildConfig.h, on), and USE_NEWTIMING
keeps only the ticking event queue.

- CoCoRasterClock (coco3.cpp) supplies the timestamp: completed slices,
  plus live cycles, plus a fixed 4 cycles to the write at the end of an
  extended STA. Other store forms are off by a cycle or so.
- Only drawn lines are logged (BeginLineLog, NextLineLog, EndLineLog).
  Blank and frameskipped lines apply writes as they are made.
- Upstream latches the horizontal offset only after an active line, so a
  write in vertical blank misses line 0. Here it latches every line.
- Borders are painted only when due, as before. Upstream paints them
  every frame, which cost a third of the drawing speed here.

tests/raster.sh writes the border color back to back on every line. It
found two older bugs of ours:

- A poll of the PIA hsync flag from a block running past the end of its
  line read the old value, so a polling loop drifted 2 cycles a line and
  never locked. Single lines now run as a burst of one, whose on-demand
  edges already handle this.
- With VCC_NO_FASTMEM the arm64 JIT did not sync the cycle count before
  memory helpers, so every port access in that tier saw a stale time.

The GIME horizontal interrupt now fires at the right edge of the
picture, 759 or 825 clocks after the hsync fall, where upstream puts it.
It used to fire at the fall, so colors changed by its handler landed
late. It is a heap event that runs only while $FF92 or $FF93 enables it,
so it no longer ends scanline bursts: the test program below runs about 17%
faster than before. The PIA hsync interrupt still fires at the fall and
still forces single lines.

tests/hsint.sh counts the interrupts and checks where a band drawn from
one lands, against arithmetic, in 32 and 40 columns. It found three
drawing bugs:

- Writes by a block that ran from the last undrawn line into the first
  drawn one were applied at once. Logging now starts one line early.
- The last visible row was painted without a line of its own. It is now
  the first of the offscreen lines, and the line count is unchanged.
- In text with attributes a change landed at half its distance across
  the screen, because HorzBeam counts attribute bytes. Upstream's code
  has this bug too.

Not done: writes to video memory are not logged (nor are they upstream).
No position here has been compared with a real CoCo 3.

Compared with upstream e5ca3c4 running on Windows: raster.asm draws the
same 80 pixel bands, locked to the line, and hsint.asm's bands land on the
same pixels as here: 224 in 32 columns, 288 in 40, and 64 to 112 drawn by
a FIRQ handler. The half distance text
bug shows on upstream's build and our fix corrects it there.

Getting those pixels to agree took five changes to interrupt timing:

- Entering an interrupt costs 10 cycles for FIRQ and 19 for IRQ and NMI,
  2 more in native mode, 7 after CWAI, as upstream has it. Our 6309
  charged nothing and our 6809 15 and 24.
- Waking from SYNC or CWAI costs 2 cycles.
- The CPU sees an interrupt at the first cycle boundary after it.
- The interrupt latch has one stage, as upstream's now has. Ours had two,
  to stand in for the instruction a slice edge cut short. Slices now end
  on the right boundary, so that counted it twice.
- No block runs past a GIME horizontal or timer interrupt. Blocks may
  overrun a slice by 48 cycles (kBudgetSlack), which made these up to 48
  cycles late. The allowance is now per slice (CoCoSliceSlack): the room
  left before the next such interrupt. Both JIT backends read it.

Interrupts that end a frame or line slice still use the full allowance,
so vertical and PIA interrupts can be up to 48 cycles late.

A handler short enough to run as one block used to be entered twice for
each interrupt, because the second latch stage was clocked between blocks
and still held the request at its RTI. One stage rules that out.
tests/guest/oneint.asm covers it.

SYNC and CWAI used to sleep when an interrupt was already pending, and
woke only for a new one. If the pending line was the GIME's own, no new
one came and the CPU stopped for good. Both cores now go by the level of
the line. tests/guest/synctst.asm, run by tests/cwai.sh, covers it.

Verified on the Mac: bands exactly 80 pixels wide; identical pictures
with and without the JIT; twelve ordinary screens identical to the old
drawing, and NitrOS-9 apart from its clock; suite, lockstep, and IRQ
counts 874 / 29,914 in all tiers. Frames that are drawn cost 3 to 10%
more; frameskipped speed is unchanged. The same on Windows at 38686be, with IRQ
counts 874 / 29,921. There NitrOS-9 is 6 to 11% slower drawing every
frame.

## Frame and sync timing (CT3, 2026-12-10)

Craig Allsop's CT3 paints over a checkerboard, timed from the PIA syncs, the
GIME interrupts and the GIME timer. All 25 screens are exact on a real CoCo 3
and in upstream. Here none were. Now all are, on both CPUs and in every tier.
tests/ct3.sh scores them, given his disk (it is not in this repository).

What was wrong, each now a heap event where upstream has it:

- A frame is 263 lines of exactly 57 cycles. It was 262 of 56.9998.
- Field sync falls 157 to 227 clocks into a line, depending on the mode, and
  rises four lines later. It was at the start of a line.
- The GIME vertical interrupt comes after the last line of the picture, not
  with field sync.
- Hsync falls at the start of a line and rises 80 clocks later. Both edges
  used to come together at the end.
- The GIME timer loads its value plus two, as the 1986 GIME does, and counts
  lines 16 clocks before they end. Writing only the low byte never starts it.
- An event on a cycle boundary is seen a cycle later, not at once.

Two ways a block could run past an interrupt also went. Vertical events are
now scheduled well ahead, so the last block of a frame knows of them. And an
instruction that cuts the slice ends its block: CT3's 3.8 enables the GIME
horizontal interrupt and disables it again in one 6309 block, and the
interrupt in between was lost. Native thunks rely on the recorder for this,
so a store that reaches $FF90 only on a later pass can still run on.

Field sync only holds blocks back while it interrupts. Otherwise a PIA access
settles it, like hsync. That includes a read of $FF02 in the cycles after the
edge, which clears the flag and the interrupt with it, as on the hardware.
BASIC's keyboard scan does so now and then, so IRQ counts are lower by
exactly that many: 860 for 900 frames of BASIC (15 wiped), 29,915 for 30,000
of NitrOS-9 (2 wiped), in every tier.

Speed against the previous main: NitrOS-9 +33% and the sieve +8% at frameskip
250, because unwatched hsync edges are now fired in bulk. Drawing every frame
is about 1.5% slower.

## Floppy NMI and the real frame rate (2026-12-10)

The floppy controller ends a transfer with an NMI, and the loop copying the
bytes has no other way out. A block only looked for interrupts at its end, so
the loop could store a 257th byte first. NitrOS-9's boot_1773 reads into its
stack frame, where that byte is its own return address: no NitrOS-9 floppy
booted, on either CPU. It went unseen because we always booted the hard disk.
Now a block ends when an interrupt becomes deliverable, and after any read of
a cartridge port, which is what native blocks go by: they are recorded on a
read that raises nothing. tests/fdcnmi.sh checks it without needing a disk.

Frames are paced at 59.69 a second, 14.31818 MHz / (912 * 263), not 60.
Squeezing 263 lines into a sixtieth made every nanosecond on the event heap
0.6% short against the sound samples, and sound that much sharp. The 735
samples a frame in the sound and tape code are only batch sizes.

## Fourth upstream sync (2026-12-10): debug server, cartridge writes, CWAI

Thirty-six commits: a VS Code debug server (DAP), the CoCo PSG
cartridge, SDC fixes, PMODE 3/4 rendering, NEWJOY joystick sampling.
Most of the CPU diff is `IDEBUG` hooks plus `Cycles()` churn. What
reached the classic path, and how it landed:

- CWAI. Upstream fixed the 6809: the entire state is stacked when CWAI
  executes, so a FIRQ that ends the wait finds a 12-byte frame with E
  set. Before, FIRQ stacked 3 bytes and RTI lost A/B/X/Y/U. Our 6309 had
  the same bug (upstream's still does), so both cores are fixed here.
  Two further cases upstream does not handle: a masked interrupt no
  longer ends CWAI, and reset clears the waiting flag. tests/cwai.sh
  checks both CPUs, native mode, and every tier.
- Writes to ROM space are offered to cartridges (PackMem8Write). The
  JIT's write banks are null for ROM pages, so inline stores already
  take the C path and need no change.
- Commands from the UI thread (QEMU: artifact and monitor toggles) run
  from a queue upstream drains in its new frame loop. RenderFrame
  drains it at each frame boundary.
- Debug server: a live session forces the debugger path (no blocks, no
  JIT), which checks breakpoints and runs queued commands between
  instructions, so single-step is one instruction. The call/return
  hooks are in both cores.
- NEWJOY sampling reads the gEvents clock, which never ticks here and
  would pin the comparator to the previous DAC value. It is enabled
  only under USE_NEWTIMING; the classic comparator stays.
- Hard reset is a power cycle for cartridges (`ResetBus(true)`), also
  in shell/machine.cpp. IDebug, CommandQueue and Event join the core.

Open, and older than this sync: only RAM writes and MMU changes
invalidate cached blocks. A cartridge that switches its own ROM bank
while code runs from that window is not noticed.

Windows verification found five more things, all fixed on the branch:
psg.vcxproj needed the v145 toolset; GimeGpu::Close exists only under
USE_NEWTIMING; the debug server's delayed program load never fired
because nothing ticks gEvents here (RenderFrame now calls TickFrame
once per frame); the bind address was saved under a different key than
it is read from; and a debug session that ended any way but a clean
disconnect could hang or crash the emulator. mEntry in DebugMgr.h also
started at 0 rather than naddress, which broke call stacks when no
entryPoint was given. The bind address, session and mEntry bugs are
upstream's.

Open, upstream's: RenderPMODE4NTSC reads one pixel past each line. The
execution trace's clock column is not meaningful in our build, since
gEvents advances only by frames.

Verified on the Mac: lockstep clean; IRQs 874 / 29,914 across all six tiers;
smoke, gimetimer, cwai, becker, journal, drivewire pass; interleaved
A/B has the sieve at parity and the NitrOS-9 boot about 3% lower.

Verified on Windows at 7849f32: BuildAll clean; smoke, becker, journal
and cwai pass; IRQs 874 / 29,920 in all six tiers; sieve and NitrOS-9
boot at parity with main; GUI, joystick, debug server and SDC mounting
checked by hand. The Windows parity figures reported for syncs two and
three were invalid (the main worktree had no disk ROM).

## Merging upstream VCCE/VCC (2026-10)

First merge from upstream since the March 30 fork point: their 46
commits against our 124, as a merge commit on `merge-upstream` (no
rebase - our published history stays intact). Textually small (21
conflict hunks, 13 files); semantically, three things needed care:

- **GIME timer.** Upstream redesigned it inside the old per-scanline
  StateSwitch loop: the MSB write ($FF94) restarts, the LSB write
  ($FF95) only changes the period for the next reload, value 0 stops
  firing while the countdown keeps running, and an expired countdown
  fires at once when a nonzero value returns. We replaced that loop
  with the event heap long ago, so the semantics were re-expressed as
  heap operations rather than merged as text. Heap deadlines count from
  the start of the running slice, so a mid-slice register write now
  adds the time already spent in it (plus inherited overshoot) and cuts
  the slice - upstream has the same offset bug up to one scanline;
  bursts would have magnified it to most of a frame.
  tests/gimetimer.sh probes all four rules with a polling machine-code
  program. It also shows our pre-merge main got three of them wrong
  (LSB writes restarted, the timer fired while zero, re-enable didn't
  fire) - the class of fix (Robocop music) that motivated the merge.
- **Interrupt plumbing.** Upstream deleted the HorzInteruptEnabled
  flag: HSYNC now always asserts the GIME horizontal interrupt and the
  $FF92/$FF93 enable bits decide whether it latches. The burst
  predicate reads those bits instead (GimeHsyncIrqArmed). Upstream's
  per-line assert cost ~4% on the sieve because it is inlined into
  every scanline edge; it is guarded at the call site, which is exact
  because every writer keeps LastGimeIrq/Firq equal to their routed
  state. ClearInterrupts() on reset runs before RecomputeChainBreak().
- **Reset order.** Upstream's SoftReset calls CPUReset() before
  MmuReset; ours stays after (block-cache prepopulation). Their split
  of GimeReset into renderer/registers/misc is mirrored in
  shell/machine.cpp.

Verified: lockstep clean (DECB, NitrOS-9); IRQ deliveries 874 (DECB)
and 29,914 (NitrOS-9) with identical screens across all six tiers;
smoke/becker/journal/drivewire/gimetimer pass; sieve at parity,
NitrOS-9 boot within noise (~2%). The timer probe also measured a
pre-existing property worth knowing: bursts and per-line slicing can
disagree by up to 3 polls (48 cycles of kBudgetSlack) on *which* poll
sees a fire, never on elapsed time.

## The DriveWire file-flow arc (pyDriveWire, 2026-08)

Goal: reach files on the Mac from inside NitrOS-9 over the becker
port, both directions. Server: pyDriveWire (n6il, `develop` branch is
the Python 3 one; venv needs `pyserial` and `legacy-cgi`). It worked,
and the road there surfaced three findings worth keeping:

- **The becker ring-buffer desync (latent upstream).** A read of the
  data port ($FF42) with nothing buffered advanced `InReadPos` past
  `InWritePos`, making the ring look phantom-full of zeros forever
  after. A single stray probe read during machine reset was enough:
  every DriveWire sector transfer then failed its checksum (the
  server logs `CRC: read 0x0` - the CoCo checksummed 256 phantom
  zeros). Fix: an empty-ring data read returns junk but consumes
  nothing, which is also what the real hardware does - the FIFO lives
  server-side.
- **Wall-clock vs instruction-counted timeouts.** At ~4800x realtime
  the drivers' poll loops burn through their budgets thousands of
  times faster than any real server can answer, so empty status polls
  on a live connection now yield 50us of wall time each (capped at
  ~1s per wait so a mute server degrades to the driver's own timeout
  instead of stalling emulation).
- **Runtime `load`+`iniz` of rbdw is a dead end on this system.** The
  VHD-Emudisk NitrOS-9 keeps only ~24K of Level 2 system map free;
  runtime-loaded driver blocks fill it and everything after fails
  with E$MemFul. The modules have to ride in the bootfile - and on
  these self-booting VHDs the *real* bootfile is not the floppy's
  OS9Boot (a decoy; deleting modules from it changes nothing) but an
  image stashed in DECB virtual drive 254 at the VHD's tail, pointed
  to absolutely by LSN0's DD.BT/DD.BSZ. `tools/dw-bake` appends
  rbdw + dwio_becker + x0/x1 there in place (idempotent, reversible);
  `tools/dw-serve` starts pyDriveWire and launches vcc-sdl with
  `VCC_DW=1`; `tests/drivewire.sh` proves the round trip on a
  copy-on-write clone of the VHD. dwio_becker polls $FF41 with
  interrupts masked and no timeout; with no server the becker port
  now reports "data ready" so the read completes with dummy zeros
  and the transfer fails instead of freezing the guest.

Smoke tests per AGENTS.md conventions: boot path, disk attach, cartridge
load, keyboard input, debugger flow — plus OS-9 Level 2 boot and Basic09,
the status-bar effective-MHz readout to compare interpreter/JIT tiers,
and the shadow-verify lockstep once the arm64 backend exists.

## Non-goals / alternatives considered

- **Running the Win32 build under CrossOver/Wine + Rosetta 2.** Works
  today (Rosetta handles the x86 JIT's generated code), but it is
  exactly the DBT-of-x86 path this plan rejects, Apple is winding
  Rosetta down, and the native port is small enough not to need a
  stopgap. On a Linux box, plain 32-bit Wine remains a way to run the
  CI artifacts, JIT included.
- **MAME's `coco3` driver / recent XRoar** both run OS-9 Level 2 natively
  on macOS today. Fine for *using* a CoCo 3; irrelevant for continuing
  this fork's block-cache/JIT work, which is the point of the exercise.
