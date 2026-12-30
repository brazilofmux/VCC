# Test coverage map

What the machine is made of, and what checks each part. It is a map, not a
plan: it lists no cases. A part nobody checks stays here with an empty row.

**Test** means a script in `tests/` that fails when the part breaks.
**By hand** means someone has checked it, but nothing would notice if it broke
later. **Judge** is what says the answer is right. One we did not write
ourselves is worth more.

| Mark | Meaning |
|---|---|
| ● | a test covers the main uses |
| ◐ | a test covers some of it, or only in passing |
| ○ | by hand only |
| — | nothing known |

## Processor

| Part | | Checked by | Judge |
|---|---|---|---|
| 6809 and 6309 instructions | ◐ | everything that boots; JIT against interpreter (`VCC_VERIFY_PURE`, run by hand) | itself |
| Code that rewrites its own next instruction | ◐ | `overlap`; not a compiled block that overwrites itself after it got hot | itself |
| 6309-only instructions, native mode | ◐ | NitrOS-9/6309 in `smoke` | NitrOS-9 |
| Interrupts, SYNC, CWAI | ● | `cwai`, `hsint`, `ct3`; `synctst` and `oneint` by hand | Craig's CT3 |
| NMI | ● | `fdcnmi` | the 6809 manual |
| Illegal opcode and divide traps | — | | |
| Double speed | ● | `speedchg`, `turbo` (GIME-X); NitrOS-9 runs in it | cycle counts from the 6809 manual |
| Reads of `$FF02` that lose an interrupt | ◐ | `flagread` | Luc Dion's GIMESCOR, from a real CoCo 3; the 6309 not measured |
| Horizontal border flag through a line, `$FF02`'s mirrors, `CLR $FF02` | ◐ | `hbflag` | Luc Dion's GIMESCOR, from real CoCo 3s, at 1.79 MHz; `CLR` on the 6309 not measured |
| Writing 0 to `$FF92`/`$FF93` keeps the interrupt flags, `CLR` clears them | ◐ | `flagzero` | The gates of both dies; Craig's CT3 3.3 for `CLR`. The 6309 keeps the old rule, not measured |

## GIME, SAM and PIAs

| Part | | Checked by | Judge |
|---|---|---|---|
| Frame, sync and interrupt timing | ● | `ct3`, `hsint`, `border` | CT3 |
| Frame length, picture lines | ● | `gimetiming`, `height`, `heightmx`, `endless`, `edgeplan`; `modesplt` | The gates of the 1986 die, real 1986 and 1987 chips (Luc Dion) |
| Timer | ● | `gimetimer`, `gimestart`, `ct3` | Real 1986 and 1987 chips (Luc Dion), die, CT3 |
| Memory mapping | ◐ | whatever boots; 512K only | NitrOS-9 |
| Other memory sizes | — | | |
| Reading registers the GIME does not drive | ◐ | `gimeread`, 2M only | Luc Dion's readings of both chips, Craig's MMU1 (his expected 512K output) and GIMESCOR; the 6309 not measured |
| GIME-X, and the 1987 GIME timer | ◐ | `gimex` | upstream VCC, no hardware |
| Text, 32, 40 and 80 columns | ◐ | `smoke` reads characters, not pixels | |
| CoCo 1 and 2 modes: colours, row sizes, semigraphics, borders (`$FF9A` does nothing), with mismatched SAM and VDG settings, `$FF9C` and `$FF99` bit 4 | ● | `oldmodes`; not the letters, nor changes inside a frame | tables measured on real 1986 and 1987 chips (Luc Dion); the 1986 die |
| CoCo 3 graphics modes | ◐ | those `ct3` uses; `slowdots`; `narrow` (rows of 16 to 40 bytes, CRES = 3) | CT3; the 1986 die and a photo of a 1987 (Daniel Spears); Luc Dion's measurements |
| Palette and border changes mid-line | ● | `raster`, `hsint`, `ct3` | CT3, upstream |
| Mode changes mid-frame | ● | `modesplt`, `rowtest` | a real CoCo 3 (Craig) |
| Row heights and row addressing | ● | `rowtest`, `modesplt` | a real CoCo 3 (Craig). Text to one-line graphics in the middle of a row follows that machine (`rowtest` screen 3 ends at 044); the dies' gates give 043 |
| When the start address and vertical scroll are taken | ● | `startadr` | real 1986 and 1987 chips (Luc Dion) |
| Instruction cycle counts that were wrong | ● | `cycles` | two published tables, no hardware |
| Undocumented 6809 opcodes | ◐ | `undoc`, `cycles` | published measurements of real chips; not `$18`'s cycles, unprefixed `$3E`, the halting opcodes, or the flags after an unprefixed store immediate |
| `DIVQ`: result and flags, in its four addressing modes | ● | `divq` | The 6309 Book, no hardware; N and Z after an overflow are our choice |
| GIME timer: every write and clock change, cycle by cycle | ● | `gimetimes` | 754 cases from real 1986 and 1987 chips (Luc Dion, GIME Twins); two samples unexplained |
| Text blink follows the timer | ● | `blink` | Luc Dion's films, the 1986 die |
| 50 Hz frames (`$FF98` bit 3), switched on and off inside a frame | ● | `fifty`, `gvpos`, `gimetiming` | real chips (Luc Dion, Daniel Spears); most switches inside a frame from the die only |
| How soon the CPU sees an interrupt | ● | `fscount`, `ct3`, `hoffset`, `hsint`, `flagread` | real 1986 (CT3) and 1987 chips |
| The same by video mode, for the horizontal border and sync | ● | `edges`, `dotphase` | Three real 1986 and two 1987 with a 6809 (`edges`); the simulated dies. Not the timer or the vertical border |
| A PIA interrupt switched on with its flag set | ● | `piapend`, `edges` | 6821 data sheet; $FF01 on two real 1987. Not the cartridge's |
| Mode changes at random, alike however they are run | ● | `randmode` | Compares the JIT, no JIT, line by line and drawn frames with each other, not with a real machine |
| Sync and border positions on the 1987 GIME, 60 Hz | ● | `gvpos`, `ct3` with REV=1 | a real 1987 chip (Daniel Spears; Craig Allsop ran CT3 on one: sets 1 and 3 hold still, 2 flickers) |
| When the horizontal offset is taken | ● | `hoffset` | a real 1987 chip (Daniel Spears) |
| Vertical scroll register | ◐ | `rowtest` (a change part way down), `oldmodes` | a real CoCo 3; CoCo 3 values past the row's height from both dies' gates only |
| Artifact colors, composite | — | | |

## Input and sound

| Part | | Checked by | Judge |
|---|---|---|---|
| Keyboard | ◐ | every test types | |
| Joystick, mouse | ○ | in the GUI on Windows; JOYSTK on the Mac | |
| Sound: pitch and edges | ○ | tone.asm on Windows | upstream |
| Sound: dropouts | — | | |
| Cassette | — | | |

## Storage and cartridges

| Part | | Checked by | Judge |
|---|---|---|---|
| Floppy read | ● | `fdcnmi`; BASIC loads in the guest tests | |
| Floppy write | ○ | BASIC and NitrOS-9 files compared on the Mac side | the bytes |
| Floppy format | — | | |
| NitrOS-9 boot from floppy | ○ | 6809 and 6309 install disks | official disks |
| Hard disk (VHD) | ● | `smoke`, `journal`, `drivewire` | NitrOS-9 |
| DriveWire | ● | `becker`, `drivewire` | pyDriveWire |
| Multi-Pak | ◐ | loaded by `smoke`; slot switching unchecked | |
| CoCo SDC | ○ | mounting only, on Windows; has its own host test in `sdc/test` | |
| ROM packs, Orchestra-90, Game Master | — | Windows only, except plain ROMs | |
| PSG, SSC, XSID | — | Windows only; PSG has its own programs in `psg/test` | |
| SuperIDE, RAM disk, serial (acia) | — | Windows only | |

`smoke` starts NitrOS-9 from a floppy that holds only the boot track; the
system loads from the hard disk. It does not cover booting from floppy.

## Programs and platforms

| Part | | Checked by | Judge |
|---|---|---|---|
| Games and demos | — | Craig keeps a pass list upstream | Craig's list |
| Debugger | ◐ | `breakpt`: stop, step and go on; the windows and the debug server on Windows by hand | |
| Settings | — | | |
| Mac arm64 JIT, interpreter | ● | the whole suite | |
| x64 JIT | ● | Windows: `smoke`, `becker`, `journal`; the rest by hand | |
| x86-32 JIT | ○ | the Windows GUI build only | |
| Linux | — | | |
| On every push | — | GitHub builds, and runs no tests | |
