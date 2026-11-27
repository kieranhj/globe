# globe: start here

The BeebAsm globe demo (rotating dot globe) ported to ARM assembler for the Acorn Archimedes
(vasm + vlink). A demo effect; the current branch is reworking it on top of RasterMan.

| | |
|---|---|
| GitHub | https://github.com/kieranhj/globe (public) |
| Local path | D:\archie\mine\globe (moved from OneDrive\Archie\Repos\globe on 2026-11-22) |
| Branch | wip/raster-rotozoom; others: main, wip/large-sine-tables, wip/moar-precalc, wip/unrolled-code (all pushed) |
| Last commit | 2025-08-07: Add chunky table and FIQ code to write it. |

## What's in here
- `globe.asm`: the demo; `config.h.asm`, `swis.h.asm`: settings and SWI numbers.
- `fiq_code.asm`, `rasterbits.asm`: RasterMan-style FIQ / raster code (raster-rotozoom branch).
- `vlink_script.txt`: link script; `make.bat`: the build.
- `bin\`: bundled vasm and vlink; `ref\`: reference material (6502 original, rasterman.asm, roto notes).

## Build and run
- `make`: runs `make.bat` (works, 2026-11-22): assembles `build\fiq_code.bin`, assembles and links
  `build\globe.bin`, then copies it to `..\arculator\hostfs\Builds\globe,ff8`
  (D:\archie\mine\arculator\hostfs\Builds, the arculator repo's ignored hostfs folder).
- Tools: bundled `bin\vasmarm_std_win32.exe` and `bin\vlink.exe`.
- Run: in that Arculator build, run `globe` from the HostFS filer.

## Local changes
- Working tree clean; no stashes. All wip branches are on origin.

## Status and next steps
- main: last commit 2024-11-22 "Fewer SWIs to setup."
- wip/large-sine-tables and wip/unrolled-code (2024-12-03): bigger sine tables, 9216*2 dots with a
  mirror cheat. wip/moar-precalc (2024-11-27): MODE 12 plotting option.
- wip/raster-rotozoom (2025-08): optional code ripped out for a clean start, initial RasterMan main
  loop, chunky table plus FIQ code to write it. Looks mid-way; no TODO notes found.

## See also
- README.md (one line), D:\archie\mine\rasterman-vasm (RasterMan in vasm).
