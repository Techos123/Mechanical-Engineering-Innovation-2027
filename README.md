# STM32 EI

STM32F407 firmware using ST ARM Clang, CMake, Ninja, and FreeRTOS.
Command-line builds do not require VS Code or its F7 shortcut.

## Requirements

The supported script runs on Windows with PowerShell 5.1 or newer.
Install these tools through STM32Cube tooling or your team's approved distribution:

| Tool | Tested version | STM32Cube bundle |
| --- | --- | --- |
| ST ARM Clang | 21.1.1, release `rel2.20260323-1806` | `21.1.1+st.7` |
| CMake | 4.3.1 | `4.3.1+st.1` |
| Ninja | 1.13.2 | `1.13.2+st.1` |

The shared version manifest is `scripts/toolchain-versions.json`.
The script checks executable versions and the compiler release, not just directory names.
CMake/Ninja vendor bundle suffixes are not exposed by their version commands;
use the listed STM32Cube bundles for the team's reproducible baseline.
There is no automatic download, installation, or compiler substitution.

## Build

Run from the project root:

```powershell
pwsh -NoProfile -File ./scripts/build.ps1 -CheckOnly
pwsh -NoProfile -File ./scripts/build.ps1 -Preset Debug
pwsh -NoProfile -File ./scripts/build.ps1 -Preset Debug -Rebuild
pwsh -NoProfile -File ./scripts/build.ps1 -Preset Release
```

Replace `pwsh` with `powershell` if using Windows PowerShell 5.1.
The script also works from another directory when invoked by its full path.
It locates the project relative to the script, not the current terminal directory.
Use `-Jobs 4` to limit parallel compilation.

An ordinary build configures CMake and then builds incrementally.
`-Rebuild` cleans generated build outputs before compilation, not source files.
Successful output is `build/Debug/EI.elf` or `build/Release/EI.elf`,
with the linker map alongside it. No flashing is performed.
Native CMake/build failure codes are returned to the calling terminal or CI job.

## Different installation locations

Tool discovery uses this order, separately for each tool:

1. Explicit `-StArmBin`, `-CMakeBin`, `-NinjaBin` parameters (defaulting to `EI_STARM_BIN`, `EI_CMAKE_BIN`, `EI_NINJA_BIN`).
2. `-BundlePath` (defaulting to `CUBE_BUNDLE_PATH`), with the pinned bundle subdirectories.
3. The executable found on the current process `PATH`.
4. Pinned bundles under the current user's `%LOCALAPPDATA%/stm32cube/bundles`.

Explicit paths or a tool discovered on PATH with an incompatible version cause
a clear error rather than silently selecting a different installation.
BundlePath must name the **bundles directory**, not its parent or a tool's bin directory.
For a relocated STM32Cube installation:

```powershell
pwsh -NoProfile -File ./scripts/build.ps1 -BundlePath 'E:\STM32 Tools\bundles'
```

For independently installed tools, supply their bin directories:

```powershell
pwsh -NoProfile -File ./scripts/build.ps1 `
  -StArmBin 'E:\Compilers\ST ARM Clang\bin' `
  -CMakeBin 'E:\Build Tools\CMake\bin' `
  -NinjaBin 'E:\Build Tools\Ninja'
```

Alternatively, set process/user environment variables on your own machine:

```powershell
$env:EI_STARM_BIN = 'E:\Compilers\ST ARM Clang\bin'
$env:EI_CMAKE_BIN = 'E:\Build Tools\CMake\bin'
$env:EI_NINJA_BIN = 'E:\Build Tools\Ninja'
pwsh -NoProfile -File ./scripts/build.ps1
```

The script temporarily prepends the selected tool directories to its own PATH
and restores it afterwards; it does not edit system environment settings.
Spaces in paths are supported. Each computer must have a complete ST ARM Clang installation.

## Shared and personal configuration

Commit source files, `CMakePresets.json`, the build script, its version manifest,
this README, `.agents/skills/stm32-build/SKILL.md`, and `.gitignore` to your team's repository.
Do not commit `build/` or copy another developer's CMake cache.
The script records local tool paths inside the ignored build directory and uses
CMake `--fresh` when the recorded environment changes or has not yet been recorded.
This first-time cache refresh can invalidate previous IDE-generated build outputs.

`CMakeUserPresets.json` is reserved for optional personal IDE/CMake presets and
is ignored by Git. The script supports the shared Debug/Release presets only;
use its parameters or environment variables to select local tools.
Keep shared preset names, generators, and output directories unchanged.
If you manually change compilers in an existing build directory, remove its
`.toolchain-environment.json` marker before returning to the script so it refreshes the cache.

## Troubleshooting

- Missing tool or wrong version: install the listed bundles, or provide the correct bin directories. Verify with `-CheckOnly` before building.
- Execution policy blocks the script: use your organization's approved script policy or signing workflow; do not change security policy automatically.
- `Permission denied` starting a compiler: fix the execution permissions or obtain approval in the agent environment. This is not a source-code error.
- `ninja: no work to do`: the build is already up to date. Use `-Rebuild` only when a full recompilation is wanted.
- Header/compiler/linker errors: inspect the first diagnostic; changing installation paths will not fix incorrect source/include configuration.

Linux/macOS and automatic CI setup are not included. Before adding them,
confirm availability of the same compiler release on the target platform.
