# STM32 EI

STM32F407 firmware using ST ARM Clang, CMake, Ninja, and FreeRTOS.
Builds are plain CMake preset builds; they do not require VS Code or its F7 shortcut.

## Requirements

Windows with PowerShell 5.1 or newer, plus these tools, installed through STM32Cube
tooling or your team's approved distribution:

| Tool | Reference version | STM32Cube bundle |
| --- | --- | --- |
| ST ARM Clang | 21.1.1, release `rel2.20260323-1806` | `21.1.1+st.7` |
| CMake | 4.3.1 | `4.3.1+st.1` |
| Ninja | 1.13.2 | `1.13.2+st.1` |

The versions above are the last verified baseline for this repository, not a pin
enforced by the build: any installed official bundle that reports a compatible
compiler is accepted. There is no automatic download, installation, or compiler
substitution.

## Build

Run from the project root with `starm-clang`, `cmake`, and `ninja` reachable on `PATH`:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

`cmake --preset` configures `build/Debug` with `cmake/starm-clang.cmake` and the
Ninja generator. `cmake --build` then builds incrementally; `ninja: no work to do`
means the build is already up to date.

- Release: substitute `Release` for `Debug` (`build/Release`).
- Clean rebuild: `cmake --build --preset Debug --target clean`, or delete the
  preset's build directory.
- Limit parallelism: `cmake --build --preset Debug -- -j 4`.
- Discard a stale cache: `cmake --preset Debug --fresh`.

Successful output is `build/Debug/EI.elf` or `build/Release/EI.elf`, with `EI.map`
alongside it; the linker prints memory usage. No flashing is performed, and native
CMake/Ninja exit codes are returned to the calling terminal or CI job.
`.vscode/tasks.json` holds a separate OpenOCD task for flashing.

## Tool locations

`cmake/starm-clang.cmake` takes the compiler from `PATH` through the `starm-` prefix,
so no wrapper script is involved. To build without changing system settings, prepend
the bundle directories for the current shell only:

```powershell
$bundle = "$env:LOCALAPPDATA\stm32cube\bundles"
$env:PATH = "$bundle\st-arm-clang\21.1.1+st.7\bin;$bundle\cmake\4.3.1+st.1\bin;$bundle\ninja\1.13.2+st.1\bin;$env:PATH"
```

Bundle directory names contain the version, so adjust them after an upgrade.
For tools installed elsewhere, add their `bin` directories to `PATH` the same way.
Put the intended directories first: an unrelated CMake, Ninja, or Clang earlier on
`PATH` is used instead, and the build then fails or links the wrong runtime.
Each computer needs a complete ST ARM Clang installation.

A different compiler family requires selecting the matching toolchain file
(`cmake/gcc-arm-none-eabi.cmake`) in `CMakePresets.json` instead; do not mix
toolchain components.

## Shared and personal configuration

Commit source files, `CMakeLists.txt`, `CMakePresets.json`, `cmake/`, `EI.ioc`,
`STM32F407xx_FLASH.ld`, this README, and `.gitignore` to your team's repository.
Do not commit `build/` and do not copy another developer's CMake cache.

`CMakeUserPresets.json` is reserved for optional personal IDE/CMake presets and is
ignored by Git. Keep shared preset names, generators, and output directories unchanged.

`.doc/` (design notes) and `.agents/` (agent configuration) are ignored by Git in this
repository, so they stay local to each machine.

## Troubleshooting

- `starm-clang` not found: the toolchain is missing from `PATH` for this shell; prepend
  its bundle `bin` directory as shown above.
- Unexpected compiler or linking errors: an unrelated installation earlier on `PATH` is
  being used; put the intended bundle directories first and reconfigure with `--fresh`.
- `Permission denied` starting a compiler: fix execution permissions or obtain approval
  in the agent environment. This is not a source-code error.
- `ninja: no work to do`: the build is already up to date. Do a clean rebuild only when
  a full recompilation is wanted.
- Header/compiler/linker errors: inspect the first diagnostic; changing installation
  paths will not fix incorrect source or include configuration.

Linux/macOS and automatic CI setup are not included. Before adding them, confirm
availability of the same compiler release on the target platform.
