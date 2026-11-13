---
name: stm32-build
description: Build, rebuild, or verify the toolchain for this STM32 firmware project on Windows. Use for compile/build requests and build diagnostics; do not use for flashing hardware, debugging a target, installing tools, or changing source code unless separately requested.
---

# STM32 Build

Use the repository's deterministic PowerShell entry point instead of an IDE shortcut or a hand-written CMake command:

```powershell
pwsh -NoProfile -File ./scripts/build.ps1 -Preset Debug
```

Run commands from the repository root. If PowerShell 7 is unavailable, use `powershell -NoProfile -File` with the same arguments.

## Select the operation

- Default to the `Debug` preset unless the user requests `Release`.
- For an ordinary build, run the command above. It is incremental; `ninja: no work to do` means success.
- Add `-Rebuild` only when the user explicitly requests a rebuild, clean build, or full recompilation.
- Add `-CheckOnly` when the request is only to verify tool discovery and versions.
- Use `-Jobs <n>` only when the user requests a concurrency limit or the environment requires one.

The script discovers ST ARM Clang, CMake, and Ninja, validates them against `scripts/toolchain-versions.json`, and refreshes the CMake cache when the recorded project or tool paths change. Read `README.md` only when tool discovery fails or machine-specific paths are needed. Do not hard-code a developer's username, drive, or installation directory in shared files. Do not silently substitute GCC or another Clang build for the ST ARM Clang toolchain in `cmake/starm-clang.cmake`.

## Boundaries

- A compile request does not authorize flashing, hardware debugging, software installation, or system-setting changes.
- Do not modify source code solely because compilation fails unless the user also asks for a fix.
- Respect execution permissions. Report permission failures and request required approval; do not bypass restrictions using IDE shortcuts.
- Do not commit `build/`, CMake caches, or `CMakeUserPresets.json`.
- Change `scripts/toolchain-versions.json` only for an intentional team-wide toolchain upgrade.

## Report results

- On success, report exit code `0`, the artifact path `build/<Preset>/EI.elf`, and linker memory usage when present.
- On failure, report the nonzero exit code and the first actionable compiler, linker, configuration, or permission error.
- Distinguish tool-discovery or execution failures from source-code failures.
