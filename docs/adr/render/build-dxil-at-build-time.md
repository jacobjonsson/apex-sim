# The shaders are compiled to signed DXIL by build.rs with a pinned DXC, never at startup

- Status: accepted
- Code: `crates/render/build.rs` (`ENTRY_POINTS`, `SAMPLE_COUNTS`, `LANGUAGE`, `compile`, `generated`, `write`), `crates/render/dxc.toml`, `crates/render/src/dxil.rs` (`shader`, the blob file's alignment)
- Issues: APE-403, APE-404, APE-405, APE-407

## Context

D3D12 converted DXBC shaders to DXIL through `dxilconv.dll`, which crashed a GPU test
now and then while making pipelines (APE-403). Compiling shaders when the program
starts also costs a cold start.

## Decision

- Every entry point of `src/shaders.hlsl` is compiled when the crate is built
  (APE-404), with the DirectX Shader Compiler pinned in `dxc.toml`: one release,
  checked by size and SHA-256 (as GitHub publishes it for the release asset). It is
  not in the repo: `cargo xtask dxc fetch` downloads it into
  `%LOCALAPPDATA%\apex-sim\dxc\<version>`, shared by every checkout and worktree;
  `APEX_DXC_DIR` names another directory holding `bin\x64\dxc.exe`. Changing the pin
  rebuilds the shaders.
- Shader model 6.0, once for each MSAA sample count the renderer may pick
  (`MSAA_SAMPLES` = 1, 2, 4, 8), by `dxc.exe` run as a process, a thread per job.
  `dxil.dll` beside it validates and signs each one, so the runtime takes the
  bytecode as it is: nothing is compiled or converted when the program starts, and
  there is no DXBC for D3D12 to convert.
- A DXIL container is "DXBC", then the validator's 16-byte digest. The digest is all
  zero when nothing signed it (dxil.dll missing or refused it), which the runtime
  would refuse, so the build fails on it.
- DXC's output is deterministic, so an entry point that does not read
  `MSAA_SAMPLES` comes out the same at every count and is kept once. The blobs go
  into one file in `OUT_DIR`, each at a 4-byte boundary (DXIL containers are read as
  32-bit words), and `src/dxil.rs` embeds it with a table of where each entry
  point's bytecode lies, by sample count.
- Release builds (no debug assertions) optimise (`-O3`) and strip the debug and
  reflection data; debug builds keep debug info in the bytecode
  (`-Zi -Od -Qembed_debug`) for PIX and the debug layer. Warnings fail the build
  (`-WX`).
- The language is HLSL 2021 (`-HV 2021`, APE-407): `&&`, `||` and `?:` take scalars
  and short-circuit; on vectors, `and()`, `or()` and `select()`.
- `APEX_DXC_FLAGS` adds flags to try (`-Gis`: strict IEEE rounding), to see how far a
  change of the compiler's rounding moves the pictures (APE-405).
- The build reruns when the shaders, the pin, the compiler's files, `APEX_DXC_DIR` or
  `APEX_DXC_FLAGS` change, and only then. The generated file is written only when its
  bytes change, so an unchanged result leaves its timestamp alone.
- Off Windows nothing is compiled (the renderer is Windows only).

## Consequences

The device must run shader model 6.0 (`require_shader_model_6`); every D3D12 driver of
recent years does. A build without the pinned DXC fails until it is fetched. The
pipeline cache keys on `dxil::COMPILER`, so debug and release pipelines are kept apart.
