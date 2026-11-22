# The D3D12 debug layer is off unless APEX_D3D12_DEBUG asks for it, in test builds too

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`DebugLayer`, `report_debug_messages`, `Renderer::info_queue`)
- Issues: APE-403, APE-404

## Context

While the shaders were DXBC, the debug layer's conversion of them to DXIL
(`dxilconv.dll`, under `D3D12SDKLayers.dll`) crashed a GPU test now and then while
making pipelines (APE-403), and its messages reached only a debugger.

## Decision

- `APEX_D3D12_DEBUG=1` turns the debug layer on; `gpu` adds GPU-based validation. Off
  unless asked, in test builds too.
- When on, its stored warnings, errors and corruption messages are printed to stderr
  after startup and when the renderer is dropped, then cleared.

## Consequences

The shaders are DXIL from the build now (APE-404). A run that wants the layer's
checks asks for them; its messages then reach stderr, not only a debugger.
