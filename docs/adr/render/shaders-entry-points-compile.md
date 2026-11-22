# Lit meshes are drawn in groups, each with a specialised pixel shader entry point written for DXC's codegen

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`Lit`, `Lit::entry`, `Lit::of`, `Lit::shades`, `Lit::for_detail`, `ScenePipelines::lit`), `crates/render/src/shaders.hlsl` (`LIT_*`, `of_kinds`, `shade_lit`, `ps_lit_*`, `decode_alpha`, `ripples`, `shade_foliage`, `ps_ao`, `ps_composite`)
- Issues: APE-146, APE-156, APE-404, APE-407

## Context

The lit pixel shader handles every detail kind (`Detail` in lib.rs).
One entry point for every kind held a copy of the lighting per kind once
the compiler inlined every call. Compile time and GPU time both depend
on how much of it each entry point holds, and HLSL 2021 changed how some
operators compile.

## Decision

**One entry point per draw group.** The lit meshes are drawn in groups
(cars, scenery, track, terrain, grass: `Lit` in d3d12.rs), each with an
entry point of its own (`ps_lit_*`) that shades only the detail kinds
the group draws: a constant bit set (`LIT_*` in shaders.hlsl). A mesh of
a kind its group's entry point does not shade is drawn with the pipeline
of the group that does (`Lit::for_detail`); the kinds with no lit
shading of their own are shaded as grass, whose entry point takes them.
`of_kinds(left, kind, set)` is false where none of `set` is left and
true where nothing else is, so the compiler keeps only the entry point's
own paths and drops their tests where they cannot fail.

Measured:

- With FXC, one entry point for every kind took 1.75 s to compile, most
  of a cold start (APE-146); split, the longest took under one, each as
  specialised as before (APE-156).
- DXC now builds them with the crate, in about 0.25 s each (APE-404),
  and the split still pays on the GPU: each holds only its own group's
  paths, specialised. One entry point for every kind in one pipeline
  cost the bench's scene pass 0.020-0.023 ms (+4 %), most of it the
  terrain (+19 %) and the scenery (+5 %) (APE-407).

**No short-circuit branches where they cost.** HLSL 2021's `?:`, `&&`
and `||` branch. Where both sides are cheap, `select`, `and` and `or`
are used instead: per sample in the composite (`decode_alpha`), and in
the AO's normal choice, where the branching operators cost the AO pass
3 %. In the composite, sample 0 is loaded once for the test and the loop:
in the `&&` it was loaded twice and the post pass took 9 % longer at
4 samples (APE-407).

**Loops versus unrolling, measured per case.**

- `ripples` keeps its loops: unrolled into each of the four wet surfaces
  of `shade_surface`, the eight cells made FXC's compile 0.2 s longer
  (APE-146), and with DXC they make `ps_lit_track` 8 kB larger
  (21.6 -> 29.8 kB) for the same GPU time, in rain too (APE-407).
- `shade_foliage` makes five `noise3` calls (the clumps, the leaves and
  the bump's three axes), not the loop that FXC compiled faster
  (APE-146); built with DXC, the two take the same GPU time (APE-407).

## Consequences

A new detail kind is added to a group's `LIT_*` list (or joins the
grass's) and to `Lit::of`; the tests check every kind is drawn by a
pipeline that shades it. A change between loop and unrolled form should
be measured on DXIL size and GPU time.
