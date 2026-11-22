# Front faces are counter-clockwise on screen, and depth is reverse-Z with an infinite far plane

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`create_pso`, `DepthMode`), `crates/render/src/lib.rs` (`geometry`, `view_projection`, `screen_projection`, `frustum_planes`, `front_facing`, `NEAR`)
- Issues: none named

## Context

docs/CONVENTIONS.md fixes the world's axes but not the renderer's view space, winding or
depth. D3D's default front face is clockwise; with it, culling removed the ground and
track and showed the inside of every box (seen in a screenshot).

## Decision

- Every mesh runs counter-clockwise seen from outside (the side its normal points to),
  and the projections do not mirror, so faces towards the eye appear
  counter-clockwise on screen. The pipelines declare that the front face
  (`FrontCounterClockwise`). Counter-clockwise means as the viewer sees it (NDC y up),
  not the sign in y-down pixel coordinates. The winding tests in lib.rs and
  apex-track check it for every camera pose and both kinds of projection.
- View space is D3D's left-handed one (x right, y up, z into the screen).
- Depth is reverse-Z with an infinite far plane: even precision from the cockpit to the
  horizon. Nearer is greater; the clear value is 0. The sky is drawn at depth 0 and
  passes only where the clear value is left; decals are tested, not written, and lie
  on (just above) what they mark. The near plane is 0.05 m. With the far plane at
  infinity there is no far plane to cull against: the frustum has four sides and a
  near plane.

## Consequences

A mesh built clockwise disappears under culling; a projection that mirrors (a mirror's
image is drawn from the reflected eye, not with a mirrored matrix) would flip every
face.
