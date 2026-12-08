# Unity URP visuals: design and sources

The `unity-urp/` project (setup steps in [unity-urp/README.md](../unity-urp/README.md)) is the Unity frontend's render
setup. This note records why each setting is what it is. Research was done in December 2026.

## Why URP only
Unity is consolidating on one pipeline. HDRP gets no new features, is deprecated in Unity 7.0 and supported to the end
of 2029; Built-in is removed in 7.0
([Unity: the path to a single render pipeline in Unity 7](https://discussions.unity.com/t/the-path-to-a-single-render-pipeline-in-unity-7/1737908)).

## Version matrix (verified against Unity's public Graphics source, Dec 2026)
| Feature | 6.3 LTS | 6.7 (beta, next LTS) | 7.0 (alpha, Q1 2027) |
|---|---|---|---|
| Forward+ / Deferred+, GPU Resident Drawer, APV | yes | yes | yes |
| Screen Space Reflections | no | preview | yes |
| GTAO (volume-driven SSAO) | no (old SSAO) | preview | yes |
| AgX tonemapping | no | yes | yes |
| Surface Cache GI (realtime diffuse GI) | no | preview | yes |
| DLSS 4.5 / FSR 2-4 / MetalFX upscaler list | no (STP, FSR1) | yes | yes |
| Exposure volume | no | Fixed only | + physical light units, auto-exposure |
| Physical / dynamic sky | no | no | announced |
| Shadow settings in a volume | no | no | yes (asset properties removed) |
| Volumetric fog, shadow caching | no | hidden | planned for 7.x |
| Contact shadows, volumetric clouds | no | no | not announced |

Sources: [6.7 beta graphics thread](https://discussions.unity.com/t/graphics-updates-with-the-unity-6-7-beta-release-we-want-to-hear-your-feedback/1737140),
[Surface Cache GI preview](https://discussions.unity.com/t/surface-cache-gi-preview/1720494),
[SSR preview](https://discussions.unity.com/t/preview-of-screen-space-reflections-for-urp/1721494),
[GTAO preview](https://discussions.unity.com/t/preview-of-urp-ground-truth-ambient-occlusion-gtao/1724061),
[Upscaler framework](https://discussions.unity.com/t/upscaling-improvements-a-new-framework-and-more-upscalers-than-ever/1743195),
[Graphics repo 6000.7/staging](https://github.com/Unity-Technologies/Graphics/tree/6000.7/staging).

The editor setup touches every version-specific member by name (`RenderReflect`), so the same scripts compile on
6.3, 6.7 and 7.0 and turn on whatever the editor has. The project pins 6.7 because that is where URP's rendering
features land and it becomes the LTS.

## Principles
1. **A stable image without temporal accumulation.** The default is native resolution with MSAA 4x plus SMAA High.
   SSR, GTAO and Surface Cache GI run with their temporal filters off where the option exists. A car at 60 m/s smears
   history-based effects; this follows both Threat Interactive's handbook (avoid TAA dependence, use MSAA/SMAA) and
   Unity's guidance that SSR/GTAO temporal filters need motion vectors and add ghosting.
2. **Upscaling is a tier, not the baseline.** DLSS / FSR / STP sit behind the "Upscaled" tier at 67 % scale, never
   below 58 %. GPU occlusion culling is switched off in that tier because of the 6.7 beta bug where an upscaler plus
   occlusion culling hides visible objects.
3. **Static work is baked or cached.** Indirect light is baked into Adaptive Probe Volumes (no lightmap UVs, works
   with the GPU Resident Drawer). Reflection probes are baked and box-projected near geometry. Only the car's own
   probe is realtime, and it is time-sliced one face per frame.
4. **The CPU belongs to physics.** DriveChain's 2-4 kHz solver owns cores, so draw submission goes through the GPU
   Resident Drawer (static batching off, BRG variants kept) and per-object motion vectors are limited to the car.
5. **Off means off.** Effects are disabled by mode or state, not by intensity 0. Measured for Surface Cache GI:
   intensity 0 still costs about 95 % of the feature's GPU time
   ([indietooling](https://indietooling.com/posts/unity-surface-cache-gi-intensity)).
6. **Calibrated materials.** Albedo and smoothness ranges follow measured values (asphalt about 0.08-0.15 linear,
   concrete 0.3-0.4, road paint about 0.65). Wetness raises smoothness toward 0.97 and darkens porous albedo to about
   55 %, puddle areas first.

## Settings and where they come from
| Area | Setting | Reasoning |
|---|---|---|
| Path | Forward+ | MSAA support, per-pixel blending of any number of reflection probes, GPU Resident Drawer. Deferred cannot use MSAA. |
| AA | MSAA 4x + SMAA High | Geometric edges without history; SMAA catches shader aliasing. Guidebook default; TI handbook favours MSAA/SMAA over TAA. |
| Tonemap | AgX (6.7+), ACES fallback | AgX keeps hue on saturated lights and the sun disc. It is muted by design, so contrast +10 and saturation +8 are applied. |
| Exposure | Fixed 0 with sun ≈ 3.0 | URP has no auto-exposure before Unity 7. A sun of about 3.0 at exposure 0 matches a ~130 klux sun against the sky. |
| Sun colour | 2000 K at the horizon to 5800 K above ~50° | Follows the atmospheric path length; `SunController` also dims the sky and fog. |
| Shadows | 4 cascades, 4096, 300 m, splits 5 / 15 / 40 % | About 15 / 45 / 120 m cascade ends suits a chase camera. High soft shadows are a 7x7 tent. |
| GI | Baked APV, L2, per-pixel, sky occlusion | Static track lighting is cheapest baked. Surface Cache GI (Showcase tier) is for continuous time of day and replaces APV indirect while active. |
| Reflections | Baked box probes, car realtime probe (256 px, time-sliced), SSR full res on Ultra | SSR uses hierarchical marching, a Gaussian roughness filter, a minimum smoothness of 0.35 and no temporal filter. Probes cover off-screen rays. |
| AO | GTAO full res, compute, no temporal (6.7); SSAO High otherwise | Direct-lighting strength 0.25 keeps a contact-shadow look in sunlight, since URP has no contact shadows. |
| Motion blur | Camera and Objects, clamp 0.05, intensity scaled with speed | Per-object vectors keep the car sharp while the world streaks. |
| Bloom | Threshold 1.0, intensity 0.18, Dual filter | Only HDR highlights bloom (chrome glints, wet-road sun). No full-screen chromatic aberration. |
| Fog | Exp² 0.00045, colour from sun elevation | About 85 % transmittance at 1 km: aerial perspective until URP gets volumetric fog (7.x) or the CristianQiu add-on is used. |
| Car paint | Complex Lit clear coat 0.95 over a metallic 0.55 base with a 2 px flake detail normal | A two-layer BRDF without custom shaders, so SSR, probes and APV integration come from URP unchanged. |
| Road | 3 textures (albedo, normal, packed mask with smoothness and cavity AO) | Large-coverage materials dominate shading time (TI's NFS 2015 capture showed the road at about a third), so the road shader stays cheap: no parallax, wetness through the smoothness term. |

## Comparison with the Threat Interactive handbook
The handbook (an independent compilation of Threat Interactive's videos; it labels every claim unverified) and this
setup agree on most points:
- **Agree:** no TAA dependence (MSAA + SMAA default); cached and baked static work (APV, baked probes, time-sliced car
  probe); restrained post (bloom from HDR only, no full-screen chromatic aberration); cheap large-coverage materials;
  per-object motion vectors only on moving objects.
- **Partly agree:** TI favours half-resolution effects everywhere. Here the Ultra tier runs SSR and GTAO at full
  resolution without temporal filters, because half resolution without temporal reconstruction shimmers. The
  Performance and High tiers drop to half resolution.
- **Differ:** the Upscaled tier offers DLSS / FSR / STP. TI argues upscaling hides cost. It is kept as an option for
  weaker GPUs, never the default, and never below 58 % scale.

## Measure, don't assume
Every budget here is a starting point. Profile with the Frame Debugger and GPU timings (Unity Profiler, or RenderDoc /
Nsight) on target hardware. A reasonable 1440p budget on an RTX 3070-class GPU is about 12 ms: opaque 4.5, shadows
2.0, reflections 1.0, AO 0.6, transparents / decals 0.8, sky and fog 0.4, post 1.2, AA 0.5, headroom 1.0.

## Not done yet (next steps)
- **A real car model** with proper UVs and LODs. The rig is primitives so the pipeline can be judged without assets.
- **Track art:** scanned asphalt, kerbs and terrain; SpeedTree 9 or impostor vegetation beyond about 100 m.
- **Tyre marks** via DBuffer decals driven by DriveChain's per-wheel slip (the decal feature is already set up).
- **APV lighting scenarios** for dawn, noon and dusk, blended by `SunController`.
- **Unity 7 migration:** physical light units (lux / EV100), auto-exposure and the dynamic sky when 7.0 ships.
  The Shadows volume is already written.
- **Specular anti-aliasing** (Kaplanyan-style normal-variance roughness) needs a custom Shader Graph for asphalt and paint.

## Research files
The full research behind this note (Unity's official features with class and field names, about 70 GitHub URP
repositories with licences, community recipes, and the per-topic Threat Interactive comparison) is kept in the
project's research notes, not in this repository.
