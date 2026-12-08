// DriveChainGraphicsTiers.cs - runtime graphics presets for the DriveChain URP showcase.
//
// Design rules (docs/UNITY_URP_VISUALS.md has the sources):
//   * Native resolution with MSAA + SMAA is the default image. No effect depends on temporal accumulation, so the
//     image is stable without TAA (the Threat Interactive position, and the guidebook's default).
//   * Upscaling (DLSS / FSR / STP on Unity 6.7+, STP / FSR1 on 6.3) is an opt-in tier for weaker GPUs.
//   * Turning an effect "off" sets its mode / state to disabled. Intensity 0 still pays most of the cost
//     (measured for Surface Cache GI).
//   * The physics thread owns the CPU, so the GPU Resident Drawer stays on to keep draw submission cheap.
//
// F2 cycles the tiers. The HUD (F1) shows the tier, CPU frame time and which optional URP features this Unity build has.
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace DriveChain.Visuals
{
    public enum GraphicsTier { Performance, High, Ultra, Showcase, Upscaled }

    [DefaultExecutionOrder(-500)]
    public class DriveChainGraphicsTiers : MonoBehaviour
    {
        public GraphicsTier tier = GraphicsTier.Ultra;
        public Volume globalVolume;
        public Camera targetCamera;
        public Transform surfaceCacheFocus;     // usually the car chassis
        public bool showHud = true;
        public KeyCode cycleKey = KeyCode.F2, hudKey = KeyCode.F1;

        UniversalRenderPipelineAsset runtimeAsset;
        RenderPipelineAsset previousQualityAsset;
        VolumeProfile profile;
        float smoothedMs;

        public static bool HasSSR => RenderReflect.FindType(RenderReflect.URP + "ScreenSpaceReflectionVolumeSettings") != null;
        public static bool HasGTAO => RenderReflect.FindType(RenderReflect.URP + "ScreenSpaceAmbientOcclusionVolumeOverride") != null;
        public static bool HasSurfaceCache => RenderReflect.FindType(RenderReflect.URP + "SurfaceCacheGIVolumeOverride") != null;
        public static bool HasAgX => System.Enum.IsDefined(typeof(TonemappingMode), "AgX");

        void Awake()
        {
            if (!targetCamera) targetCamera = Camera.main;
            // Work on a copy of the pipeline asset so play-mode changes never dirty the project asset.
            var src = GraphicsSettings.defaultRenderPipeline as UniversalRenderPipelineAsset;
            if (QualitySettings.renderPipeline is UniversalRenderPipelineAsset q) src = q;
            previousQualityAsset = QualitySettings.renderPipeline;
            if (src)
            {
                runtimeAsset = Instantiate(src);
                runtimeAsset.name = src.name + " (runtime)";
                QualitySettings.renderPipeline = runtimeAsset;
            }
            if (globalVolume) profile = globalVolume.profile;   // .profile instantiates a per-volume copy
            Apply(tier);
        }

        void OnDestroy()
        {
            if (runtimeAsset && QualitySettings.renderPipeline == runtimeAsset) QualitySettings.renderPipeline = previousQualityAsset;   // never leave the copy in project settings
            if (runtimeAsset) Destroy(runtimeAsset);
        }

        void Update()
        {
            if (UnityEngine.Input.GetKeyDown(cycleKey)) Apply((GraphicsTier)(((int)tier + 1) % 5));
            if (UnityEngine.Input.GetKeyDown(hudKey)) showHud = !showHud;
            smoothedMs = Mathf.Lerp(smoothedMs, Time.unscaledDeltaTime * 1000f, 0.05f);
        }

        public void Apply(GraphicsTier t)
        {
            tier = t;
            var a = runtimeAsset;
            bool upscaled = t == GraphicsTier.Upscaled;
            int msaa = t == GraphicsTier.Performance ? 2 : upscaled ? 1 : 4;
            int shadowRes = t == GraphicsTier.Performance ? 2048 : 4096;
            float shadowDist = t == GraphicsTier.Performance ? 150f : t == GraphicsTier.High ? 220f : 300f;

            if (a)
            {
                a.msaaSampleCount = msaa;
                a.renderScale = upscaled ? 0.67f : 1f;
                RenderReflect.SetMember(a, "scalingMode", upscaled ? 1 : 0);          // 6.7+: Upscaling, picks the first supported entry of the priority list
                RenderReflect.SetMember(a, "m_ScalingMode", upscaled ? 1 : 0);
                if (!upscaled && RenderReflect.GetMember(a, "m_ScalingMode") == null) RenderReflect.SetMember(a, "upscalingFilter", "Auto");
                if (upscaled && RenderReflect.GetMember(a, "m_ScalingMode") == null) RenderReflect.SetMember(a, "upscalingFilter", "STP");   // 6.3-6.6 path
                // Known 6.7 beta bug: GPU occlusion culling + an upscaler hides visible objects.
                RenderReflect.SetMember(a, "gpuResidentDrawerEnableOcclusionCullingInCameras", !upscaled);
                RenderReflect.SetMember(a, "mainLightShadowmapResolution", shadowRes);
                RenderReflect.SetMember(a, "shadowDistance", shadowDist);              // removed in Unity 7 (Shadows volume below)
            }

            if (targetCamera)
            {
                var cd = targetCamera.GetUniversalAdditionalCameraData();
                cd.antialiasing = upscaled ? AntialiasingMode.None : AntialiasingMode.SubpixelMorphologicalAntiAliasing;
                cd.antialiasingQuality = AntialiasingQuality.High;
                targetCamera.allowMSAA = msaa > 1;
            }

            if (profile)
            {
                // Unity 7: shadow distance lives in a Shadows volume override.
                var sh = RenderReflect.Get(profile, RenderReflect.URP + "ShadowsVolumeOverride");
                RenderReflect.SetParam(sh, "maxShadowDistance", shadowDist);

                var ssr = RenderReflect.Get(profile, RenderReflect.URP + "ScreenSpaceReflectionVolumeSettings");
                if (ssr)
                {
                    RenderReflect.SetParam(ssr, "mode", t == GraphicsTier.Performance ? "Disabled" : "OpaquesOnly");
                    RenderReflect.SetParam(ssr, "resolution", t >= GraphicsTier.Ultra && !upscaled ? "Full" : "Half");
                    RenderReflect.SetParam(ssr, "maxRaySteps", t >= GraphicsTier.Ultra ? 96 : 48);
                }

                var ao = RenderReflect.Get(profile, RenderReflect.URP + "ScreenSpaceAmbientOcclusionVolumeOverride");
                if (ao)
                {
                    RenderReflect.SetParam(ao, "quality", t == GraphicsTier.Performance ? "Medium" : "High");
                    RenderReflect.SetParam(ao, "downsample", t == GraphicsTier.Performance);
                }

                var scgi = RenderReflect.Get(profile, RenderReflect.URP + "SurfaceCacheGIVolumeOverride");
                if (scgi) RenderReflect.SetParam(scgi, "enabled", t == GraphicsTier.Showcase);   // Disabled stops the work; intensity 0 would not

                var dof = profile.TryGet(out DepthOfField d) ? d : null;
                if (dof) dof.mode.Override(t == GraphicsTier.Showcase ? DepthOfFieldMode.Bokeh : DepthOfFieldMode.Off);

                var mb = profile.TryGet(out MotionBlur m) ? m : null;
                if (mb) mb.quality.Override(t == GraphicsTier.Performance ? MotionBlurQuality.Low : MotionBlurQuality.High);
            }

            if (surfaceCacheFocus && globalVolume) SetSurfaceCacheFocus(globalVolume, surfaceCacheFocus.gameObject);
        }

        /// <summary>Points Surface Cache GI's cascades at the car (Volume.m_SceneObjectReference is internal in 6.7).</summary>
        public static void SetSurfaceCacheFocus(Volume v, GameObject focus)
        {
            RenderReflect.SetMember(v, "m_SceneObjectReference", focus);
        }

        void OnGUI()
        {
            if (!showHud) return;
            GUI.color = Color.white;
            GUILayout.BeginArea(new Rect(10, 10, 520, 120), GUI.skin.box);
            GUILayout.Label($"DriveChain URP  |  tier {tier} (F2)  |  {smoothedMs:F2} ms CPU frame  |  {1000f / Mathf.Max(smoothedMs, 0.01f):F0} fps");
            GUILayout.Label($"SSR {(HasSSR ? "yes" : "n/a")}   GTAO {(HasGTAO ? "yes" : "n/a")}   AgX {(HasAgX ? "yes" : "ACES fallback")}   Surface Cache GI {(HasSurfaceCache ? "yes" : "n/a")}");
            GUILayout.Label("F3 wet road   F4 time of day   F1 hide HUD");
            GUILayout.EndArea();
        }
    }
}
