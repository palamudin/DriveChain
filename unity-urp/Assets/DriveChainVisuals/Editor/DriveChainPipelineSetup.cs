// DriveChainPipelineSetup.cs - one-click URP configuration for the DriveChain showcase.
//
// Menu: DriveChain > Build AAA URP Setup. Creates (or rebuilds) under Assets/DriveChainGenerated:
//   Rendering/DriveChain_URP.asset            pipeline asset (Forward+, HDR, MSAA 4x, 4-cascade 4096 shadows, APV, GRD)
//   Rendering/DriveChain_Renderer.asset       Universal renderer + features (SSR, SSAO/GTAO, DBuffer decals, Surface Cache GI)
//   Rendering/DriveChain_Volume.asset         global post / lighting volume (AgX, bloom, motion blur, SSR, GTAO, ...)
// then the textures, materials and the proving-ground scene (DriveChainSceneBuilder).
//
// Every setting that only exists in newer Unity versions goes through RenderReflect, so this runs on 6.3 LTS and lights
// up SSR / GTAO / AgX / Surface Cache GI / the Shadows volume on 6.7 and 7.0. The console lists what was applied.
// docs/UNITY_URP_VISUALS.md explains every value and its source.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace DriveChain.Visuals.Editor
{
    [InitializeOnLoad]
    public static class DriveChainPipelineSetup
    {
        public const string Root = "Assets/DriveChainGenerated";
        public const string RenderingDir = Root + "/Rendering";
        public const string CarLayerName = "DriveChainCar";
        static readonly List<string> log = new List<string>();

        static DriveChainPipelineSetup()
        {
            EditorApplication.delayCall += () =>
            {
                if (Application.isBatchMode || GraphicsSettings.defaultRenderPipeline != null) return;
                if (SessionState.GetBool("DriveChain.SetupPrompted", false)) return;
                SessionState.SetBool("DriveChain.SetupPrompted", true);
                if (EditorUtility.DisplayDialog("DriveChain URP",
                        "No render pipeline is assigned yet. Build the DriveChain AAA URP setup now?\n\n" +
                        "This creates the URP asset, renderer, post-processing volume, procedural materials and the proving-ground scene " +
                        "under Assets/DriveChainGenerated.", "Build it", "Later"))
                    BuildAll();
            };
        }

        [MenuItem("DriveChain/Build AAA URP Setup (pipeline + scene)", priority = 0)]
        public static void BuildAll()
        {
            log.Clear();
            try
            {
                AssetDatabase.StartAssetEditing();
                EnsureFolders();
            }
            finally { AssetDatabase.StopAssetEditing(); }
            ConfigureProject();
            var asset = BuildPipeline(out var profile);
            DriveChainSceneBuilder.Build(asset, profile, log);
            Debug.Log("DriveChain URP setup done:\n  " + string.Join("\n  ", log));
        }

        [MenuItem("DriveChain/Rebuild Pipeline Only", priority = 1)]
        public static void BuildPipelineOnly()
        {
            log.Clear(); EnsureFolders(); ConfigureProject(); BuildPipeline(out _);
            Debug.Log("DriveChain URP pipeline rebuilt:\n  " + string.Join("\n  ", log));
        }

        public static void EnsureFolders()
        {
            foreach (var d in new[] { Root, RenderingDir, Root + "/Textures", Root + "/Materials", Root + "/Meshes", Root + "/Scenes" })
            {
                if (AssetDatabase.IsValidFolder(d)) continue;
                var parent = d.Substring(0, d.LastIndexOf('/'));
                AssetDatabase.CreateFolder(parent, d.Substring(d.LastIndexOf('/') + 1));
            }
        }

        static void Log(string s) => log.Add(s);

        // ------------------------------------------------------------------------------------------------ project

        static void ConfigureProject()
        {
            PlayerSettings.colorSpace = ColorSpace.Linear;
            GraphicsSettings.lightsUseLinearIntensity = true;
            GraphicsSettings.lightsUseColorTemperature = true;

            // Static batching off: required by Surface Cache GI and recommended with the GPU Resident Drawer.
            foreach (var t in new[] { BuildTarget.StandaloneWindows64, BuildTarget.StandaloneLinux64, BuildTarget.StandaloneOSX })
            {
                var m = typeof(PlayerSettings).GetMethod("SetStaticBatchingForPlatform", BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic);
                if (m != null) { m.Invoke(null, new object[] { t, false }); continue; }
                var legacy = typeof(PlayerSettings).GetMethod("SetBatchingForPlatform", BindingFlags.Static | BindingFlags.NonPublic);
                legacy?.Invoke(null, new object[] { t, 0, 0 });
            }
            Log("static batching off (Surface Cache GI + GPU Resident Drawer)");

            var egs = RenderReflect.FindType("UnityEditor.Rendering.EditorGraphicsSettings");
            if (egs != null)
            {
                SetStatic(egs, "batchRendererGroupShaderStrippingMode", "KeepAll", "BRG variants Keep All (GPU Resident Drawer)");
                SetStatic(egs, "defaultMeshBufferTarget", "Raw", "mesh buffer target Raw (Surface Cache GI, 6.7+)");
            }
            SetStatic(typeof(PlayerSettings), "allowHDRDisplaySupport", true, "HDR display output allowed");

            EnsureLayer(CarLayerName, 8);
        }

        static void SetStatic(Type t, string prop, object value, string what)
        {
            var p = t.GetProperty(prop, BindingFlags.Static | BindingFlags.Public);
            if (p == null || !p.CanWrite) { Log("skipped (not in this Unity): " + what); return; }
            if (RenderReflect.TryConvert(value, p.PropertyType, out var v)) { try { p.SetValue(null, v); Log(what); } catch (Exception e) { Log("failed: " + what + " " + e.Message); } }
        }

        public static int EnsureLayer(string name, int preferred)
        {
            int existing = LayerMask.NameToLayer(name);
            if (existing >= 0) return existing;
            var tm = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
            var layers = tm.FindProperty("layers");
            for (int i = preferred; i < 32; i++)
            {
                var el = layers.GetArrayElementAtIndex(i);
                if (string.IsNullOrEmpty(el.stringValue)) { el.stringValue = name; tm.ApplyModifiedProperties(); Log($"layer {i} = {name}"); return i; }
            }
            return 0;
        }

        // ------------------------------------------------------------------------------------------------ pipeline

        static UniversalRenderPipelineAsset BuildPipeline(out VolumeProfile profile)
        {
            string rdPath = RenderingDir + "/DriveChain_Renderer.asset", urpPath = RenderingDir + "/DriveChain_URP.asset";
            var rd = AssetDatabase.LoadAssetAtPath<UniversalRendererData>(rdPath);
            if (!rd)
            {
                rd = ScriptableObject.CreateInstance<UniversalRendererData>();
                AssetDatabase.CreateAsset(rd, rdPath);
            }
            // PostProcessData is still referenced by the renderer in 6.x; fill it if CreateInstance left it empty.
            if (RenderReflect.GetMember(rd, "postProcessData") == null)
            {
                var ppd = AssetDatabase.FindAssets("t:PostProcessData").Select(AssetDatabase.GUIDToAssetPath)
                    .Select(p => AssetDatabase.LoadAssetAtPath<ScriptableObject>(p)).FirstOrDefault(o => o);
                if (ppd) RenderReflect.SetMember(rd, "postProcessData", ppd);
            }
            rd.renderingMode = RenderingMode.ForwardPlus;    // MSAA-capable, per-pixel probe blending, GPU Resident Drawer
            Log("renderer: Forward+");
            ConfigureRendererFeatures(rd);
            EditorUtility.SetDirty(rd);

            var asset = AssetDatabase.LoadAssetAtPath<UniversalRenderPipelineAsset>(urpPath);
            if (!asset)
            {
                asset = UniversalRenderPipelineAsset.Create(rd);
                AssetDatabase.CreateAsset(asset, urpPath);
            }
            ConfigureAsset(asset);
            EditorUtility.SetDirty(asset);

            profile = BuildVolumeProfile();
            AssetDatabase.SaveAssets();

            GraphicsSettings.defaultRenderPipeline = asset;
            AssignToAllQualityLevels(asset);
            Log("pipeline assigned to Graphics and every Quality level");
            return asset;
        }

        static void ConfigureAsset(UniversalRenderPipelineAsset a)
        {
            a.supportsHDR = true;
            a.msaaSampleCount = 4;                 // geometric AA without temporal smear; SMAA on the camera covers shader aliasing
            a.renderScale = 1f;
            a.supportsCameraDepthTexture = true;
            a.supportsCameraOpaqueTexture = true;  // glass / heat haze / water refraction
            RenderReflect.SetMember(a, "mainLightShadowmapResolution", 4096);
            a.colorGradingMode = ColorGradingMode.HighDynamicRange;
            a.colorGradingLutSize = 64;
            a.useSRPBatcher = true;

            // Shadows: 300 m, 4 cascades split for a chase camera (about 15 / 45 / 120 m), wider blend at the last edge.
            RenderReflect.SetMember(a, "shadowDistance", 300f);
            RenderReflect.SetMember(a, "shadowCascadeCount", 4);
            RenderReflect.SetMember(a, "cascade4Split", new Vector3(0.05f, 0.15f, 0.40f));
            RenderReflect.SetMember(a, "cascadeBorder", 0.15f);
            RenderReflect.SetMember(a, "shadowDepthBias", 1.0f);
            RenderReflect.SetMember(a, "shadowNormalBias", 0.6f);
            RenderReflect.SetMember(a, "additionalLightsShadowmapResolution", 4096);
            RenderReflect.SetMember(a, "maxAdditionalLightsCount", 8);

            bool grd = RenderReflect.SetMember(a, "gpuResidentDrawerMode", "InstancedDrawing");
            RenderReflect.SetMember(a, "gpuResidentDrawerEnableOcclusionCullingInCameras", true);
            Log(grd ? "GPU Resident Drawer: instanced drawing + GPU occlusion culling" : "GPU Resident Drawer not available");

            var so = new SerializedObject(a);
            SetSO(so, "m_MainLightShadowsSupported", true);
            SetSO(so, "m_AdditionalLightShadowsSupported", true);
            SetSO(so, "m_SoftShadowsSupported", true);
            SetSO(so, "m_SoftShadowQuality", "High");              // 7x7 tent PCF
            SetSO(so, "m_ReflectionProbeBlending", true);
            SetSO(so, "m_ReflectionProbeBoxProjection", true);
            SetSO(so, "m_ReflectionProbeAtlas", true);
            SetSO(so, "m_LightProbeSystem", "ProbeVolumes");         // Adaptive Probe Volumes
            SetSO(so, "m_ProbeVolumeSHBands", "SphericalHarmonicsL2");
            SetSO(so, "m_SupportProbeVolumeScenarios", true);       // dawn / noon / dusk scenarios for time of day
            SetSO(so, "m_SupportProbeVolumeScenarioBlending", true);
            SetSO(so, "m_SupportProbeVolumeGPUStreaming", true);
            SetSO(so, "m_ShEvalMode", "PerPixel");
            SetSO(so, "m_EnableLODCrossFade", true);
            SetSO(so, "m_LODCrossFadeDitheringType", "BlueNoise");
            SetSO(so, "m_SupportsLightLayers", true);               // rendering layers: car-only lights, decal layers
            SetSO(so, "m_SupportScreenSpaceLensFlare", true);
            SetSO(so, "m_SupportDataDrivenLensFlare", true);
            SetSO(so, "m_MixedLightingSupported", true);
            SetSO(so, "m_UseFastSRGBLinearConversion", false);
            SetSO(so, "m_LightFalloffMode", "InverseSquared");      // 6.7+
            SetSO(so, "m_ScalingMode", "None");                     // 6.7+: native resolution; the Upscaled tier switches at runtime
            so.ApplyModifiedPropertiesWithoutUndo();
            Log("URP asset: HDR, MSAA 4x, HDR grading LUT 64, 4096 soft shadows (High), probe blending + box projection, APV L2 per-pixel");
        }

        static void AssignToAllQualityLevels(RenderPipelineAsset asset)
        {
            var qs = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/QualitySettings.asset").FirstOrDefault();
            if (!qs) return;
            var so = new SerializedObject(qs);
            var arr = so.FindProperty("m_QualitySettings");
            for (int i = 0; arr != null && i < arr.arraySize; i++)
            {
                var el = arr.GetArrayElementAtIndex(i);
                var rp = el.FindPropertyRelative("customRenderPipeline");
                if (rp != null) rp.objectReferenceValue = asset;
                var lod = el.FindPropertyRelative("lodBias");
                if (lod != null) lod.floatValue = Mathf.Max(lod.floatValue, 1.5f);
                var aniso = el.FindPropertyRelative("anisotropicTextures");
                if (aniso != null) aniso.intValue = 2;               // forced on: asphalt at grazing angles
            }
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        // ------------------------------------------------------------------------------------------------ renderer features

        static void ConfigureRendererFeatures(UniversalRendererData rd)
        {
            // Screen Space Reflections (6.7+): integrated into lighting (afterOpaque = false) so metallic / Fresnel are respected.
            var ssr = AddFeature(rd, RenderReflect.URP + "ScreenSpaceReflectionRendererFeature");
            if (ssr) RenderReflect.SetMember(ssr, "afterOpaque", false);

            // SSAO: on 6.7 the volume override drives it (GTAO); on 6.3-6.6 the feature settings do.
            var ao = AddFeature(rd, RenderReflect.URP + "ScreenSpaceAmbientOcclusion");
            if (ao)
            {
                var so = new SerializedObject(ao);
                SetSO(so, "m_Settings.Source", "DepthNormals");
                SetSO(so, "m_Settings.NormalSamples", "High");
                SetSO(so, "m_Settings.AOMethod", "BlueNoise");
                SetSO(so, "m_Settings.Downsample", false);
                SetSO(so, "m_Settings.AfterOpaque", false);
                SetSO(so, "m_Settings.Intensity", 0.6f);
                SetSO(so, "m_Settings.DirectLightingStrength", 0.25f);
                SetSO(so, "m_Settings.Radius", 0.45f);
                SetSO(so, "m_Settings.Samples", "High");
                SetSO(so, "m_Settings.BlurQuality", "High");
                SetSO(so, "m_Settings.Falloff", 120f);
                so.ApplyModifiedPropertiesWithoutUndo();
            }

            // Decals: DBuffer carries albedo + normal + metal/AO/smoothness, which tyre marks, oil and puddles need.
            var dec = AddFeature(rd, RenderReflect.URP + "DecalRendererFeature");
            if (dec)
            {
                var so = new SerializedObject(dec);
                SetSO(so, "m_Settings.technique", "DBuffer");
                SetSO(so, "m_Settings.dBufferSettings.surfaceData", "AlbedoNormalMAOS");
                SetSO(so, "m_Settings.maxDrawDistance", 400f);
                SetSO(so, "m_Settings.decalLayers", true);
                so.ApplyModifiedPropertiesWithoutUndo();
            }

            // Surface Cache GI (6.7+): added but switched off in the volume; the Showcase tier enables it.
            AddFeature(rd, RenderReflect.URP + "SurfaceCacheGIRendererFeature");
        }

        public static ScriptableRendererFeature AddFeature(ScriptableRendererData rd, string fullTypeName)
        {
            var t = RenderReflect.FindType(fullTypeName);
            string shortName = fullTypeName.Substring(fullTypeName.LastIndexOf('.') + 1);
            if (t == null) { Log("skipped (not in this Unity): " + shortName); return null; }
            var existing = rd.rendererFeatures.FirstOrDefault(f => f && f.GetType() == t);
            if (existing) { Log("feature present: " + shortName); return existing; }

            var feature = (ScriptableRendererFeature)ScriptableObject.CreateInstance(t);
            feature.name = shortName;
            AssetDatabase.AddObjectToAsset(feature, rd);
            AssetDatabase.TryGetGUIDAndLocalFileIdentifier(feature, out _, out long localId);
            var so = new SerializedObject(rd);
            var list = so.FindProperty("m_RendererFeatures");
            var map = so.FindProperty("m_RendererFeatureMap");
            list.arraySize++; list.GetArrayElementAtIndex(list.arraySize - 1).objectReferenceValue = feature;
            if (map != null) { map.arraySize++; map.GetArrayElementAtIndex(map.arraySize - 1).longValue = localId; }
            so.ApplyModifiedPropertiesWithoutUndo();
            EditorUtility.SetDirty(rd);
            Log("feature added: " + shortName);
            return feature;
        }

        // ------------------------------------------------------------------------------------------------ volume

        static VolumeProfile BuildVolumeProfile()
        {
            string path = RenderingDir + "/DriveChain_Volume.asset";
            var p = AssetDatabase.LoadAssetAtPath<VolumeProfile>(path);
            if (!p) { p = ScriptableObject.CreateInstance<VolumeProfile>(); AssetDatabase.CreateAsset(p, path); }
            string U = RenderReflect.URP;

            // Tonemapping: AgX (6.7+) handles saturated lights and the sun disc without ACES's hue skews; ACES before.
            var tm = RenderReflect.GetOrAdd(p, U + "Tonemapping");
            var mode = RenderReflect.SetParamFirst(tm, "mode", "AgX", "ACES");
            Log("tonemapping: " + mode);

            // AgX desaturates: a small saturation / contrast lift restores the look without clipping.
            var ca = RenderReflect.GetOrAdd(p, U + "ColorAdjustments");
            RenderReflect.SetParam(ca, "postExposure", 0f);
            RenderReflect.SetParam(ca, "contrast", "AgX".Equals(mode) ? 10f : 4f);
            RenderReflect.SetParam(ca, "saturation", "AgX".Equals(mode) ? 8f : 0f);

            var wb = RenderReflect.GetOrAdd(p, U + "WhiteBalance");
            RenderReflect.SetParam(wb, "temperature", 0f);

            // Bloom: physically driven (threshold at scene-referred 1.0, low intensity) - glints on chrome and wet road only.
            var bloom = RenderReflect.GetOrAdd(p, U + "Bloom");
            RenderReflect.SetParam(bloom, "threshold", 1.0f);
            RenderReflect.SetParam(bloom, "intensity", 0.18f);
            RenderReflect.SetParam(bloom, "scatter", 0.6f);
            RenderReflect.SetParam(bloom, "highQualityFiltering", true);
            RenderReflect.SetParamFirst(bloom, "filter", "Dual", "Kawase");
            RenderReflect.SetParam(bloom, "maxIterations", 7);

            var lens = RenderReflect.GetOrAdd(p, U + "ScreenSpaceLensFlare");
            RenderReflect.SetParam(lens, "intensity", 0.12f);
            RenderReflect.SetParam(lens, "streaksIntensity", 0f);

            // Motion blur: per-object vectors keep the car sharp while the world streaks; ChaseCamera scales it with speed.
            var mb = RenderReflect.GetOrAdd(p, U + "MotionBlur");
            RenderReflect.SetParam(mb, "mode", "CameraAndObjects");
            RenderReflect.SetParam(mb, "quality", "High");
            RenderReflect.SetParam(mb, "intensity", 0.3f);
            RenderReflect.SetParam(mb, "clamp", 0.05f);

            var vig = RenderReflect.GetOrAdd(p, U + "Vignette");
            RenderReflect.SetParam(vig, "intensity", 0.16f);
            RenderReflect.SetParam(vig, "smoothness", 0.45f);

            var grain = RenderReflect.GetOrAdd(p, U + "FilmGrain");
            RenderReflect.SetParam(grain, "type", "Thin1");
            RenderReflect.SetParam(grain, "intensity", 0.06f);
            RenderReflect.SetParam(grain, "response", 0.85f);

            var dof = RenderReflect.GetOrAdd(p, U + "DepthOfField");
            RenderReflect.SetParam(dof, "mode", "Off");               // Showcase tier: Bokeh for replays / photo mode
            RenderReflect.SetParam(dof, "focusDistance", 6f);
            RenderReflect.SetParam(dof, "aperture", 4f);
            RenderReflect.SetParam(dof, "focalLength", 50f);
            RenderReflect.SetParam(dof, "bladeCount", 7);

            // ---- 6.7+: SSR, GTAO, Surface Cache GI, fixed exposure. Temporal filters stay off: the image must not
            // depend on history (no ghosting behind a fast car).
            var ssr = RenderReflect.GetOrAdd(p, U + "ScreenSpaceReflectionVolumeSettings");
            if (ssr)
            {
                RenderReflect.SetParam(ssr, "mode", "OpaquesOnly");
                RenderReflect.SetParam(ssr, "reflectionStrength", 1f);
                RenderReflect.SetParam(ssr, "resolution", "Full");
                RenderReflect.SetParam(ssr, "upscalingMethod", "Bilateral");
                RenderReflect.SetParam(ssr, "marchingMethod", "Hierarchical");
                RenderReflect.SetParam(ssr, "maxRaySteps", 96);
                RenderReflect.SetParam(ssr, "roughnessFilter", "GaussianBlur");
                RenderReflect.SetParam(ssr, "minimumSmoothness", 0.35f);
                RenderReflect.SetParam(ssr, "reflectSky", true);
                RenderReflect.SetParam(ssr, "temporalFiltering", false);
                RenderReflect.SetParam(ssr, "clampReflectedColor", true);
                Log("SSR: full res, hierarchical, Gaussian rough filter, no temporal");
            }
            var gtao = RenderReflect.GetOrAdd(p, U + "ScreenSpaceAmbientOcclusionVolumeOverride");
            if (gtao)
            {
                RenderReflect.SetParam(gtao, "mode", "GTAO");
                RenderReflect.SetParam(gtao, "quality", "High");
                RenderReflect.SetParam(gtao, "intensity", 0.6f);
                RenderReflect.SetParam(gtao, "radius", 0.6f);
                RenderReflect.SetParam(gtao, "directLightingStrength", 0.25f);
                RenderReflect.SetParam(gtao, "downsample", false);
                RenderReflect.SetParam(gtao, "temporalFilter", false);
                RenderReflect.SetParam(gtao, "useComputeShader", true);
                Log("GTAO: full res, compute, no temporal");
            }
            var scgi = RenderReflect.GetOrAdd(p, U + "SurfaceCacheGIVolumeOverride");
            if (scgi)
            {
                RenderReflect.SetParam(scgi, "enabled", false);          // baked APV by default; Showcase tier turns this on
                RenderReflect.SetParam(scgi, "volumeSize", 256f);
                RenderReflect.SetParam(scgi, "volumeCascadeCount", 4);
                RenderReflect.SetParam(scgi, "screenFilteringDenoisingPassCount", 2);
                Log("Surface Cache GI: present, disabled by default");
            }
            var exp = RenderReflect.GetOrAdd(p, U + "ExposureVolume");
            if (exp) { RenderReflect.SetParam(exp, "mode", "Fixed"); RenderReflect.SetParam(exp, "fixedExposure", 0f); }

            // Unity 7: shadow distance and cascades move into a Shadows volume.
            var sh = RenderReflect.GetOrAdd(p, U + "ShadowsVolumeOverride");
            if (sh)
            {
                RenderReflect.SetParam(sh, "maxShadowDistance", 300f);
                RenderReflect.SetParam(sh, "cascadeCount", 4);
                RenderReflect.SetParam(sh, "cascadeSplit0", 0.05f);
                RenderReflect.SetParam(sh, "cascadeSplit1", 0.15f);
                RenderReflect.SetParam(sh, "cascadeSplit2", 0.40f);
                Log("Shadows volume (Unity 7) configured");
            }

            foreach (var c in p.components)
            {
                if (!c) continue;
                c.hideFlags = HideFlags.HideInInspector | HideFlags.HideInHierarchy;
                if (!AssetDatabase.Contains(c)) AssetDatabase.AddObjectToAsset(c, p);
                EditorUtility.SetDirty(c);
            }
            EditorUtility.SetDirty(p);
            return p;
        }

        // ------------------------------------------------------------------------------------------------ SerializedObject helper

        /// <summary>Sets a serialized property by path; enums accept a name. Missing properties are skipped (older/newer URP).</summary>
        public static bool SetSO(SerializedObject so, string path, object value)
        {
            var sp = so.FindProperty(path);
            if (sp == null) { log.Add("skipped (not in this URP): " + path); return false; }
            switch (sp.propertyType)
            {
                case SerializedPropertyType.Boolean: sp.boolValue = Convert.ToBoolean(value); return true;
                case SerializedPropertyType.Float: sp.floatValue = Convert.ToSingle(value); return true;
                case SerializedPropertyType.Integer:
                    if (value is string) return false;
                    sp.intValue = Convert.ToInt32(value); return true;
                case SerializedPropertyType.Enum:
                    if (value is string s)
                    {
                        int idx = Array.FindIndex(sp.enumNames, n => string.Equals(n, s, StringComparison.OrdinalIgnoreCase));
                        if (idx < 0) { log.Add($"skipped (no enum value {s}): {path}"); return false; }
                        sp.enumValueIndex = idx; return true;
                    }
                    sp.intValue = Convert.ToInt32(value); return true;
                case SerializedPropertyType.ObjectReference: sp.objectReferenceValue = value as UnityEngine.Object; return true;
                default: return false;
            }
        }
    }
}
