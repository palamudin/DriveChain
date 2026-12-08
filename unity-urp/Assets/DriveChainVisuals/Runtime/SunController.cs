// SunController.cs - sun position, colour temperature and intensity from one elevation value, with the sky, fog
// colour and ambient probe kept consistent with it.
//
// Values are tuned for URP's non-physical light units at exposure 0: sun intensity about 3 at high noon matches a
// ~110-130 klux sun against the procedural sky. Unity 7 adds physical light units and auto-exposure, at which point
// this should switch to lux + EV100 (see docs/UNITY_URP_VISUALS.md).
// Changing the time of day invalidates baked APV indirect light: use APV lighting scenarios (dawn / noon / dusk) or
// the Showcase tier's Surface Cache GI for continuous time of day.
using UnityEngine;
using UnityEngine.Rendering;

namespace DriveChain.Visuals
{
    [ExecuteAlways]
    public class SunController : MonoBehaviour
    {
        [Range(-5, 90)] public float elevation = 38f;
        [Range(0, 360)] public float azimuth = 135f;
        public float noonIntensity = 3.0f;
        public Gradient fogByElevation;             // optional; a sensible default is used if empty
        public KeyCode stepKey = KeyCode.F4;
        public bool updateEnvironmentLighting = true;

        Light sun;
        float lastElevation = float.NaN, lastAzimuth = float.NaN;

        void OnEnable() { sun = GetComponent<Light>(); Apply(); }

        void Update()
        {
            if (Application.isPlaying && UnityEngine.Input.GetKeyDown(stepKey))
                elevation = elevation > 60 ? 4f : elevation < 10 ? 18f : elevation < 30 ? 38f : 65f;
            if (elevation != lastElevation || azimuth != lastAzimuth) Apply();
        }

        /// <summary>Approximate correlated colour temperature of direct sunlight vs. solar elevation.</summary>
        public static float SunKelvin(float elev)
        {
            if (elev <= 0) return 2000f;
            // ~2000 K at the horizon, ~3500 K at 10 deg, ~5000 K at 30 deg, ~5800 K above 50 deg
            return Mathf.Lerp(2000f, 5800f, 1f - Mathf.Exp(-elev / 14f));
        }

        public void Apply()
        {
            lastElevation = elevation; lastAzimuth = azimuth;
            transform.rotation = Quaternion.Euler(elevation, azimuth, 0);
            if (!sun) sun = GetComponent<Light>();
            if (!sun) return;
            // Air mass attenuation: intensity falls steeply in the last ~10 degrees.
            float s = Mathf.Sin(Mathf.Max(elevation, 0) * Mathf.Deg2Rad);
            float atten = Mathf.Clamp01(Mathf.Pow(s, 0.45f));
            sun.intensity = noonIntensity * atten;
            sun.useColorTemperature = true;
            sun.colorTemperature = SunKelvin(elevation);
            sun.color = Color.white;
            sun.shadows = elevation > -1 ? LightShadows.Soft : LightShadows.None;

            var fogCol = fogByElevation != null && fogByElevation.colorKeys.Length > 1
                ? fogByElevation.Evaluate(Mathf.Clamp01(elevation / 60f))
                : Color.Lerp(new Color(0.78f, 0.62f, 0.50f), new Color(0.66f, 0.74f, 0.84f), Mathf.Clamp01(elevation / 35f));
            RenderSettings.fogColor = fogCol * Mathf.Lerp(0.35f, 1f, atten);
            RenderSettings.sun = sun;
            if (RenderSettings.skybox && RenderSettings.skybox.HasProperty("_Exposure"))
                RenderSettings.skybox.SetFloat("_Exposure", Mathf.Lerp(0.35f, 1.3f, atten));
            if (updateEnvironmentLighting) DynamicGI.UpdateEnvironment();
        }
    }
}
