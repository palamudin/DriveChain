// RoadWetness.cs - drives wet-road appearance on stock URP Lit materials.
//
// Physically, water fills the micro-roughness (smoothness rises toward 0.95) and darkens porous albedo (roughly x0.5
// for asphalt, Lagarde's "water drop" notes). The road's mask map alpha already holds the puddle / low-spot pattern,
// and Lit multiplies it by _Smoothness, so raising _Smoothness makes puddles mirror-like first while the crowns stay
// satin. SSR (6.7+) and the box-projected probes supply what the wet road reflects.
// Original values are restored on disable, so play mode never leaves material assets changed.
using UnityEngine;

namespace DriveChain.Visuals
{
    public class RoadWetness : MonoBehaviour
    {
        [Range(0, 1)] public float wetness;
        public Material[] porousMaterials;     // asphalt, concrete, kerbs
        public float wetSmoothness = 0.97f, wetDarken = 0.55f;
        public KeyCode toggleKey = KeyCode.F3;
        public float transitionSpeed = 0.5f;

        static readonly int SmoothId = Shader.PropertyToID("_Smoothness");
        static readonly int ColorId = Shader.PropertyToID("_BaseColor");
        static readonly int GlobalId = Shader.PropertyToID("_DC_Wetness");
        float[] drySmooth; Color[] dryColor;
        float target, applied = -1;

        void OnEnable()
        {
            int n = porousMaterials?.Length ?? 0;
            drySmooth = new float[n]; dryColor = new Color[n];
            for (int i = 0; i < n; i++)
            {
                var m = porousMaterials[i]; if (!m) continue;
                drySmooth[i] = m.HasProperty(SmoothId) ? m.GetFloat(SmoothId) : 0.5f;
                dryColor[i] = m.HasProperty(ColorId) ? m.GetColor(ColorId) : Color.white;
            }
            target = wetness; applied = -1;
        }

        void OnDisable() { Set(0); applied = -1; }

        void Update()
        {
            if (UnityEngine.Input.GetKeyDown(toggleKey)) target = target > 0.5f ? 0f : 1f;
            wetness = Mathf.MoveTowards(wetness, target, transitionSpeed * Time.deltaTime);
            if (!Mathf.Approximately(wetness, applied)) Set(wetness);
        }

        void Set(float w)
        {
            applied = w;
            Shader.SetGlobalFloat(GlobalId, w);
            if (porousMaterials == null || drySmooth == null) return;
            for (int i = 0; i < porousMaterials.Length && i < drySmooth.Length; i++)
            {
                var m = porousMaterials[i]; if (!m) continue;
                if (m.HasProperty(SmoothId)) m.SetFloat(SmoothId, Mathf.Lerp(drySmooth[i], wetSmoothness, w));
                if (m.HasProperty(ColorId))
                {
                    var c = dryColor[i]; float d = Mathf.Lerp(1f, wetDarken, w);
                    m.SetColor(ColorId, new Color(c.r * d, c.g * d, c.b * d, c.a));
                }
            }
        }
    }
}
