// DriveChainContent.cs - procedural, physically calibrated textures and URP materials for the proving ground and car.
//
// No third-party texture packs: every map is generated here (tileable fBm / cellular noise) so the repository stays
// licence-clean, and the albedo / smoothness ranges follow measured values:
//   asphalt  albedo 0.08-0.15 linear (worn), smoothness 0.2-0.35 dry; aggregate stones lighter and slightly polished
//   grass    albedo ~0.08-0.12 linear, rough
//   concrete albedo ~0.30-0.40 linear
//   road paint albedo ~0.65 linear (retro-reflective beads ignored)
//   car paint: Complex Lit clear coat (coat smoothness 0.95) over a metallic base with a flake detail normal
// Replace any of these with scanned materials later; the material setup (mask map layout, wetness hookup) stays.
using System;
using System.IO;
using UnityEditor;
using UnityEngine;

namespace DriveChain.Visuals.Editor
{
    public class DriveChainMaterials
    {
        public Material asphalt, roadPaint, grass, concrete, galvanized, carPaint, tyre, rim, carGlass, chrome, headlight, tailLight, buildingGlass, darkTrim, skybox;
    }

    public static class DriveChainContent
    {
        const string TexDir = DriveChainPipelineSetup.Root + "/Textures";
        const string MatDir = DriveChainPipelineSetup.Root + "/Materials";

        public static DriveChainMaterials Build()
        {
            int N = 1024;
            // ------------------------------------------------ asphalt (one tile = 3 m)
            var asphAlb = new Color[N * N]; var asphH = new float[N * N]; var asphMask = new Color[N * N];
            for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
            {
                float u = (float)x / N, v = (float)y / N;
                float stones = Cellular(u, v, 260, 11);                  // ~11 mm aggregate
                float stoneMask = Smooth(0.62f, 0.25f, stones);           // 1 inside a stone
                float fine = Fbm(u, v, 512, 3, 5);
                float wear = Fbm(u, v, 3, 4, 21);                         // metre-scale patches / tyre polish
                float speck = Hash(x, y, 77);
                float binder = 0.26f + 0.05f * fine;
                float stone = 0.40f + 0.16f * Hash((int)(u * 260), (int)(v * 260), 3);
                float a = Mathf.Lerp(binder, stone, stoneMask * 0.85f) + (wear - 0.5f) * 0.06f + (speck > 0.995f ? 0.18f : 0f);
                a = Mathf.Clamp(a, 0.18f, 0.62f);                         // sRGB: 0.18..0.62 = linear ~0.03..0.34
                asphAlb[y * N + x] = new Color(a, a * 0.99f, a * 0.97f, 1);
                asphH[y * N + x] = stoneMask * 0.8f + fine * 0.2f;
                float puddle = 1f - Smooth(0.64f, 0.08f, Fbm(u, v, 2, 4, 99)); // low spots (~10 %) that wet first and stay wet
                float smooth = Mathf.Lerp(0.55f, 0.75f, stoneMask) + (wear - 0.5f) * 0.1f;
                smooth = Mathf.Lerp(smooth, 1f, puddle);
                float cavity = Mathf.Lerp(0.75f, 1f, stoneMask * 0.7f + fine * 0.3f);
                asphMask[y * N + x] = new Color(0, cavity, 0, Mathf.Clamp01(smooth));
            }
            var tAsphA = SaveTex("T_Asphalt_Albedo", asphAlb, N, true, false);
            var tAsphN = SaveTex("T_Asphalt_Normal", HeightToNormal(asphH, N, 3.0f), N, false, true);
            var tAsphM = SaveTex("T_Asphalt_Mask", asphMask, N, false, false);

            // ------------------------------------------------ grass (one tile = 4 m)
            var grA = new Color[N * N]; var grH = new float[N * N]; var grM = new Color[N * N];
            for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
            {
                float u = (float)x / N, v = (float)y / N;
                float blades = Fbm(u, v, 256, 3, 41), patch = Fbm(u, v, 4, 4, 42), dry = 1f - Smooth(0.6f, 0.15f, Fbm(u, v, 3, 3, 43));
                var green = new Color(0.25f, 0.33f, 0.13f) * (0.8f + 0.4f * blades) * (0.9f + 0.2f * patch);
                var brown = new Color(0.36f, 0.32f, 0.20f) * (0.85f + 0.3f * blades);
                grA[y * N + x] = Color.Lerp(green, brown, dry * 0.6f);
                grH[y * N + x] = blades;
                grM[y * N + x] = new Color(0, Mathf.Lerp(0.6f, 1f, blades), 0, 0.25f + 0.1f * blades);
            }
            var tGrA = SaveTex("T_Grass_Albedo", grA, N, true, false);
            var tGrN = SaveTex("T_Grass_Normal", HeightToNormal(grH, N, 1.5f), N, false, true);
            var tGrM = SaveTex("T_Grass_Mask", grM, N, false, false);

            // ------------------------------------------------ concrete (one tile = 2 m)
            int C = 512;
            var coA = new Color[C * C]; var coH = new float[C * C]; var coM = new Color[C * C];
            for (int y = 0; y < C; y++)
            for (int x = 0; x < C; x++)
            {
                float u = (float)x / C, v = (float)y / C;
                float n = Fbm(u, v, 64, 4, 61), stain = Fbm(u, v, 2, 3, 62), pit = Hash(x, y, 63) > 0.985f ? 1 : 0;
                float a = 0.58f + 0.08f * (n - 0.5f) - 0.08f * (1f - Smooth(0.6f, 0.2f, stain)) - 0.15f * pit;
                coA[y * C + x] = new Color(a, a * 0.99f, a * 0.96f);
                coH[y * C + x] = n - pit * 0.5f;
                coM[y * C + x] = new Color(0, 1f - 0.4f * pit, 0, 0.35f + 0.1f * n);
            }
            var tCoA = SaveTex("T_Concrete_Albedo", coA, C, true, false);
            var tCoN = SaveTex("T_Concrete_Normal", HeightToNormal(coH, C, 1.0f), C, false, true);
            var tCoM = SaveTex("T_Concrete_Mask", coM, C, false, false);

            // ------------------------------------------------ metallic flake normal (car paint detail)
            int F = 512;
            var flake = new Color[F * F];
            for (int y = 0; y < F; y++)
            for (int x = 0; x < F; x++)
            {
                int cx = x / 2, cy = y / 2;                             // 2x2 px flakes at 40x tiling ~ 0.1 mm-scale glitter
                float h1 = Hash(cx, cy, 81), h2 = Hash(cx, cy, 82);
                float tilt = 0.35f * Mathf.Sqrt(h1), ang = h2 * Mathf.PI * 2;
                var n = new Vector3(Mathf.Cos(ang) * tilt, Mathf.Sin(ang) * tilt, 1).normalized;
                flake[y * F + x] = new Color(n.x * 0.5f + 0.5f, n.y * 0.5f + 0.5f, n.z * 0.5f + 0.5f, 1);
            }
            var tFlake = SaveTex("T_CarPaint_FlakeNormal", flake, F, false, true);

            // ------------------------------------------------ materials
            var m = new DriveChainMaterials();
            m.asphalt = Lit("M_Asphalt", new Color(1, 1, 1), 0f, 0.42f, tAsphA, tAsphN, 1.0f, tAsphM, 3f);
            m.roadPaint = Lit("M_RoadPaint", new Color(0.88f, 0.88f, 0.86f), 0f, 0.45f, null, tAsphN, 0.5f, tAsphM, 3f);
            m.grass = Lit("M_Grass", Color.white, 0f, 1f, tGrA, tGrN, 0.8f, tGrM, 4f);
            m.concrete = Lit("M_Concrete", Color.white, 0f, 0.8f, tCoA, tCoN, 0.7f, tCoM, 2f);
            m.galvanized = Lit("M_GalvanizedSteel", new Color(0.66f, 0.67f, 0.66f), 1f, 0.58f, null, null, 0, null, 1);
            m.tyre = Lit("M_Tyre", new Color(0.11f, 0.11f, 0.11f), 0f, 0.32f, null, null, 0, null, 1);
            m.rim = Lit("M_Rim", new Color(0.80f, 0.80f, 0.80f), 1f, 0.82f, null, null, 0, null, 1);
            m.chrome = Lit("M_Chrome", new Color(0.95f, 0.95f, 0.95f), 1f, 0.96f, null, null, 0, null, 1);
            m.darkTrim = Lit("M_DarkTrim", new Color(0.05f, 0.05f, 0.05f), 0f, 0.45f, null, null, 0, null, 1);
            m.buildingGlass = Lit("M_BuildingGlass", new Color(0.04f, 0.05f, 0.06f), 0.2f, 0.96f, null, null, 0, null, 1);
            m.headlight = Lit("M_Headlight", new Color(0.9f, 0.9f, 0.9f), 0f, 0.95f, null, null, 0, null, 1);
            Emissive(m.headlight, new Color(1f, 0.96f, 0.9f) * 8f);
            m.tailLight = Lit("M_TailLight", new Color(0.5f, 0.02f, 0.02f), 0f, 0.9f, null, null, 0, null, 1);
            Emissive(m.tailLight, new Color(1f, 0.05f, 0.02f) * 3f);
            m.carGlass = Lit("M_CarGlass", new Color(0.02f, 0.025f, 0.03f, 0.35f), 0f, 0.98f, null, null, 0, null, 1);
            MakeTransparentPremultiplied(m.carGlass);
            m.carPaint = CarPaint("M_CarPaint", new Color(0.55f, 0.03f, 0.03f), tFlake);

            m.skybox = Load("M_Sky", Shader.Find("Skybox/Procedural"));
            m.skybox.SetFloat("_SunDisk", 2);              // high quality
            m.skybox.SetFloat("_SunSize", 0.03f);
            m.skybox.SetFloat("_SunSizeConvergence", 6f);
            m.skybox.SetFloat("_AtmosphereThickness", 0.9f);
            m.skybox.SetColor("_SkyTint", new Color(0.5f, 0.5f, 0.5f));
            m.skybox.SetColor("_GroundColor", new Color(0.30f, 0.29f, 0.27f));
            m.skybox.SetFloat("_Exposure", 1.2f);
            EditorUtility.SetDirty(m.skybox);

            AssetDatabase.SaveAssets();
            return m;
        }

        // ================================================================================================ materials

        static Material Load(string name, Shader shader)
        {
            string path = $"{MatDir}/{name}.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (!mat) { mat = new Material(shader) { name = name }; AssetDatabase.CreateAsset(mat, path); }
            else if (mat.shader != shader) mat.shader = shader;
            return mat;
        }

        static Material Lit(string name, Color baseColor, float metallic, float smoothness, Texture2D albedo, Texture2D normal, float normalScale, Texture2D mask, float tileMetres)
        {
            var mat = Load(name, Shader.Find("Universal Render Pipeline/Lit"));
            mat.SetColor("_BaseColor", baseColor);
            mat.SetFloat("_Metallic", metallic);
            mat.SetFloat("_Smoothness", smoothness);
            mat.SetFloat("_SpecularHighlights", 1);
            mat.SetFloat("_EnvironmentReflections", 1);
            if (albedo) mat.SetTexture("_BaseMap", albedo);
            if (normal) { mat.SetTexture("_BumpMap", normal); mat.SetFloat("_BumpScale", normalScale); }
            if (mask)
            {
                mat.SetTexture("_MetallicGlossMap", mask);      // R metallic, A smoothness (x _Smoothness)
                mat.SetTexture("_OcclusionMap", mask);          // G cavity occlusion
                mat.SetFloat("_OcclusionStrength", 1f);
                mat.SetFloat("_SmoothnessTextureChannel", 0);
            }
            // UVs from the generated meshes are in metres; tile so one texture covers tileMetres.
            var scale = new Vector2(1f / tileMetres, 1f / tileMetres);
            mat.SetTextureScale("_BaseMap", scale);
            mat.mainTextureScale = scale;
            FixKeywords(mat);
            return mat;
        }

        static Material CarPaint(string name, Color baseColor, Texture2D flake)
        {
            var shader = Shader.Find("Universal Render Pipeline/Complex Lit") ?? Shader.Find("Universal Render Pipeline/Lit");
            var mat = Load(name, shader);
            mat.SetColor("_BaseColor", baseColor);
            mat.SetFloat("_Metallic", 0.55f);                  // metallic base coat
            mat.SetFloat("_Smoothness", 0.62f);                // base coat is rough-ish; the clear coat gives the mirror layer
            mat.SetFloat("_ClearCoat", 1f);
            mat.SetFloat("_ClearCoatMask", 1f);
            mat.SetFloat("_ClearCoatSmoothness", 0.95f);
            if (flake)
            {
                mat.SetTexture("_DetailNormalMap", flake);
                mat.SetFloat("_DetailNormalMapScale", 0.2f);
                mat.SetTextureScale("_DetailAlbedoMap", new Vector2(40, 40));   // detail maps share _DetailAlbedoMap_ST
                mat.SetFloat("_DetailAlbedoMapScale", 1f);
            }
            FixKeywords(mat);
            mat.EnableKeyword("_CLEARCOAT");
            if (flake) mat.EnableKeyword("_DETAIL_MULX2");
            return mat;
        }

        static void Emissive(Material mat, Color hdr)
        {
            mat.SetColor("_EmissionColor", hdr);
            mat.EnableKeyword("_EMISSION");
            mat.globalIlluminationFlags = MaterialGlobalIlluminationFlags.None;
        }

        static void MakeTransparentPremultiplied(Material mat)
        {
            mat.SetFloat("_Surface", 1);                        // Transparent
            mat.SetFloat("_Blend", 1);                          // Premultiply: reflections stay at full strength, tint by alpha
            mat.SetFloat("_ZWrite", 0);
            FixKeywords(mat);
            mat.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
        }

        /// <summary>Runs URP's own keyword / blend-state setup (BaseShaderGUI + LitGUI + LitDetailGUI) so materials made
        /// from script render exactly like materials edited in the inspector. Falls back to setting the common keywords.</summary>
        static void FixKeywords(Material mat)
        {
            const string ns = "UnityEditor.Rendering.Universal.ShaderGUI.";
            var baseGui = RenderReflect.FindType(ns + "BaseShaderGUI");
            var litGui = RenderReflect.FindType(ns + "LitGUI");
            var detailGui = RenderReflect.FindType(ns + "LitDetailGUI");
            try
            {
                var setKw = baseGui?.GetMethod("SetMaterialKeywords", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
                var litKw = litGui?.GetMethod("SetMaterialKeywords", new[] { typeof(Material) });
                var detKw = detailGui?.GetMethod("SetMaterialKeywords", new[] { typeof(Material) });
                if (setKw != null && setKw.GetParameters().Length == 3)
                {
                    Action<Material> a = litKw != null ? (Action<Material>)Delegate.CreateDelegate(typeof(Action<Material>), litKw) : null;
                    Action<Material> b = detKw != null ? (Action<Material>)Delegate.CreateDelegate(typeof(Action<Material>), detKw) : null;
                    setKw.Invoke(null, new object[] { mat, a, b });
                    EditorUtility.SetDirty(mat);
                    return;
                }
            }
            catch (Exception e) { Debug.LogWarning("DriveChain: URP keyword setup fell back to manual keywords: " + e.Message); }

            if (mat.GetTexture("_BumpMap")) mat.EnableKeyword("_NORMALMAP");
            if (mat.GetTexture("_MetallicGlossMap")) mat.EnableKeyword("_METALLICSPECGLOSSMAP");
            if (mat.GetTexture("_OcclusionMap")) mat.EnableKeyword("_OCCLUSIONMAP");
            EditorUtility.SetDirty(mat);
        }

        // ================================================================================================ textures

        static Texture2D SaveTex(string name, Color[] px, int n, bool srgb, bool normal)
        {
            string path = $"{TexDir}/{name}.png";
            var tex = new Texture2D(n, n, TextureFormat.RGBA32, false, !srgb);
            tex.SetPixels(px); tex.Apply();
            File.WriteAllBytes(path, tex.EncodeToPNG());
            UnityEngine.Object.DestroyImmediate(tex);
            AssetDatabase.ImportAsset(path, ImportAssetOptions.ForceUpdate);
            var imp = (TextureImporter)AssetImporter.GetAtPath(path);
            imp.textureType = normal ? TextureImporterType.NormalMap : TextureImporterType.Default;
            imp.sRGBTexture = srgb;
            imp.mipmapEnabled = true;
            imp.mipmapFilter = TextureImporterMipFilter.KaiserFilter;
            imp.wrapMode = TextureWrapMode.Repeat;
            imp.filterMode = FilterMode.Trilinear;
            imp.anisoLevel = 16;
            imp.maxTextureSize = 2048;
            imp.textureCompression = TextureImporterCompression.CompressedHQ;   // BC7 / BC5 on desktop
            imp.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }

        static Color[] HeightToNormal(float[] h, int n, float strength)
        {
            var o = new Color[n * n];
            for (int y = 0; y < n; y++)
            for (int x = 0; x < n; x++)
            {
                float l = h[y * n + (x + n - 1) % n], r = h[y * n + (x + 1) % n];
                float d = h[((y + n - 1) % n) * n + x], u = h[((y + 1) % n) * n + x];
                var nn = new Vector3((l - r) * strength, (d - u) * strength, 1f).normalized;
                o[y * n + x] = new Color(nn.x * 0.5f + 0.5f, nn.y * 0.5f + 0.5f, nn.z * 0.5f + 0.5f, 1);
            }
            return o;
        }

        // Tileable noise. period = cells across the tile.
        public static float Hash(int x, int y, int seed)
        {
            unchecked
            {
                uint h = (uint)(x * 374761393 + y * 668265263 + seed * 982451653);
                h = (h ^ (h >> 13)) * 1274126177u;
                h ^= h >> 16;
                return (h & 0xFFFFFF) / 16777215f;
            }
        }

        static float ValueNoise(float u, float v, int period, int seed)
        {
            float x = u * period, y = v * period;
            int x0 = Mathf.FloorToInt(x), y0 = Mathf.FloorToInt(y);
            float fx = x - x0, fy = y - y0;
            fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
            int xa = ((x0 % period) + period) % period, xb = (xa + 1) % period;
            int ya = ((y0 % period) + period) % period, yb = (ya + 1) % period;
            float a = Hash(xa, ya, seed), b = Hash(xb, ya, seed), c = Hash(xa, yb, seed), d = Hash(xb, yb, seed);
            return Mathf.Lerp(Mathf.Lerp(a, b, fx), Mathf.Lerp(c, d, fx), fy);
        }

        static float Fbm(float u, float v, int period, int octaves, int seed)
        {
            float s = 0, amp = 0.5f, norm = 0;
            for (int o = 0; o < octaves; o++) { s += amp * ValueNoise(u, v, period << o, seed + o * 17); norm += amp; amp *= 0.5f; }
            return s / norm;
        }

        /// <summary>Distance to the nearest feature point in a tileable cell grid (0 at a point, ~0.7+ at borders), in cell units.</summary>
        static float Cellular(float u, float v, int period, int seed)
        {
            float x = u * period, y = v * period;
            int cx = Mathf.FloorToInt(x), cy = Mathf.FloorToInt(y);
            float best = 9;
            for (int j = -1; j <= 1; j++)
            for (int i = -1; i <= 1; i++)
            {
                int gx = cx + i, gy = cy + j;
                int wx = ((gx % period) + period) % period, wy = ((gy % period) + period) % period;
                float px = gx + Hash(wx, wy, seed), py = gy + Hash(wx, wy, seed + 1);
                float d = (px - x) * (px - x) + (py - y) * (py - y);
                if (d < best) best = d;
            }
            return Mathf.Sqrt(best);
        }

        /// <summary>1 below edge-width/2 around 'edge', 0 above (a soft step down), used for masks.</summary>
        static float Smooth(float edge, float width, float x) => 1f - Mathf.SmoothStep(0, 1, (x - (edge - width * 0.5f)) / width);
    }
}
