// DriveChainSceneBuilder.cs - builds Assets/DriveChainGenerated/Scenes/ProvingGround.unity:
// a 1.6 km straight with edge and centre lines, a 240 m skid pad, pit building with glass, guard rails and light
// poles (shadow / reflection / occlusion test content), a placeholder car rig wired to DriveChainVehicle, and the
// lighting stack (sun + procedural sky + APV + baked box-projected probes + car realtime probe + global volume).
//
// After it runs: Window > Rendering > Lighting > Generate Lighting bakes the APV and reflection probes (a few minutes).
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace DriveChain.Visuals.Editor
{
    public static class DriveChainSceneBuilder
    {
        const string MeshDir = DriveChainPipelineSetup.Root + "/Meshes";
        public const string ScenePath = DriveChainPipelineSetup.Root + "/Scenes/ProvingGround.unity";
        const StaticEditorFlags EnvStatic = StaticEditorFlags.ContributeGI | StaticEditorFlags.OccluderStatic |
                                            StaticEditorFlags.OccludeeStatic | StaticEditorFlags.ReflectionProbeStatic;

        public static void Build(UniversalRenderPipelineAsset asset, VolumeProfile profile, List<string> log)
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            var mats = DriveChainContent.Build();
            log.Add("textures + materials generated (asphalt, grass, concrete, car paint clear coat + flakes, glass, metals)");

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            int carLayer = DriveChainPipelineSetup.EnsureLayer(DriveChainPipelineSetup.CarLayerName, 8);

            // ------------------------------------------------ environment lighting
            RenderSettings.skybox = mats.skybox;
            RenderSettings.ambientMode = AmbientMode.Skybox;
            RenderSettings.ambientIntensity = 1f;
            RenderSettings.defaultReflectionMode = DefaultReflectionMode.Skybox;
            RenderSettings.defaultReflectionResolution = 256;
            RenderSettings.reflectionBounces = 2;
            RenderSettings.fog = true;                                  // aerial perspective stand-in until URP volumetric fog (Unity 7.x)
            RenderSettings.fogMode = FogMode.ExponentialSquared;
            RenderSettings.fogDensity = 0.00045f;                       // ~85 % transmittance at 1 km
            RenderSettings.fogColor = new Color(0.66f, 0.74f, 0.84f);

            var ls = AssetDatabase.LoadAssetAtPath<LightingSettings>(DriveChainPipelineSetup.Root + "/Rendering/DriveChain_Lighting.lighting");
            if (!ls)
            {
                ls = new LightingSettings { name = "DriveChain_Lighting" };
                AssetDatabase.CreateAsset(ls, DriveChainPipelineSetup.Root + "/Rendering/DriveChain_Lighting.lighting");
            }
            ls.bakedGI = true;
            ls.realtimeGI = false;                                      // Enlighten is end-of-life after 6.7
            ls.mixedBakeMode = MixedLightingMode.IndirectOnly;          // sun shadows stay realtime; APV stores the bounce
            RenderReflect.SetMember(ls, "lightmapper", "ProgressiveGPU");
            RenderReflect.SetMember(ls, "maxBounces", 4);
            RenderReflect.SetMember(ls, "directSampleCount", 64);
            RenderReflect.SetMember(ls, "indirectSampleCount", 1024);
            RenderReflect.SetMember(ls, "environmentSampleCount", 1024);
            EditorUtility.SetDirty(ls);
            Lightmapping.lightingSettings = ls;

            // ------------------------------------------------ sun
            var sunGo = new GameObject("Sun");
            var sun = sunGo.AddComponent<Light>();
            sun.type = LightType.Directional;
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = 1f;
            sun.lightmapBakeType = LightmapBakeType.Mixed;
            sun.useColorTemperature = true;
            var sunData = sunGo.GetComponent<UniversalAdditionalLightData>();          // URP usually auto-adds it with the Light
            if (!sunData) sunData = sunGo.AddComponent<UniversalAdditionalLightData>();
            RenderReflect.SetMember(sunData, "softShadowQuality", "High");
            var sc = sunGo.AddComponent<SunController>();
            sc.elevation = 38f; sc.azimuth = 135f; sc.Apply();
            RenderSettings.sun = sun;

            // ------------------------------------------------ global volume
            var volGo = new GameObject("Global Volume");
            var vol = volGo.AddComponent<Volume>();
            vol.isGlobal = true;
            vol.priority = 0;
            vol.sharedProfile = profile;

            // ------------------------------------------------ Adaptive Probe Volume (global)
            var apvType = RenderReflect.FindType("UnityEngine.Rendering.ProbeVolume");
            if (apvType != null)
            {
                var apvGo = new GameObject("Adaptive Probe Volume");
                var apv = apvGo.AddComponent(apvType);
                RenderReflect.SetMember(apv, "mode", "Global");
                log.Add("APV: global probe volume (bake with Generate Lighting; enable Sky Occlusion in the baking set)");
            }

            // ------------------------------------------------ ground, road, skid pad
            var world = new GameObject("World");
            Quad("Ground", world.transform, new Vector3(0, -0.03f, 700), 3200, 3200, mats.grass, true);
            Quad("Road", world.transform, new Vector3(0, 0, 750), 14, 1650, mats.asphalt, true);
            Quad("SkidPad", world.transform, new Vector3(-150, 0, 260), 240, 240, mats.asphalt, true);
            Quad("SkidPadLink", world.transform, new Vector3(-36, 0, 260), 64, 24, mats.asphalt, true);

            // Lines: continuous edges at +-6.6 m, 3 m dash / 9 m gap centre line, 3 mm above the road.
            var lines = new List<(Vector3 c, float w, float l)>();
            lines.Add((new Vector3(-6.6f, 0.003f, 750), 0.15f, 1640));
            lines.Add((new Vector3(6.6f, 0.003f, 750), 0.15f, 1640));
            for (float z = -60; z < 1560; z += 12) lines.Add((new Vector3(0, 0.003f, z + 1.5f), 0.12f, 3f));
            var lineGo = new GameObject("RoadLines", typeof(MeshFilter), typeof(MeshRenderer));
            lineGo.transform.SetParent(world.transform, false);
            lineGo.GetComponent<MeshFilter>().sharedMesh = SaveMesh(StripMesh(lines), "Mesh_RoadLines");
            SetupRenderer(lineGo, mats.roadPaint, false);

            // Guard rails (combined): rail 0.75 m high both sides, posts every 4 m.
            var rail = new List<CombineInstance>();
            var cube = PrimitiveMesh(PrimitiveType.Cube);
            foreach (float x in new[] { -10.5f, 10.5f })
            {
                rail.Add(Box(cube, new Vector3(x, 0.62f, 750), new Vector3(0.08f, 0.32f, 1600)));
                for (float z = -50; z <= 1550; z += 4) rail.Add(Box(cube, new Vector3(x + Mathf.Sign(x) * 0.12f, 0.4f, z), new Vector3(0.1f, 0.8f, 0.1f)));
            }
            Combined("GuardRails", world.transform, rail, mats.galvanized);

            // Light poles every 50 m on the right (tall thin casters: a good shadow-cascade and SSR test).
            var poles = new List<CombineInstance>();
            for (float z = 0; z <= 1500; z += 50)
            {
                poles.Add(Box(cube, new Vector3(13, 5, z), new Vector3(0.18f, 10, 0.18f)));
                poles.Add(Box(cube, new Vector3(11.6f, 9.9f, z), new Vector3(3f, 0.12f, 0.12f)));
            }
            Combined("LightPoles", world.transform, poles, mats.galvanized);

            // Pit building: concrete box, dark glass facade (reflections), canopy (contact shadows / AO).
            var pit = new GameObject("PitBuilding"); pit.transform.SetParent(world.transform, false);
            Block("Hall", pit.transform, new Vector3(34, 4, 120), new Vector3(16, 8, 70), mats.concrete);
            Block("GlassFacade", pit.transform, new Vector3(25.9f, 4.6f, 120), new Vector3(0.2f, 4.2f, 66), mats.buildingGlass);
            Block("Canopy", pit.transform, new Vector3(22, 6.2f, 120), new Vector3(8, 0.3f, 70), mats.concrete);
            for (float z = 88; z <= 152; z += 8) Block("Column", pit.transform, new Vector3(18.4f, 3, z), new Vector3(0.4f, 6, 0.4f), mats.concrete);
            Block("PitApron", pit.transform, new Vector3(18, 0.01f, 120), new Vector3(16, 0.02f, 74), mats.concrete);

            // ------------------------------------------------ reflection probes (baked, box-projected near geometry)
            Probe("Probe_Global", world.transform, new Vector3(0, 30, 750), new Vector3(600, 120, 1800), false, 0);
            Probe("Probe_Pit", world.transform, new Vector3(18, 4, 120), new Vector3(36, 10, 80), true, 10);
            for (float z = 300; z <= 1500; z += 300) Probe("Probe_Road_" + z, world.transform, new Vector3(0, 3, z), new Vector3(30, 14, 300), true, 5);

            // ------------------------------------------------ car rig
            var car = BuildCar(mats, carLayer);

            // ------------------------------------------------ camera
            var camGo = new GameObject("Main Camera") { tag = "MainCamera" };
            var cam = camGo.AddComponent<Camera>();
            cam.nearClipPlane = 0.1f; cam.farClipPlane = 4000f;
            cam.allowHDR = true; cam.allowMSAA = true;
            cam.fieldOfView = 58f;
            camGo.transform.position = car.chassis.position + new Vector3(0, 1.7f, -5.8f);
            camGo.transform.LookAt(car.chassis.position + Vector3.up * 0.9f);
            var cd = cam.GetUniversalAdditionalCameraData();
            cd.renderPostProcessing = true;
            cd.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
            cd.antialiasingQuality = AntialiasingQuality.High;
            cd.requiresDepthOption = CameraOverrideOption.UsePipelineSettings;
            cd.requiresColorOption = CameraOverrideOption.UsePipelineSettings;
            camGo.AddComponent<AudioListener>();
            var chase = camGo.AddComponent<ChaseCamera>();
            chase.target = car.chassis; chase.volume = vol;
            var tiers = camGo.AddComponent<DriveChainGraphicsTiers>();
            tiers.globalVolume = vol; tiers.targetCamera = cam; tiers.surfaceCacheFocus = car.chassis;
            var wet = camGo.AddComponent<RoadWetness>();
            wet.porousMaterials = new[] { mats.asphalt, mats.roadPaint, mats.concrete };

            // Surface Cache GI cascades follow the car (internal Volume field on 6.7).
            DriveChainGraphicsTiers.SetSurfaceCacheFocus(vol, car.chassis.gameObject);

            EditorSceneManager.SaveScene(scene, ScenePath);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            log.Add("scene saved: " + ScenePath + " (next: Lighting window > Generate Lighting)");
        }

        // ================================================================================================ car

        struct CarRig { public Transform chassis; }

        static CarRig BuildCar(DriveChainMaterials m, int layer)
        {
            var root = new GameObject("DriveChain Car");
            root.transform.position = new Vector3(-3.5f, 0.6f, 0f);    // right-hand lane start, facing +Z (core yaw 0)
            var veh = root.AddComponent<DriveChainVehicle>();
            veh.enabled = false;                                         // DriveChainBootstrap enables it when the native core loads
            veh.carIni = "cars/mx5_na.ini";
            veh.roadMask = ~(1 << layer);
            var boot = root.AddComponent<DriveChainBootstrap>();
            boot.vehicle = veh;

            // Placeholder body (NA-roadster proportions: 3.97 x 1.68 x 1.23 m, wheelbase 2.27 m). Swap for a real mesh:
            // keep the Chassis / Upright / Wheel transforms and put the model under them.
            var chassis = Node("Chassis", root.transform, Vector3.zero);
            Part("Body", chassis, new Vector3(0, 0.05f, 0), new Vector3(1.68f, 0.46f, 3.97f), m.carPaint);
            Part("Hood", chassis, new Vector3(0, 0.30f, 1.05f), new Vector3(1.55f, 0.06f, 1.45f), m.carPaint);
            Part("Deck", chassis, new Vector3(0, 0.30f, -1.35f), new Vector3(1.55f, 0.06f, 0.95f), m.carPaint);
            Part("Windscreen", chassis, new Vector3(0, 0.52f, 0.18f), new Vector3(1.38f, 0.42f, 0.04f), m.carGlass, new Vector3(-62, 0, 0));
            Part("RollHoop", chassis, new Vector3(0, 0.50f, -0.75f), new Vector3(1.2f, 0.04f, 0.04f), m.darkTrim);
            Part("Interior", chassis, new Vector3(0, 0.30f, -0.3f), new Vector3(1.40f, 0.05f, 1.2f), m.darkTrim);
            Part("BumperF", chassis, new Vector3(0, -0.12f, 2.0f), new Vector3(1.62f, 0.18f, 0.12f), m.darkTrim);
            Part("BumperR", chassis, new Vector3(0, -0.12f, -2.0f), new Vector3(1.62f, 0.18f, 0.12f), m.darkTrim);
            foreach (float x in new[] { -0.6f, 0.6f })
            {
                Part("Headlight", chassis, new Vector3(x, 0.14f, 1.985f), new Vector3(0.26f, 0.08f, 0.02f), m.headlight);
                Part("TailLight", chassis, new Vector3(x, 0.14f, -1.985f), new Vector3(0.30f, 0.08f, 0.02f), m.tailLight);
                Part("Mirror", chassis, new Vector3(x * 1.55f, 0.42f, 0.25f), new Vector3(0.12f, 0.08f, 0.04f), m.chrome);
            }

            var vehUprights = new Transform[4]; var vehWheels = new Transform[4];
            var pos = new[] { new Vector3(-0.70f, -0.28f, 1.13f), new Vector3(0.70f, -0.28f, 1.13f), new Vector3(-0.71f, -0.28f, -1.14f), new Vector3(0.71f, -0.28f, -1.14f) };
            string[] names = { "FL", "FR", "RL", "RR" };
            var cyl = PrimitiveMesh(PrimitiveType.Cylinder);
            for (int i = 0; i < 4; i++)
            {
                vehUprights[i] = Node("Upright" + names[i], root.transform, pos[i]);
                var w = Node("Wheel" + names[i], root.transform, pos[i]);
                vehWheels[i] = w;
                // 185/60R14: radius ~0.29 m, width 0.185 m. Cylinder axis (Y) is turned to the car's lateral axis.
                MeshPart("Tyre", w, Vector3.zero, new Vector3(0.58f, 0.0925f, 0.58f), cyl, m.tyre, new Vector3(0, 0, 90));
                MeshPart("Rim", w, new Vector3(Mathf.Sign(pos[i].x) * 0.012f, 0, 0), new Vector3(0.40f, 0.088f, 0.40f), cyl, m.rim, new Vector3(0, 0, 90));
            }
            var rack = Node("Rack", root.transform, new Vector3(0, -0.15f, 1.0f));
            var sw = Node("SteeringWheel", chassis, new Vector3(-0.35f, 0.38f, -0.05f));
            veh.chassis = chassis; veh.rack = rack; veh.steeringWheel = sw;
            veh.uprights = vehUprights; veh.wheels = vehWheels;

            // Realtime probe riding with the car; environment layers only, so the car never reflects itself.
            var probeGo = new GameObject("CarReflectionProbe");
            probeGo.transform.SetParent(root.transform, false);
            probeGo.AddComponent<ReflectionProbe>();
            var crp = probeGo.AddComponent<CarReflectionProbe>();
            crp.follow = chassis;
            crp.environmentMask = ~(1 << layer);

            SetLayerRecursive(root, layer);
            probeGo.layer = 0;
            return new CarRig { chassis = chassis };
        }

        static Transform Node(string name, Transform parent, Vector3 localPos)
        {
            var t = new GameObject(name).transform;
            t.SetParent(parent, false); t.localPosition = localPos;
            return t;
        }

        static void Part(string name, Transform parent, Vector3 pos, Vector3 size, Material mat, Vector3 euler = default(Vector3))
            => MeshPart(name, parent, pos, size, PrimitiveMesh(PrimitiveType.Cube), mat, euler);

        static void MeshPart(string name, Transform parent, Vector3 pos, Vector3 size, Mesh mesh, Material mat, Vector3 euler)
        {
            var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            go.transform.SetParent(parent, false);
            go.transform.localPosition = pos; go.transform.localEulerAngles = euler; go.transform.localScale = size;
            go.GetComponent<MeshFilter>().sharedMesh = mesh;
            var r = go.GetComponent<MeshRenderer>();
            r.sharedMaterial = mat;
            r.motionVectorGenerationMode = MotionVectorGenerationMode.Object;   // per-object motion blur stays correct on the car
            r.receiveGI = ReceiveGI.LightProbes;
            r.lightProbeUsage = LightProbeUsage.BlendProbes;
            r.reflectionProbeUsage = ReflectionProbeUsage.BlendProbesAndSkybox;
        }

        static void SetLayerRecursive(GameObject go, int layer)
        {
            go.layer = layer;
            foreach (Transform c in go.transform) SetLayerRecursive(c.gameObject, layer);
        }

        // ================================================================================================ world helpers

        static void Quad(string name, Transform parent, Vector3 center, float width, float length, Material mat, bool collider)
        {
            var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            go.transform.SetParent(parent, false);
            go.transform.position = center;
            var mesh = SaveMesh(GridMesh(width, length, center), "Mesh_" + name);
            go.GetComponent<MeshFilter>().sharedMesh = mesh;
            SetupRenderer(go, mat, true);
            if (collider) go.AddComponent<MeshCollider>().sharedMesh = mesh;
        }

        static void Block(string name, Transform parent, Vector3 center, Vector3 size, Material mat)
        {
            var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            go.transform.SetParent(parent, false);
            go.transform.position = center;
            go.GetComponent<MeshFilter>().sharedMesh = SaveMesh(BoxMeshWorldUV(size, center), $"Mesh_{name}_{size.x}x{size.y}x{size.z}");
            SetupRenderer(go, mat, true);
            go.AddComponent<BoxCollider>().size = size;
        }

        static void Combined(string name, Transform parent, List<CombineInstance> parts, Material mat)
        {
            var mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
            mesh.CombineMeshes(parts.ToArray(), true, true);
            mesh.RecalculateBounds();
            var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            go.transform.SetParent(parent, false);
            go.GetComponent<MeshFilter>().sharedMesh = SaveMesh(mesh, "Mesh_" + name);
            SetupRenderer(go, mat, true);
        }

        static void SetupRenderer(GameObject go, Material mat, bool castShadows)
        {
            var r = go.GetComponent<MeshRenderer>();
            r.sharedMaterial = mat;
            r.shadowCastingMode = castShadows ? ShadowCastingMode.On : ShadowCastingMode.Off;
            r.receiveGI = ReceiveGI.LightProbes;                       // APV, no lightmap UVs needed
            r.reflectionProbeUsage = ReflectionProbeUsage.BlendProbesAndSkybox;
            GameObjectUtility.SetStaticEditorFlags(go, EnvStatic);   // no BatchingStatic: GPU Resident Drawer + Surface Cache GI
        }

        static void Probe(string name, Transform parent, Vector3 center, Vector3 size, bool box, int importance)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.position = center;
            var p = go.AddComponent<ReflectionProbe>();
            p.mode = ReflectionProbeMode.Baked;
            p.size = size;
            p.boxProjection = box;
            p.importance = importance;
            p.resolution = box ? 256 : 512;
            p.hdr = true;
            p.blendDistance = box ? 4f : 20f;
            p.farClipPlane = 3000f;
        }

        static Mesh PrimitiveMesh(PrimitiveType t)
        {
            var go = GameObject.CreatePrimitive(t);
            var mesh = go.GetComponent<MeshFilter>().sharedMesh;
            Object.DestroyImmediate(go);
            return mesh;
        }

        static CombineInstance Box(Mesh cube, Vector3 pos, Vector3 size)
            => new CombineInstance { mesh = cube, transform = Matrix4x4.TRS(pos, Quaternion.identity, size) };

        static Mesh SaveMesh(Mesh mesh, string name)
        {
            string path = $"{MeshDir}/{name}.asset";
            var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            if (existing) AssetDatabase.DeleteAsset(path);
            mesh.name = name;
            AssetDatabase.CreateAsset(mesh, path);
            return mesh;
        }

        /// <summary>Flat grid in the XZ plane, centred on the GameObject; UVs are world metres (materials tile by metres).
        /// Subdivided so vertex fog / per-vertex probe sampling and GPU culling behave on km-long surfaces.</summary>
        static Mesh GridMesh(float width, float length, Vector3 worldCenter)
        {
            int nx = Mathf.Clamp(Mathf.CeilToInt(width / 25f), 1, 128), nz = Mathf.Clamp(Mathf.CeilToInt(length / 25f), 1, 128);
            var v = new List<Vector3>(); var uv = new List<Vector2>(); var tris = new List<int>();
            for (int j = 0; j <= nz; j++)
            for (int i = 0; i <= nx; i++)
            {
                float x = -width / 2 + width * i / nx, z = -length / 2 + length * j / nz;
                v.Add(new Vector3(x, 0, z));
                uv.Add(new Vector2(x + worldCenter.x, z + worldCenter.z));
            }
            for (int j = 0; j < nz; j++)
            for (int i = 0; i < nx; i++)
            {
                int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                tris.AddRange(new[] { a, c, b, b, c, d });
            }
            var m = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
            m.SetVertices(v); m.SetUVs(0, uv); m.SetTriangles(tris, 0);
            m.RecalculateNormals(); m.RecalculateTangents(); m.RecalculateBounds();
            return m;
        }

        static Mesh StripMesh(List<(Vector3 c, float w, float l)> strips)
        {
            var v = new List<Vector3>(); var uv = new List<Vector2>(); var tris = new List<int>();
            foreach (var s in strips)
            {
                int b = v.Count;
                float hw = s.w / 2, hl = s.l / 2;
                v.Add(s.c + new Vector3(-hw, 0, -hl)); v.Add(s.c + new Vector3(hw, 0, -hl));
                v.Add(s.c + new Vector3(-hw, 0, hl)); v.Add(s.c + new Vector3(hw, 0, hl));
                uv.Add(new Vector2(s.c.x - hw, s.c.z - hl)); uv.Add(new Vector2(s.c.x + hw, s.c.z - hl));
                uv.Add(new Vector2(s.c.x - hw, s.c.z + hl)); uv.Add(new Vector2(s.c.x + hw, s.c.z + hl));
                tris.AddRange(new[] { b, b + 2, b + 1, b + 1, b + 2, b + 3 });
            }
            var m = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
            m.SetVertices(v); m.SetUVs(0, uv); m.SetTriangles(tris, 0);
            m.RecalculateNormals(); m.RecalculateTangents(); m.RecalculateBounds();
            return m;
        }

        /// <summary>Box with per-face world-metre UVs (so concrete tiles correctly on any size).</summary>
        static Mesh BoxMeshWorldUV(Vector3 size, Vector3 center)
        {
            var g = new BoxBuilder { h = size * 0.5f };
            g.Face(Vector3.up, Vector3.right, Vector3.forward, size.x, size.z);
            g.Face(Vector3.down, Vector3.right, Vector3.forward, size.x, size.z);
            g.Face(Vector3.right, Vector3.forward, Vector3.up, size.z, size.y);
            g.Face(Vector3.left, Vector3.forward, Vector3.up, size.z, size.y);
            g.Face(Vector3.forward, Vector3.right, Vector3.up, size.x, size.y);
            g.Face(Vector3.back, Vector3.right, Vector3.up, size.x, size.y);
            var m = new Mesh();
            m.SetVertices(g.v); m.SetNormals(g.n); m.SetUVs(0, g.uv); m.SetTriangles(g.tris, 0);
            m.RecalculateTangents(); m.RecalculateBounds();
            return m;
        }

        class BoxBuilder
        {
            public Vector3 h;
            public readonly List<Vector3> v = new List<Vector3>(), n = new List<Vector3>();
            public readonly List<Vector2> uv = new List<Vector2>();
            public readonly List<int> tris = new List<int>();

            public void Face(Vector3 normal, Vector3 u, Vector3 w, float su, float sw)
            {
                int b = v.Count;
                Vector3 c = Vector3.Scale(normal, h);
                Vector3 du = u * su * 0.5f, dw = w * sw * 0.5f;
                v.Add(c - du - dw); v.Add(c + du - dw); v.Add(c - du + dw); v.Add(c + du + dw);
                for (int k = 0; k < 4; k++) n.Add(normal);
                uv.Add(new Vector2(-su / 2, -sw / 2)); uv.Add(new Vector2(su / 2, -sw / 2)); uv.Add(new Vector2(-su / 2, sw / 2)); uv.Add(new Vector2(su / 2, sw / 2));
                // triangle (b, b+1, b+2) faces along u x w (Unity's cross on a clockwise front face); flip if needed
                if (Vector3.Dot(Vector3.Cross(u, w), normal) > 0) tris.AddRange(new[] { b, b + 1, b + 2, b + 1, b + 3, b + 2 });
                else tris.AddRange(new[] { b, b + 2, b + 1, b + 1, b + 2, b + 3 });
            }
        }
    }
}
