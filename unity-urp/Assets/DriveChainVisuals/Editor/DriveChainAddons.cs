// DriveChainAddons.cs - optional open-source URP add-ons that fill gaps Unity's own URP still has
// (volumetric light / fog, physically based sky). All MIT, Render Graph native, pinned to a commit so a
// broken upstream push can't break the project. Install from the DriveChain menu; nothing here is required.
//
// After install, add their renderer features / volume overrides from the inspector as their READMEs describe.
// docs/UNITY_URP_VISUALS.md lists recommended settings.
using UnityEditor;
using UnityEditor.PackageManager;
using UnityEngine;

namespace DriveChain.Visuals.Editor
{
    public static class DriveChainAddons
    {
        public const string VolumetricLight = "https://github.com/CristianQiu/Unity-URP-Volumetric-Light.git#354ebc5b6ed3c2c40dc9797c813b56d5da213c4e";
        public const string PhysicalSky = "https://github.com/jiaozi158/UnityPhysicallyBasedSkyURP.git#f8f1f3fbc4708f378252b6188ce416a57ccd06af";
        public const string FogVolumes = "https://github.com/sinnwrig/URP-Fog-Volumes.git#e926baaefce6f057533586f8e190efc62e1a7d0d";

        [MenuItem("DriveChain/Optional Add-ons/Volumetric Light + Fog (CristianQiu, MIT)", priority = 50)]
        static void AddVolumetric() => Add(VolumetricLight);

        [MenuItem("DriveChain/Optional Add-ons/Physically Based Sky (jiaozi158, MIT)", priority = 51)]
        static void AddSky() => Add(PhysicalSky);

        [MenuItem("DriveChain/Optional Add-ons/Local Fog Volumes (sinnwrig, MIT)", priority = 52)]
        static void AddFog() => Add(FogVolumes);

        static void Add(string url)
        {
            if (!EditorUtility.DisplayDialog("DriveChain add-on", "Add this package to the project?\n\n" + url +
                    "\n\nIt is third-party code (MIT). Check that it compiles on your Unity version; remove it from Package Manager if not.", "Add", "Cancel"))
                return;
            var req = Client.Add(url);
            EditorApplication.CallbackFunction poll = null;
            poll = () =>
            {
                if (!req.IsCompleted) return;
                EditorApplication.update -= poll;
                if (req.Status == StatusCode.Success) Debug.Log("DriveChain: added " + req.Result.displayName);
                else Debug.LogError("DriveChain: package add failed: " + req.Error?.message);
            };
            EditorApplication.update += poll;
        }
    }
}
