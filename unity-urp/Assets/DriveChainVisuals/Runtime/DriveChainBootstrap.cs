// DriveChainBootstrap.cs - enables the physics vehicle only when the native DriveChain core can be loaded, so the
// visual scene still opens and renders (and can be lit, baked and tuned) before the native library is built.
using System;
using UnityEngine;

namespace DriveChain.Visuals
{
    [DefaultExecutionOrder(-1000)]
    public class DriveChainBootstrap : MonoBehaviour
    {
        public DriveChainVehicle vehicle;

        void Awake()
        {
            if (!vehicle) vehicle = GetComponent<DriveChainVehicle>();
            if (!vehicle) return;
            try
            {
                Native.dc_abi_size(0);
                vehicle.enabled = true;
            }
            catch (Exception e) when (e is DllNotFoundException || e is EntryPointNotFoundException || e is BadImageFormatException)
            {
                vehicle.enabled = false;
                Debug.LogWarning("DriveChain: native core not found, the car is parked. Build it and copy it into " +
                                 "Assets/Plugins/x86_64 (tools/unity_sync.sh, see unity-urp/README.md). " + e.Message);
            }
        }
    }
}
