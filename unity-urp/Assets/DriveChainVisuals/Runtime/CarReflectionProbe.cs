// CarReflectionProbe.cs - a realtime reflection probe that rides with the car, so the clear coat, glass and chrome
// reflect the world the car is actually in (baked probes are placed for the track, not for a moving car).
//
// Cost control: 128-256 px, time-sliced (one cube face per frame), environment layers only (the car never reflects
// itself), re-rendered only after the previous render finished and the car moved or time passed.
// URP Forward+ blends probes per pixel, so the high importance keeps this probe dominant on the car body.
using UnityEngine;
using UnityEngine.Rendering;

namespace DriveChain.Visuals
{
    [RequireComponent(typeof(ReflectionProbe))]
    public class CarReflectionProbe : MonoBehaviour
    {
        public Transform follow;                         // car chassis
        public Vector3 offset = new Vector3(0, 0.9f, 0); // roughly the roof line: avoids the road filling half the cube
        public int resolution = 256;
        public LayerMask environmentMask = ~0;
        public float minInterval = 0.05f;                // seconds between refreshes
        public float minMove = 0.5f;                     // metres moved before a refresh is worth it
        public ReflectionProbeTimeSlicingMode slicing = ReflectionProbeTimeSlicingMode.IndividualFaces;

        ReflectionProbe probe;
        int renderId = -1;
        float lastTime = -999f;
        Vector3 lastPos = new Vector3(1e9f, 0, 0);

        void Awake()
        {
            probe = GetComponent<ReflectionProbe>();
            probe.mode = ReflectionProbeMode.Realtime;
            probe.refreshMode = ReflectionProbeRefreshMode.ViaScripting;
            probe.timeSlicingMode = slicing;
            probe.resolution = resolution;
            probe.hdr = true;
            probe.boxProjection = false;                 // infinite projection: the world is far away relative to the car
            probe.size = new Vector3(8f, 4f, 8f);
            probe.blendDistance = 1f;
            probe.importance = 100;
            probe.cullingMask = environmentMask;
            probe.clearFlags = ReflectionProbeClearFlags.Skybox;
            probe.nearClipPlane = 0.3f;
            probe.farClipPlane = 600f;
            probe.shadowDistance = 60f;
        }

        void LateUpdate()
        {
            if (follow) transform.position = follow.position + offset;
            bool done = renderId < 0 || probe.IsFinishedRendering(renderId);
            bool due = Time.time - lastTime >= minInterval && ((transform.position - lastPos).sqrMagnitude >= minMove * minMove || Time.time - lastTime > 1f);
            if (done && due)
            {
                renderId = probe.RenderProbe();
                lastTime = Time.time;
                lastPos = transform.position;
            }
        }
    }
}
