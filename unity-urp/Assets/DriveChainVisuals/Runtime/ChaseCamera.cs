// ChaseCamera.cs - a damped chase camera with speed-driven FOV and motion-blur strength.
//
// Motion blur runs in "Camera and Objects" mode with a low clamp: per-object motion vectors keep the car itself
// sharp while the road and scenery streak. The blur grows with speed so standing still is crisp.
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace DriveChain.Visuals
{
    [DefaultExecutionOrder(1000)]   // after DriveChainVehicle has moved the chassis
    public class ChaseCamera : MonoBehaviour
    {
        public Transform target;
        public float distance = 5.8f, height = 1.7f, lookHeight = 0.9f;
        public float positionDamping = 8f, rotationDamping = 6f;
        public float baseFov = 58f, fovAtSpeed = 70f, speedForMaxFov = 60f;   // m/s
        public Volume volume;
        public float maxBlur = 0.45f;

        Vector3 lastTargetPos, velocity;
        Camera cam;
        MotionBlur blur;

        void Start()
        {
            cam = GetComponent<Camera>();
            if (target) lastTargetPos = target.position;
            if (volume && volume.profile) volume.profile.TryGet(out blur);
        }

        void LateUpdate()
        {
            if (!target) return;
            float dt = Mathf.Max(Time.deltaTime, 1e-4f);
            var v = (target.position - lastTargetPos) / dt;
            lastTargetPos = target.position;
            velocity = Vector3.Lerp(velocity, v, 1f - Mathf.Exp(-6f * dt));
            float speed = velocity.magnitude;

            // Follow the direction of travel when moving, the car's heading when slow (no spinning on the spot).
            var fwd = target.forward; fwd.y = 0;
            var travel = velocity; travel.y = 0;
            if (travel.sqrMagnitude > 4f) fwd = Vector3.Slerp(fwd.normalized, travel.normalized, 0.5f);
            if (fwd.sqrMagnitude < 1e-4f) fwd = Vector3.forward;
            fwd.Normalize();

            var desired = target.position - fwd * distance + Vector3.up * height;
            transform.position = Vector3.Lerp(transform.position, desired, 1f - Mathf.Exp(-positionDamping * dt));
            var look = Quaternion.LookRotation(target.position + Vector3.up * lookHeight - transform.position);
            transform.rotation = Quaternion.Slerp(transform.rotation, look, 1f - Mathf.Exp(-rotationDamping * dt));

            float k = Mathf.Clamp01(speed / speedForMaxFov);
            if (cam) cam.fieldOfView = Mathf.Lerp(baseFov, fovAtSpeed, k * k);
            if (blur) blur.intensity.Override(Mathf.Lerp(0.05f, maxBlur, k));
        }
    }
}
