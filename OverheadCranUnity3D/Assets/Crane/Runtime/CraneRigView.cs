using UnityEngine;

namespace OverheadCraneDemo
{
    public sealed class CraneRigView : MonoBehaviour
    {
        public Transform bridge;
        public Transform trolley;
        public Transform payload;
        public Transform disturbanceArrow;
        public LineRenderer cable;

        public float bridgeHeight = 3.25f;

        // MATLAB axes: X -> Unity X, Y -> Unity Z, downward L -> negative Unity Y.
        // These coordinates visualize the 10-state small-angle model. They do
        // not attempt to replace the MATLAB controller with Unity physics.
        public void Apply(CraneState s, bool disturbanceActive)
        {
            if (bridge == null || trolley == null || payload == null || cable == null)
                return;

            bridge.localPosition = new Vector3(0f, 0f, s.py);
            trolley.localPosition = new Vector3(s.px, bridgeHeight + 0.14f, 0f);

            float length = Mathf.Max(0.05f, s.cableLength);
            float dx = length * Mathf.Sin(s.thetaX);
            float dz = length * Mathf.Sin(s.thetaY);
            float down = Mathf.Sqrt(Mathf.Max(0.001f, length * length - dx * dx - dz * dz));

            Vector3 anchor = new Vector3(s.px, bridgeHeight, s.py);
            Vector3 loadPosition = anchor + new Vector3(dx, -down, dz);
            payload.localPosition = loadPosition;

            cable.SetPosition(0, anchor);
            cable.SetPosition(1, loadPosition);

            if (disturbanceArrow != null)
            {
                disturbanceArrow.gameObject.SetActive(disturbanceActive);
                disturbanceArrow.localPosition = new Vector3(s.px + 0.8f,
                                                              bridgeHeight - 0.6f, s.py);
            }
        }
    }
}
