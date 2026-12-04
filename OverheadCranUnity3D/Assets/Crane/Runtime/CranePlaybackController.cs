using UnityEngine;

namespace OverheadCraneDemo
{
    public sealed class CranePlaybackController : MonoBehaviour
    {
        public CraneRigView polePlacementRig;
        public CraneRigView lqrRig;

        [Range(0.25f, 4f)] public float playbackSpeed = 1f;
        public bool loop = true;
        public bool playing = true;

        private CraneDataset dataset;
        private string loadError = "";
        private float simulationTime;
        private CraneState pp;
        private CraneState lqr;

        private const float DisturbanceStart = 7.0f;
        private const float DisturbanceEnd = 7.3f;

        private void Start()
        {
            TextAsset csv = Resources.Load<TextAsset>("crane_data");
            if (!CraneDataset.TryLoad(csv, out dataset, out loadError))
            {
                Debug.LogError(loadError);
                playing = false;
                return;
            }

            simulationTime = 0f;
            RenderFrame();
        }

        private void Update()
        {
            if (dataset == null) return;

            if (playing)
            {
                simulationTime += Time.deltaTime * playbackSpeed;
                if (simulationTime >= dataset.Duration)
                {
                    simulationTime = loop ? 0f : dataset.Duration;
                    if (!loop) playing = false;
                }
                RenderFrame();
            }
        }

        private void RenderFrame()
        {
            dataset.Sample(simulationTime, out pp, out lqr);
            bool hit = simulationTime >= DisturbanceStart &&
                       simulationTime < DisturbanceEnd;
            if (polePlacementRig != null) polePlacementRig.Apply(pp, hit);
            if (lqrRig != null) lqrRig.Apply(lqr, hit);
        }

        private void OnGUI()
        {
            // Scale the interface consistently at different recording resolutions.
            float scale = Mathf.Min(Screen.width / 1280f, Screen.height / 720f);
            if (scale <= 0f) return;

            float w = Screen.width / scale;
            float h = Screen.height / scale;
            const float margin = 12f;
            const float gap = 12f;
            const float topHeight = 94f;
            const float cardHeight = 94f;

            Matrix4x4 oldMatrix = GUI.matrix;
            Color oldColor = GUI.color;
            int oldLabelSize = GUI.skin.label.fontSize;
            int oldButtonSize = GUI.skin.button.fontSize;

            GUI.matrix = Matrix4x4.Scale(new Vector3(scale, scale, 1f));
            GUI.skin.label.fontSize = 16;
            GUI.skin.button.fontSize = 15;

            try
            {
                GUIStyle heading = new GUIStyle(GUI.skin.label);
                heading.fontStyle = FontStyle.Bold;
                heading.fontSize = 17;

                // Compact control bar across the top of the Game View.
                GUILayout.BeginArea(new Rect(margin, 6f, w - 2f * margin, topHeight), GUI.skin.box);
                GUILayout.BeginHorizontal();
                GUILayout.Label("OVERHEAD CRANE  |  MATLAB CONTROL COMPARISON", heading);
                GUILayout.FlexibleSpace();
                if (dataset != null)
                    GUILayout.Label(string.Format("Time: {0:0.00} / {1:0.00} s    Speed: {2:0.0}x",
                                                  simulationTime, dataset.Duration, playbackSpeed));
                GUILayout.EndHorizontal();

                if (dataset == null)
                {
                    GUILayout.Label("Playback unavailable: " + loadError);
                    GUILayout.Label("See README.md for the CSV export instructions.");
                    GUILayout.EndArea();
                    return;
                }

                GUILayout.BeginHorizontal();
                if (GUILayout.Button(playing ? "Pause" : "Play", GUILayout.Width(85)))
                    playing = !playing;
                if (GUILayout.Button("Restart", GUILayout.Width(85)))
                {
                    simulationTime = 0f;
                    playing = true;
                    RenderFrame();
                }
                if (GUILayout.Button("0.5x", GUILayout.Width(60))) playbackSpeed = 0.5f;
                if (GUILayout.Button("1x", GUILayout.Width(60))) playbackSpeed = 1f;
                if (GUILayout.Button("2x", GUILayout.Width(60))) playbackSpeed = 2f;

                GUILayout.Space(15);
                GUILayout.Label("Scrub", GUILayout.Width(55));
                float next = GUILayout.HorizontalSlider(simulationTime, 0f, dataset.Duration);
                if (!Mathf.Approximately(next, simulationTime))
                {
                    simulationTime = next;
                    RenderFrame();
                }
                GUILayout.EndHorizontal();

                GUILayout.BeginHorizontal();
                if (simulationTime >= DisturbanceStart && simulationTime < DisturbanceEnd)
                {
                    GUI.color = new Color(1f, 0.38f, 0.25f);
                    GUILayout.Label("EXTERNAL FORCE ACTIVE:  +10 N (X), +8 N (Y)");
                    GUI.color = oldColor;
                }
                else
                {
                    GUILayout.Label("Disturbance pulse: 7.0 - 7.3 s");
                }
                GUILayout.FlexibleSpace();
                GUILayout.Label("Targets: X = 2.0 m     Y = 1.5 m     Cable = 0.8 m");
                GUILayout.EndHorizontal();
                GUILayout.EndArea();

                // Equal-width controller status panels along the bottom.
                float cardY = h - cardHeight - 6f;
                float cardWidth = (w - 2f * margin - gap) / 2f;

                DrawStatus(new Rect(margin, cardY, cardWidth, cardHeight),
                           "POLE PLACEMENT", pp, new Color(0.35f, 0.72f, 1f));
                DrawStatus(new Rect(margin + cardWidth + gap, cardY, cardWidth, cardHeight),
                           "LQR", lqr, new Color(1f, 0.65f, 0.30f));
            }
            finally
            {
                GUI.matrix = oldMatrix;
                GUI.color = oldColor;
                GUI.skin.label.fontSize = oldLabelSize;
                GUI.skin.button.fontSize = oldButtonSize;
            }
        }

        private static void DrawStatus(Rect area, string title, CraneState s, Color color)
        {
            GUIStyle heading = new GUIStyle(GUI.skin.label);
            heading.fontStyle = FontStyle.Bold;
            heading.normal.textColor = color;

            GUILayout.BeginArea(area, GUI.skin.box);
            GUILayout.Label(title, heading);
            GUILayout.Label(string.Format("X: {0:0.000} m    Y: {1:0.000} m    L: {2:0.000} m",
                                          s.px, s.py, s.cableLength));
            GUILayout.Label(string.Format("Sway X: {0:0.00}°    Sway Y: {1:0.00}°",
                                          s.thetaX * Mathf.Rad2Deg, s.thetaY * Mathf.Rad2Deg));
            GUILayout.Label(string.Format("Forces: X {0:0.0} N, Y {1:0.0} N, L {2:0.0} N",
                                          s.forceX, s.forceY, s.forceL));
            GUILayout.EndArea();
        }
    }
}
