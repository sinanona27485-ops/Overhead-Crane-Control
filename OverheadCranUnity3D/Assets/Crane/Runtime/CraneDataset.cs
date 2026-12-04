using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;

namespace OverheadCraneDemo
{
    // One MATLAB state sample, using meters, radians, newtons and seconds.
    [Serializable]
    public struct CraneState
    {
        public float px, py, cableLength, thetaX, thetaY;
        public float forceX, forceY, forceL;

        public static CraneState Lerp(CraneState a, CraneState b, float t)
        {
            return new CraneState
            {
                px = Mathf.Lerp(a.px, b.px, t),
                py = Mathf.Lerp(a.py, b.py, t),
                cableLength = Mathf.Lerp(a.cableLength, b.cableLength, t),
                thetaX = Mathf.Lerp(a.thetaX, b.thetaX, t),
                thetaY = Mathf.Lerp(a.thetaY, b.thetaY, t),
                forceX = Mathf.Lerp(a.forceX, b.forceX, t),
                forceY = Mathf.Lerp(a.forceY, b.forceY, t),
                forceL = Mathf.Lerp(a.forceL, b.forceL, t)
            };
        }
    }

    public sealed class CraneDataset
    {
        private struct Frame
        {
            public float time;
            public CraneState pp;
            public CraneState lqr;
        }

        private readonly List<Frame> frames = new List<Frame>();

        public float Duration { get { return frames.Count > 0 ? frames[frames.Count - 1].time : 0f; } }
        public int Count { get { return frames.Count; } }

        // CSV format:
        // time,px_pp,py_pp,L_pp,thx_pp,thy_pp,ux_pp,uy_pp,uL_pp,
        // px_lqr,py_lqr,L_lqr,thx_lqr,thy_lqr,ux_lqr,uy_lqr,uL_lqr
        public static bool TryLoad(TextAsset asset, out CraneDataset dataset, out string error)
        {
            dataset = null;
            error = "";
            if (asset == null)
            {
                error = "Missing Assets/Resources/crane_data.csv.";
                return false;
            }

            try
            {
                string[] lines = asset.text.TrimStart('\uFEFF')
                    .Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);

                if (lines.Length < 3)
                {
                    error = "The CSV needs a header and at least two data rows.";
                    return false;
                }

                CraneDataset parsed = new CraneDataset();
                float previousTime = float.NegativeInfinity;

                for (int row = 1; row < lines.Length; row++)
                {
                    string[] values = lines[row].Split(',');
                    if (values.Length != 17)
                        throw new FormatException("Row " + (row + 1) + " has " +
                                                  values.Length + " columns; expected 17.");

                    float[] v = new float[17];
                    for (int col = 0; col < v.Length; col++)
                        v[col] = float.Parse(values[col], NumberStyles.Float,
                                             CultureInfo.InvariantCulture);

                    if (float.IsNaN(v[0]) || float.IsInfinity(v[0]) ||
                        v[0] <= previousTime)
                        throw new FormatException("CSV time must strictly increase.");

                    previousTime = v[0];
                    Frame frame = new Frame
                    {
                        time = v[0],
                        pp = ReadState(v, 1),
                        lqr = ReadState(v, 9)
                    };
                    parsed.frames.Add(frame);
                }

                dataset = parsed;
                return true;
            }
            catch (Exception ex)
            {
                error = "Cannot parse crane_data.csv: " + ex.Message;
                return false;
            }
        }

        private static CraneState ReadState(float[] v, int first)
        {
            return new CraneState
            {
                px = v[first],
                py = v[first + 1],
                cableLength = v[first + 2],
                thetaX = v[first + 3],
                thetaY = v[first + 4],
                forceX = v[first + 5],
                forceY = v[first + 6],
                forceL = v[first + 7]
            };
        }

        public void Sample(float time, out CraneState pp, out CraneState lqr)
        {
            if (time <= frames[0].time)
            {
                pp = frames[0].pp;
                lqr = frames[0].lqr;
                return;
            }

            int last = frames.Count - 1;
            if (time >= frames[last].time)
            {
                pp = frames[last].pp;
                lqr = frames[last].lqr;
                return;
            }

            // Binary search, keeping smooth playback even for high-rate MATLAB data.
            int left = 0;
            int right = last;
            while (right - left > 1)
            {
                int mid = (left + right) / 2;
                if (frames[mid].time <= time) left = mid;
                else right = mid;
            }

            Frame a = frames[left];
            Frame b = frames[right];
            float alpha = (time - a.time) / (b.time - a.time);
            pp = CraneState.Lerp(a.pp, b.pp, alpha);
            lqr = CraneState.Lerp(a.lqr, b.lqr, alpha);
        }
    }
}
