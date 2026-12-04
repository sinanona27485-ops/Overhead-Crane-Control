# Robust Anti-Sway Control of an Overhead Crane — Unity 6.3 LTS Demo

This is a **MATLAB-driven 3D comparison** of Pole Placement and LQR control
for an overhead crane with X trolley, Y bridge and Z hoist movement.

## Start the project

1. Extract the project ZIP.
2. In **Unity Hub**, choose **Add project from disk** and select the
   `OverheadCraneUnity` folder.
3. Open with **Unity 6.3 LTS (6000.3.x)**. The project identifies its
   base version as `6000.3.0f1`. If your installed 6.3 LTS patch is newer,
   let Unity Hub open/upgrade the project with that installed 6.3 editor.
4. Wait for Unity to finish importing and compiling the C# scripts.
5. In the top menu choose **Tools > Overhead Crane > Create 3D Demo Scene**.
6. Press **Play**. A blue Pole Placement crane and an orange LQR crane
   will move together using the bundled 15-second sample data.

The scene is generated inside `Assets/Scenes/CraneDemo.unity`.
No external 3D models, purchased assets, or prefab packages are required.

## On-screen controls

- **Play/Pause** — stop and resume the motion
- **Restart** — jump to 0 s
- **0.5x / 1x / 2x** — change playback speed
- **Scrub** — inspect any moment from 0 to 15 s
- **Loop** — enabled by default (editable on the Playback component)

During **7.0–7.3 s**, both cranes receive the same external force: 10 N in
MATLAB X, 8 N in MATLAB Y, and 0 N in hoist.
A red force marker appears at the crane during the pulse.

The HUD shows positions, cable length, sway angles, and motor forces for
both control methods. Targets are X=2 m, Y=1.5 m, cable=0.8 m.

## Connect your own MATLAB simulation

1. Open and run `Crane_Control_Reviewed.m` in MATLAB.
2. In the **same MATLAB workspace**, run `ExportToUnity.m` from this project.
3. It regenerates `Assets/Resources/crane_data.csv`.
4. Return to Unity. Wait for the CSV to re-import, then press Play again.

The CSV has 17 columns:

```text
time,
px_pp,py_pp,L_pp,thx_pp,thy_pp,ux_pp,uy_pp,uL_pp,
px_lqr,py_lqr,L_lqr,thx_lqr,thy_lqr,ux_lqr,uy_lqr,uL_lqr
```

Units: seconds, meters, **radians** for angles, and newtons for forces.
The data player interpolates between CSV rows, and accepts non-uniform time
samples if you export raw ODE45 points instead.

## Coordinate mapping

| MATLAB state | Unity |
|---|---|
| p_x | World-local X |
| p_y | World-local Z |
| L | Downward rope length along negative Y |
| theta_x | X-direction payload deflection |
| theta_y | Z-direction payload deflection |

The moving load is positioned with a small-angle geometric projection
consistent with the nominal linear crane visualization.

## Technical notes

- **The MATLAB simulation remains the source of truth.** Unity animates the
  states from CSV and does not independently re-integrate a different crane
  model. This avoids controller/physics disagreement between MATLAB and Unity.
- The included CSV was computed from the latest nominal model:
  Mx=My=12 kg, payload 2.5 kg, L0=1.2 m, g=9.81, b=0.5,
  15-second run, PP vs. LQR with a Luenberger observer.
- This ZIP starts with the built-in renderer and deliberately has no
  URP/HDRP package dependency, so no render-pipeline template download is
  needed. If you copy the `Assets/Crane` scripts into your own Unity 6.3
  URP or HDRP project, the scene builder attempts to choose an appropriate
  Lit shader for that pipeline.
- The model is **linearized at fixed nominal rope length**. The animated
  change from L=1.2 m to 0.8 m does not update the X/Y system matrices.
  A fully coupled variable-length nonlinear model is a future extension.
- No motor saturation, collision avoidance, or cable slack physics is enforced.
  Treat this as a controller visualization and learning project, not
  industrial crane software.

## Script files

- `Assets/Crane/Runtime/CraneDataset.cs`: parses/interpolates MATLAB CSV
- `Assets/Crane/Runtime/CraneRigView.cs`: positions bridge, trolley, rope and load
- `Assets/Crane/Runtime/CranePlaybackController.cs`: controls play/scrub/HUD
- `Assets/Crane/Editor/CraneSceneBuilder.cs`: one-click Unity scene creation
- `ExportToUnity.m`: regenerates Unity data from your MATLAB script
