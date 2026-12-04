using OverheadCraneDemo;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;

public static class CraneSceneBuilder
{
    private const string ScenePath = "Assets/Scenes/CraneDemo.unity";
    private const float HoistHeight = 3.25f;
    private const string MaterialFolder = "Assets/Crane/Materials";

    [MenuItem("Tools/Overhead Crane/Create 3D Demo Scene")]
    public static void CreateScene()
    {
        if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
            return;

        if (!AssetDatabase.IsValidFolder(MaterialFolder))
            AssetDatabase.CreateFolder("Assets/Crane", "Materials");

        Material floorMat = MakeMaterial("WarehouseFloor", new Color(0.13f, 0.19f, 0.26f));
        Material lineMat = MakeMaterial("GroundLine", new Color(0.20f, 0.28f, 0.35f));
        Material metalMat = MakeMaterial("MetalStructure", new Color(0.49f, 0.57f, 0.66f));
        Material darkMat = MakeMaterial("DarkSteel", new Color(0.16f, 0.23f, 0.31f));
        Material ppMat = MakeMaterial("PolePlacementBlue", new Color(0.13f, 0.44f, 0.95f));
        Material lqrMat = MakeMaterial("LQROrange", new Color(1.0f, 0.44f, 0.16f));
        Material payloadMat = MakeMaterial("PayloadGold", new Color(0.97f, 0.73f, 0.22f));
        Material targetMat = MakeMaterial("TargetMint", new Color(0.21f, 0.92f, 0.68f));
        Material windMat = MakeMaterial("WindRed", new Color(1.0f, 0.18f, 0.24f));

        Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        RenderSettings.ambientLight = new Color(0.68f, 0.73f, 0.80f);
        RenderSettings.fog = false;

        GameObject warehouse = new GameObject("Overhead Crane Warehouse");

        CraneRigView pp = CreateRig("Pole Placement (blue)", warehouse.transform, -4.2f,
                                    floorMat, lineMat, metalMat, darkMat,
                                    ppMat, payloadMat, targetMat, windMat);

        CraneRigView lqr = CreateRig("LQR (orange)", warehouse.transform, 2.2f,
                                     floorMat, lineMat, metalMat, darkMat,
                                     lqrMat, payloadMat, targetMat, windMat);

        GameObject playbackObject = new GameObject("MATLAB Data Playback - 15 Seconds");
        CranePlaybackController playback = playbackObject.AddComponent<CranePlaybackController>();
        playback.polePlacementRig = pp;
        playback.lqrRig = lqr;
        playback.playing = true;
        playback.loop = true;
        playback.playbackSpeed = 1f;

        GameObject cameraObject = new GameObject("Main Camera");
        cameraObject.tag = "MainCamera";
        Camera camera = cameraObject.AddComponent<Camera>();
        camera.fieldOfView = 60f;
        camera.nearClipPlane = 0.1f;
        camera.farClipPlane = 150f;
        camera.transform.position = new Vector3(0f, 8.0f, -15.5f);
        camera.transform.LookAt(new Vector3(0f, 1.7f, 1f));
        cameraObject.AddComponent<AudioListener>();

        GameObject sunlight = new GameObject("Overhead Warehouse Lighting");
        Light sun = sunlight.AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.intensity = 1.5f;
        sun.color = new Color(1f, 0.97f, 0.90f);
        sunlight.transform.rotation = Quaternion.Euler(43f, -35f, 0f);

        AssetDatabase.SaveAssets();
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        Selection.activeGameObject = playbackObject;

        Debug.Log("Crane demo scene created: " + ScenePath);
        EditorUtility.DisplayDialog("Crane Demo Ready",
            "The X/Y/Z crane comparison scene is ready. Press Play.\n\n" +
            "Blue = Pole Placement\nOrange = LQR\n" +
            "External force: t = 7.0 to 7.3 seconds",
            "Open Demo");
    }

    private static CraneRigView CreateRig(
        string label, Transform parent, float xOffset,
        Material floorMat, Material lineMat, Material metalMat, Material darkMat,
        Material controllerMat, Material payloadMat, Material targetMat, Material windMat)
    {
        GameObject root = new GameObject(label);
        root.transform.SetParent(parent, false);
        root.transform.localPosition = new Vector3(xOffset, 0f, 0f);

        CreateCube("Floor Platform", root.transform, new Vector3(1.0f, -0.16f, 1.0f),
                   new Vector3(5.7f, 0.26f, 6.1f), floorMat);

        // Warehouse floor marks
        for (int i = -1; i <= 3; i++)
        {
            CreateCube("Floor X Guide " + i, root.transform,
                new Vector3(i, -0.018f, 1.0f), new Vector3(0.018f, 0.009f, 5.7f), lineMat);
            CreateCube("Floor Z Guide " + i, root.transform,
                new Vector3(1.0f, -0.016f, i), new Vector3(5.3f, 0.009f, 0.018f), lineMat);
        }

        // Fixed long rails and support columns along Unity Z (MATLAB Y).
        foreach (float x in new[] { -0.75f, 2.75f })
        {
            CreateCube("Fixed Y Rail", root.transform,
                       new Vector3(x, HoistHeight, 1f),
                       new Vector3(0.24f, 0.19f, 5.7f), metalMat);

            foreach (float z in new[] { -1.5f, 3.5f })
            {
                CreateCube("Rail Support", root.transform,
                           new Vector3(x, HoistHeight / 2f, z),
                           new Vector3(0.23f, HoistHeight, 0.23f), darkMat);
            }
        }

        // Movable bridge: Z position follows py.
        GameObject bridgeObject = new GameObject("Y Moving Bridge");
        bridgeObject.transform.SetParent(root.transform, false);
        CreateCube("Bridge Beam", bridgeObject.transform,
                   new Vector3(1f, HoistHeight + 0.05f, 0f),
                   new Vector3(4.0f, 0.28f, 0.38f), controllerMat);
        CreateCube("Bridge Under-Beam", bridgeObject.transform,
                   new Vector3(1f, HoistHeight - 0.16f, 0f),
                   new Vector3(3.3f, 0.09f, 0.18f), metalMat);

        // Movable trolley: its X position follows px.
        GameObject trolleyObject = new GameObject("X Moving Trolley");
        trolleyObject.transform.SetParent(bridgeObject.transform, false);
        CreateCube("Trolley Carriage", trolleyObject.transform,
                   Vector3.zero, new Vector3(0.60f, 0.37f, 0.68f), darkMat);
        CreateCube("Trolley Top", trolleyObject.transform,
                   new Vector3(0f, 0.25f, 0f),
                   new Vector3(0.45f, 0.15f, 0.48f), controllerMat);

        // Moving load and a visible vertical cable.
        GameObject payload = CreateCube("Suspended Payload", root.transform,
                            new Vector3(0f, HoistHeight - 1.2f, 0f),
                            new Vector3(0.46f, 0.46f, 0.46f), payloadMat);
        GameObject cableObject = new GameObject("Variable Length Cable");
        cableObject.transform.SetParent(root.transform, false);
        LineRenderer cable = cableObject.AddComponent<LineRenderer>();
        cable.useWorldSpace = false;
        cable.positionCount = 2;
        cable.startWidth = 0.036f;
        cable.endWidth = 0.036f;
        cable.numCapVertices = 4;
        cable.sharedMaterial = darkMat;
        cable.startColor = Color.white;
        cable.endColor = Color.white;
        cable.shadowCastingMode = ShadowCastingMode.Off;

        // Green target zone at X=2m, Y=1.5m.
        GameObject target = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        target.name = "Target Zone (2.0m X, 1.5m Y)";
        target.transform.SetParent(root.transform, false);
        target.transform.localPosition = new Vector3(2f, 0.012f, 1.5f);
        target.transform.localScale = new Vector3(0.65f, 0.02f, 0.65f);
        target.GetComponent<Renderer>().sharedMaterial = targetMat;

        // Red horizontal arrow visible only when the disturbance is active.
        GameObject wind = new GameObject("External Force Indicator 7.0-7.3s");
        wind.transform.SetParent(root.transform, false);
        CreateCube("Force Arrow Shaft", wind.transform,
                   new Vector3(0f, 0f, 0f), new Vector3(0.72f, 0.09f, 0.09f), windMat);
        CreateCube("Force Arrow Head", wind.transform,
                   new Vector3(0.43f, 0f, 0f), new Vector3(0.24f, 0.20f, 0.20f), windMat);
        wind.SetActive(false);

        CraneRigView view = root.AddComponent<CraneRigView>();
        view.bridgeHeight = HoistHeight;
        view.bridge = bridgeObject.transform;
        view.trolley = trolleyObject.transform;
        view.payload = payload.transform;
        view.cable = cable;
        view.disturbanceArrow = wind.transform;

        return view;
    }

    private static GameObject CreateCube(
        string name, Transform parent, Vector3 position, Vector3 scale, Material material)
    {
        GameObject go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        go.name = name;
        go.transform.SetParent(parent, false);
        go.transform.localPosition = position;
        go.transform.localScale = scale;
        go.GetComponent<Renderer>().sharedMaterial = material;
        return go;
    }

    private static Material MakeMaterial(string name, Color color)
    {
        string path = MaterialFolder + "/" + name + ".mat";
        Material existing = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (existing != null) return existing;

        Shader shader = Shader.Find("Standard");
        if (GraphicsSettings.currentRenderPipeline != null)
        {
            string pipelineName = GraphicsSettings.currentRenderPipeline.GetType().Name;
            shader = pipelineName.Contains("HD")
                ? Shader.Find("HDRP/Lit")
                : Shader.Find("Universal Render Pipeline/Lit");
        }
        if (shader == null) shader = Shader.Find("Standard");
        if (shader == null) shader = Shader.Find("Unlit/Color");

        Material mat = new Material(shader);
        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", color);
        if (mat.HasProperty("_Color")) mat.SetColor("_Color", color);
        AssetDatabase.CreateAsset(mat, path);
        return mat;
    }
}
