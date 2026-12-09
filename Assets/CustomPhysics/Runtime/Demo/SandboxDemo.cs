using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics.Demo
{
    /// <summary>
    /// Builds the whole demo from code: ground, a brick wall, a box pyramid,
    /// two catapults, camera and light. Put it on one empty GameObject and press Play.
    ///
    /// Controls
    ///   Space        fire the selected catapult      Tab      switch catapult
    ///   Up / Down    launch angle                    Left / Right   launch speed
    ///   P            pause / resume                  N        single step while paused
    ///   G            spatial hash on / off           B        drop 500 balls (benchmark)
    ///   V            show contact points             R        reset scene
    ///   1 / 2 / 3    camera views                    H        hide / show help
    /// </summary>
    public class SandboxDemo : MonoBehaviour
    {
        [Header("Wall")]
        public int WallWidth = 8;
        public int WallHeight = 6;
        public Vector3 BrickHalfExtents = new Vector3(0.5f, 0.25f, 0.25f);
        public float WallDistance = 16f;

        [Header("Benchmark")]
        public int BenchmarkBalls = 500;

        PhysicsWorldBehaviour physics;
        readonly List<Catapult> catapults = new List<Catapult>();
        int selected;
        Camera cam;
        DebugOverlay overlay;
        readonly List<Transform> contactMarkers = new List<Transform>();
        bool showContacts;

        static Shader litShader;
        static Shader unlitShader;

        void Awake()
        {
            physics = gameObject.AddComponent<PhysicsWorldBehaviour>();
            overlay = gameObject.AddComponent<DebugOverlay>();
            overlay.Demo = this;
            SetupCameraAndLight();
            BuildScene();
        }

        // ---------------------------------------------------------------
        // Scene building
        // ---------------------------------------------------------------
        void BuildScene()
        {
            // Ground: an infinite static plane for physics, a large flat quad for looks.
            physics.AddBody(PhysicsBody.CreatePlane(Vector3.zero, Vector3.up), null);
            var ground = MakeVisual(PrimitiveType.Plane, new Vector3(8f, 1f, 8f), new Color(0.32f, 0.62f, 0.33f), "Ground");
            ground.position = Vector3.zero;

            BuildWall();
            BuildPyramid(new Vector3(9f, 0f, 12f), 5);

            catapults.Clear();
            catapults.Add(BuildCatapult(new Vector3(-3f, 0f, 0f)));
            catapults.Add(BuildCatapult(new Vector3(3f, 0f, 0f)));
            selected = 0;
            catapults[0].Selected = true;
        }

        void BuildWall()
        {
            Vector3 h = BrickHalfExtents;
            var colorA = new Color(0.72f, 0.33f, 0.25f);
            var colorB = new Color(0.62f, 0.28f, 0.22f);
            int index = 0;
            for (int row = 0; row < WallHeight; row++)
            {
                float y = h.y + row * (2f * h.y);
                if (row % 2 == 0)
                {
                    for (int col = 0; col < WallWidth; col++)
                        AddBrick(new Vector3((col - (WallWidth - 1) * 0.5f) * (2f * h.x), y, WallDistance), h, index++ % 2 == 0 ? colorA : colorB);
                }
                else
                {
                    // Odd rows are shifted by half a brick, like a real wall. Half-bricks fill the
                    // ends; without them the end bricks above would balance on an edge and topple.
                    for (int col = 0; col < WallWidth - 1; col++)
                        AddBrick(new Vector3((col - (WallWidth - 2) * 0.5f) * (2f * h.x), y, WallDistance), h, index++ % 2 == 0 ? colorA : colorB);
                    var half = new Vector3(0.5f * h.x, h.y, h.z);
                    float edge = WallWidth * h.x - half.x;
                    AddBrick(new Vector3(-edge, y, WallDistance), half, colorB);
                    AddBrick(new Vector3(edge, y, WallDistance), half, colorA);
                }
            }
        }

        void AddBrick(Vector3 position, Vector3 halfExtents, Color color)
        {
            // Mass proportional to volume, so half-bricks weigh half as much.
            float mass = halfExtents.x / BrickHalfExtents.x;
            var body = PhysicsBody.CreateBox(position, Quaternion.identity, halfExtents, mass);
            body.Friction = 0.7f;
            body.Restitution = 0.1f;
            physics.AddBody(body, MakeVisual(PrimitiveType.Cube, 2f * halfExtents * 0.98f, color, "Brick"));
        }

        void BuildPyramid(Vector3 basePos, int levels)
        {
            var h = new Vector3(0.4f, 0.4f, 0.4f);
            for (int level = 0; level < levels; level++)
            {
                int count = levels - level;
                for (int i = 0; i < count; i++)
                {
                    float x = basePos.x + (i - (count - 1) * 0.5f) * (2f * h.x);
                    float y = h.y + level * (2f * h.y);
                    var body = PhysicsBody.CreateBox(new Vector3(x, y, basePos.z), Quaternion.identity, h, 1.5f);
                    body.Friction = 0.7f;
                    body.Restitution = 0.1f;
                    var color = Color.Lerp(new Color(0.25f, 0.5f, 0.85f), new Color(0.6f, 0.8f, 1f), level / (float)levels);
                    physics.AddBody(body, MakeVisual(PrimitiveType.Cube, 2f * h * 0.98f, color, "Crate"));
                }
            }
        }

        Catapult BuildCatapult(Vector3 position)
        {
            var root = new GameObject("Catapult").transform;
            root.position = position;
            root.rotation = Quaternion.identity; // faces +Z, towards the wall

            var wood = new Color(0.45f, 0.3f, 0.18f);
            var frame = MakeVisual(PrimitiveType.Cube, new Vector3(1.4f, 0.3f, 2f), wood, "Base");
            frame.SetParent(root, false);
            frame.localPosition = new Vector3(0f, 0.15f, 0f);

            var post = MakeVisual(PrimitiveType.Cube, new Vector3(0.2f, 1f, 0.2f), wood, "Post");
            post.SetParent(root, false);
            post.localPosition = new Vector3(0f, 0.8f, 0f);

            var pivot = new GameObject("ArmPivot").transform;
            pivot.SetParent(root, false);
            pivot.localPosition = new Vector3(0f, 1.1f, 0f);
            var arm = MakeVisual(PrimitiveType.Cube, new Vector3(0.15f, 1.3f, 0.15f), wood * 1.2f, "Arm");
            arm.SetParent(pivot, false);
            arm.localPosition = new Vector3(0f, 0.65f, 0f);

            var catapult = root.gameObject.AddComponent<Catapult>();
            catapult.Arm = pivot;

            var line = root.gameObject.AddComponent<LineRenderer>();
            line.widthMultiplier = 0.06f;
            line.material = MakeMaterial(new Color(1f, 0.9f, 0.2f), unlit: true);
            line.positionCount = 0;
            catapult.Trajectory = line;
            return catapult;
        }

        void SetupCameraAndLight()
        {
            cam = Camera.main;
            if (cam == null)
            {
                cam = new GameObject("Main Camera").AddComponent<Camera>();
                cam.tag = "MainCamera";
            }
            SetCameraView(1);

            if (FindFirstObjectByType<Light>() == null)
            {
                var light = new GameObject("Sun").AddComponent<Light>();
                light.type = LightType.Directional;
                light.intensity = 1.2f;
                light.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
                light.shadows = LightShadows.Soft;
            }
        }

        void SetCameraView(int view)
        {
            switch (view)
            {
                case 1: // behind the catapults
                    cam.transform.position = new Vector3(0f, 7f, -11f);
                    cam.transform.LookAt(new Vector3(0f, 2f, 10f));
                    break;
                case 2: // side view, best for seeing the parabola
                    cam.transform.position = new Vector3(-22f, 6f, 8f);
                    cam.transform.LookAt(new Vector3(0f, 3f, 8f));
                    break;
                default: // close-up of the wall
                    cam.transform.position = new Vector3(6f, 4f, WallDistance - 8f);
                    cam.transform.LookAt(new Vector3(0f, 1.5f, WallDistance));
                    break;
            }
        }

        // ---------------------------------------------------------------
        // Controls
        // ---------------------------------------------------------------
        void Update()
        {
            Catapult c = catapults[selected];

            if (InputHelper.Pressed(KeyCode.Space)) c.Fire(physics);
            if (InputHelper.Pressed(KeyCode.Tab))
            {
                c.Selected = false;
                selected = (selected + 1) % catapults.Count;
                catapults[selected].Selected = true;
            }

            float dt = Time.unscaledDeltaTime;
            if (InputHelper.Held(KeyCode.UpArrow)) c.LaunchAngleDeg = Mathf.Clamp(c.LaunchAngleDeg + 30f * dt, 5f, 80f);
            if (InputHelper.Held(KeyCode.DownArrow)) c.LaunchAngleDeg = Mathf.Clamp(c.LaunchAngleDeg - 30f * dt, 5f, 80f);
            if (InputHelper.Held(KeyCode.RightArrow)) c.LaunchSpeed = Mathf.Clamp(c.LaunchSpeed + 8f * dt, 4f, 40f);
            if (InputHelper.Held(KeyCode.LeftArrow)) c.LaunchSpeed = Mathf.Clamp(c.LaunchSpeed - 8f * dt, 4f, 40f);

            if (InputHelper.Pressed(KeyCode.P)) physics.Paused = !physics.Paused;
            if (InputHelper.Pressed(KeyCode.N) && physics.Paused) physics.StepOnce();
            if (InputHelper.Pressed(KeyCode.G)) physics.Settings.UseSpatialHash = !physics.Settings.UseSpatialHash;
            if (InputHelper.Pressed(KeyCode.B)) DropBenchmarkBalls();
            if (InputHelper.Pressed(KeyCode.V)) showContacts = !showContacts;
            if (InputHelper.Pressed(KeyCode.R)) ResetScene();
            if (InputHelper.Pressed(KeyCode.H)) overlay.ShowHelp = !overlay.ShowHelp;
            if (InputHelper.Pressed(KeyCode.Alpha1)) SetCameraView(1);
            if (InputHelper.Pressed(KeyCode.Alpha2)) SetCameraView(2);
            if (InputHelper.Pressed(KeyCode.Alpha3)) SetCameraView(3);
        }

        void LateUpdate()
        {
            UpdateContactMarkers();
        }

        public Catapult SelectedCatapult => catapults.Count > 0 ? catapults[selected] : null;
        public PhysicsWorldBehaviour PhysicsBehaviour => physics;

        void DropBenchmarkBalls()
        {
            var rng = new System.Random(42);
            for (int i = 0; i < BenchmarkBalls; i++)
            {
                var pos = new Vector3(
                    (float)rng.NextDouble() * 24f - 12f,
                    10f + (float)rng.NextDouble() * 30f,
                    (float)rng.NextDouble() * 24f - 4f);
                var body = PhysicsBody.CreateSphere(pos, 0.3f, 0.5f);
                body.Restitution = 0.3f;
                var color = Color.HSVToRGB((float)rng.NextDouble(), 0.6f, 0.95f);
                physics.AddBody(body, MakeVisual(PrimitiveType.Sphere, Vector3.one * 0.6f, color, "BenchBall"));
            }
        }

        void ResetScene()
        {
            var world = physics.World;
            for (int i = world.Bodies.Count - 1; i >= 0; i--)
            {
                if (world.Bodies[i].UserData is Transform t && t != null) Destroy(t.gameObject);
            }
            world.Clear();
            foreach (var c in catapults) Destroy(c.gameObject);
            foreach (var m in contactMarkers) Destroy(m.gameObject);
            contactMarkers.Clear();
            var ground = GameObject.Find("Ground");
            if (ground != null) Destroy(ground);
            BuildScene();
        }

        void UpdateContactMarkers()
        {
            var contacts = physics.World.Contacts;
            int shown = showContacts ? Mathf.Min(contacts.Count, 400) : 0;
            while (contactMarkers.Count < shown)
            {
                contactMarkers.Add(MakeVisual(PrimitiveType.Sphere, Vector3.one * 0.08f, Color.red, "Contact", unlit: true));
            }
            for (int i = 0; i < contactMarkers.Count; i++)
            {
                bool active = i < shown;
                if (contactMarkers[i].gameObject.activeSelf != active) contactMarkers[i].gameObject.SetActive(active);
                if (active) contactMarkers[i].position = contacts[i].Point;
            }
        }

        // ---------------------------------------------------------------
        // Visual helpers (no Unity physics: colliders on primitives are removed)
        // ---------------------------------------------------------------
        public static Transform MakeVisual(PrimitiveType type, Vector3 scale, Color color, string name, bool unlit = false)
        {
            var go = GameObject.CreatePrimitive(type);
            go.name = name;
            var collider = go.GetComponent<Collider>();
            if (collider != null) Destroy(collider);
            go.transform.localScale = scale;
            go.GetComponent<Renderer>().sharedMaterial = MakeMaterial(color, unlit);
            return go.transform;
        }

        static readonly Dictionary<Color, Material> materialCache = new Dictionary<Color, Material>();

        public static Material MakeMaterial(Color color, bool unlit = false)
        {
            Color key = unlit ? new Color(color.r, color.g, color.b, 0.999f) : color;
            if (materialCache.TryGetValue(key, out Material cached) && cached != null) return cached;

            if (litShader == null)
                litShader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            if (unlitShader == null)
                unlitShader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");

            var mat = new Material(unlit ? unlitShader : litShader) { color = color };
            materialCache[key] = mat;
            return mat;
        }
    }
}
