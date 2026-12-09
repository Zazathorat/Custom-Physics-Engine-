using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// Bridges the plain-C# PhysicsWorld to Unity: steps it every frame and copies
    /// body positions and rotations back to their GameObjects' transforms.
    /// Unity's own physics (Rigidbody / Collider) is not used anywhere.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class PhysicsWorldBehaviour : MonoBehaviour
    {
        public static PhysicsWorldBehaviour Instance { get; private set; }

        public PhysicsSettings Settings = new PhysicsSettings();
        public bool Paused;

        public PhysicsWorld World { get; private set; }
        public int StepsLastFrame { get; private set; }

        void Awake()
        {
            Instance = this;
            World = new PhysicsWorld(Settings);
        }

        void OnDestroy()
        {
            if (Instance == this) Instance = null;
        }

        void Update()
        {
            StepsLastFrame = Paused ? 0 : World.Update(Time.deltaTime);
            SyncTransforms();
        }

        /// <summary>Advances exactly one fixed step (used by the "step" key while paused).</summary>
        public void StepOnce()
        {
            World.Step(Settings.FixedTimeStep);
            SyncTransforms();
        }

        public void SyncTransforms()
        {
            var bodies = World.Bodies;
            for (int i = 0; i < bodies.Count; i++)
            {
                if (bodies[i].UserData is Transform t && t != null)
                {
                    t.SetPositionAndRotation(bodies[i].Position, bodies[i].Rotation);
                }
            }
        }

        /// <summary>Registers a body and ties it to a transform that will follow it.</summary>
        public PhysicsBody AddBody(PhysicsBody body, Transform visual)
        {
            body.UserData = visual;
            World.Add(body);
            if (visual != null) visual.SetPositionAndRotation(body.Position, body.Rotation);
            return body;
        }

        public void RemoveBody(PhysicsBody body)
        {
            World.Remove(body);
            if (body.UserData is Transform t && t != null) Destroy(t.gameObject);
        }
    }
}
