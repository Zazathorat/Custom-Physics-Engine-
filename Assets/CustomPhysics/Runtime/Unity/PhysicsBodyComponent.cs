using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// Add this to any GameObject placed by hand in a scene to simulate it with the
    /// custom engine. Size comes from the transform scale (Unity's 1x1x1 cube / sphere).
    /// Remove any Unity Collider or Rigidbody from the object.
    /// </summary>
    public class PhysicsBodyComponent : MonoBehaviour
    {
        public ShapeType Shape = ShapeType.Box;
        [Tooltip("0 = static (never moves).")]
        public float Mass = 1f;
        [Range(0f, 1f)] public float Restitution = 0.3f;
        [Range(0f, 1f)] public float Friction = 0.5f;
        public Vector3 InitialVelocity;

        public PhysicsBody Body { get; private set; }

        void Start()
        {
            var world = PhysicsWorldBehaviour.Instance;
            if (world == null)
            {
                Debug.LogError("PhysicsBodyComponent needs a PhysicsWorldBehaviour in the scene.", this);
                enabled = false;
                return;
            }

            Vector3 s = transform.lossyScale;
            switch (Shape)
            {
                case ShapeType.Sphere:
                    Body = PhysicsBody.CreateSphere(transform.position, 0.5f * Mathf.Max(s.x, Mathf.Max(s.y, s.z)), Mass);
                    break;
                case ShapeType.Box:
                    Body = PhysicsBody.CreateBox(transform.position, transform.rotation, 0.5f * s, Mass);
                    break;
                default:
                    Body = PhysicsBody.CreatePlane(transform.position, transform.up);
                    break;
            }
            Body.Restitution = Restitution;
            Body.Friction = Friction;
            Body.Velocity = InitialVelocity;

            // Planes stay where they are; everything else follows the simulation.
            world.AddBody(Body, Shape == ShapeType.Plane ? null : transform);
        }

        void OnDestroy()
        {
            var world = PhysicsWorldBehaviour.Instance;
            if (world != null && Body != null) world.World.Remove(Body);
        }
    }
}
