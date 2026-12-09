using UnityEngine;

namespace CustomPhysics
{
    public enum ShapeType
    {
        Sphere,
        Box,
        Plane
    }

    /// <summary>
    /// A rigid body simulated by our own engine. Plain C# (no MonoBehaviour), so the
    /// whole engine can run headless in unit tests. Unity is only used for maths types.
    /// </summary>
    public class PhysicsBody
    {
        // ---------- Shape ----------
        public ShapeType Shape;
        public float Radius;              // Sphere
        public Vector3 HalfExtents;       // Box (half size on each local axis)
        // Plane: normal = Rotation * Vector3.up, passes through Position. Always static.

        // ---------- Material ----------
        public float Restitution = 0.3f;  // 0 = no bounce, 1 = perfectly elastic
        public float Friction = 0.5f;     // Coulomb friction coefficient (mu)
        public float LinearDrag = 0.01f;  // per second
        public float AngularDrag = 0.05f; // per second
        public bool UseGravity = true;

        // ---------- State ----------
        public Vector3 Position;
        public Quaternion Rotation = Quaternion.identity;
        public Vector3 Velocity;
        public Vector3 AngularVelocity;   // radians per second, world space

        // ---------- Mass properties ----------
        public float Mass { get; private set; }
        public float InvMass { get; private set; }
        /// <summary>Inverse inertia in the body's local frame (diagonal for spheres and boxes).</summary>
        public Vector3 InvInertiaLocal { get; private set; }

        public bool IsStatic => InvMass == 0f;

        // ---------- Accumulators ----------
        Vector3 forceAccum;
        Vector3 torqueAccum;

        // ---------- Sleeping ----------
        public bool IsSleeping;
        public float SleepTimer;

        /// <summary>Index inside the world's body list. Set by PhysicsWorld.</summary>
        public int Id = -1;

        /// <summary>Optional link back to whatever renders this body.</summary>
        public object UserData;

        // ---------- Factories ----------
        public static PhysicsBody CreateSphere(Vector3 position, float radius, float mass)
        {
            var b = new PhysicsBody { Shape = ShapeType.Sphere, Radius = radius, Position = position };
            b.SetMass(mass);
            return b;
        }

        public static PhysicsBody CreateBox(Vector3 position, Quaternion rotation, Vector3 halfExtents, float mass)
        {
            var b = new PhysicsBody
            {
                Shape = ShapeType.Box,
                HalfExtents = halfExtents,
                Position = position,
                Rotation = rotation
            };
            b.SetMass(mass);
            return b;
        }

        /// <summary>An infinite static plane through <paramref name="point"/> facing <paramref name="normal"/>.</summary>
        public static PhysicsBody CreatePlane(Vector3 point, Vector3 normal)
        {
            var b = new PhysicsBody
            {
                Shape = ShapeType.Plane,
                Position = point,
                Rotation = Quaternion.FromToRotation(Vector3.up, normal.normalized),
                UseGravity = false
            };
            b.SetMass(0f);
            return b;
        }

        /// <summary>
        /// Sets mass and recomputes inertia. Mass 0 (or less) makes the body static.
        /// Sphere: I = 2/5 m r^2. Box: Ix = m/3 (hy^2 + hz^2), etc. (h = half extents).
        /// </summary>
        public void SetMass(float mass)
        {
            if (mass <= 0f || Shape == ShapeType.Plane)
            {
                Mass = 0f;
                InvMass = 0f;
                InvInertiaLocal = Vector3.zero;
                return;
            }

            Mass = mass;
            InvMass = 1f / mass;

            Vector3 inertia;
            if (Shape == ShapeType.Sphere)
            {
                float i = 0.4f * mass * Radius * Radius;
                inertia = new Vector3(i, i, i);
            }
            else
            {
                Vector3 h = HalfExtents;
                inertia = new Vector3(
                    mass / 3f * (h.y * h.y + h.z * h.z),
                    mass / 3f * (h.x * h.x + h.z * h.z),
                    mass / 3f * (h.x * h.x + h.y * h.y));
            }
            InvInertiaLocal = new Vector3(1f / inertia.x, 1f / inertia.y, 1f / inertia.z);
        }

        // ---------- Forces ----------
        public void AddForce(Vector3 force)
        {
            forceAccum += force;
            Wake();
        }

        public void AddForceAtPoint(Vector3 force, Vector3 worldPoint)
        {
            forceAccum += force;
            torqueAccum += Vector3.Cross(worldPoint - Position, force);
            Wake();
        }

        public void AddTorque(Vector3 torque)
        {
            torqueAccum += torque;
            Wake();
        }

        /// <summary>Instant change in momentum: dv = J / m.</summary>
        public void ApplyImpulse(Vector3 impulse, Vector3 worldPoint)
        {
            if (IsStatic) return;
            Velocity += impulse * InvMass;
            AngularVelocity += ApplyInvInertia(Vector3.Cross(worldPoint - Position, impulse));
            Wake();
        }

        public Vector3 ConsumeForce()
        {
            Vector3 f = forceAccum;
            forceAccum = Vector3.zero;
            return f;
        }

        public Vector3 ConsumeTorque()
        {
            Vector3 t = torqueAccum;
            torqueAccum = Vector3.zero;
            return t;
        }

        // ---------- Helpers ----------
        /// <summary>
        /// World-space inverse inertia times a vector: R * I_local^-1 * R^T * v.
        /// Rotating into the local frame keeps the inertia diagonal and cheap.
        /// </summary>
        public Vector3 ApplyInvInertia(Vector3 worldVector)
        {
            if (IsStatic) return Vector3.zero;
            Vector3 local = Quaternion.Inverse(Rotation) * worldVector;
            local = Vector3.Scale(InvInertiaLocal, local);
            return Rotation * local;
        }

        /// <summary>Velocity of a point attached to the body: v + w x r.</summary>
        public Vector3 PointVelocity(Vector3 worldPoint)
        {
            return Velocity + Vector3.Cross(AngularVelocity, worldPoint - Position);
        }

        public Vector3 PlaneNormal => Rotation * Vector3.up;

        public Vector3 Axis(int i)
        {
            switch (i)
            {
                case 0: return Rotation * Vector3.right;
                case 1: return Rotation * Vector3.up;
                default: return Rotation * Vector3.forward;
            }
        }

        public Aabb ComputeAabb()
        {
            switch (Shape)
            {
                case ShapeType.Sphere:
                    return new Aabb(Position - Vector3.one * Radius, Position + Vector3.one * Radius);
                case ShapeType.Box:
                {
                    Vector3 ax = Axis(0), ay = Axis(1), az = Axis(2);
                    Vector3 h = HalfExtents;
                    Vector3 e = new Vector3(
                        Mathf.Abs(ax.x) * h.x + Mathf.Abs(ay.x) * h.y + Mathf.Abs(az.x) * h.z,
                        Mathf.Abs(ax.y) * h.x + Mathf.Abs(ay.y) * h.y + Mathf.Abs(az.y) * h.z,
                        Mathf.Abs(ax.z) * h.x + Mathf.Abs(ay.z) * h.y + Mathf.Abs(az.z) * h.z);
                    return new Aabb(Position - e, Position + e);
                }
                default:
                    // Planes are infinite; the world tests them separately from the broad phase.
                    return new Aabb(Vector3.one * float.MinValue, Vector3.one * float.MaxValue);
            }
        }

        public void Wake()
        {
            IsSleeping = false;
            SleepTimer = 0f;
        }

        public void Sleep()
        {
            IsSleeping = true;
            Velocity = Vector3.zero;
            AngularVelocity = Vector3.zero;
        }

        public float KineticEnergy()
        {
            if (IsStatic) return 0f;
            Vector3 wLocal = Quaternion.Inverse(Rotation) * AngularVelocity;
            Vector3 inertia = new Vector3(1f / InvInertiaLocal.x, 1f / InvInertiaLocal.y, 1f / InvInertiaLocal.z);
            float rot = 0.5f * (inertia.x * wLocal.x * wLocal.x + inertia.y * wLocal.y * wLocal.y + inertia.z * wLocal.z * wLocal.z);
            return 0.5f * Mass * Velocity.sqrMagnitude + rot;
        }
    }

    /// <summary>Axis-aligned bounding box used by the broad phase.</summary>
    public struct Aabb
    {
        public Vector3 Min;
        public Vector3 Max;

        public Aabb(Vector3 min, Vector3 max)
        {
            Min = min;
            Max = max;
        }

        public bool Overlaps(Aabb other)
        {
            return Min.x <= other.Max.x && Max.x >= other.Min.x &&
                   Min.y <= other.Max.y && Max.y >= other.Min.y &&
                   Min.z <= other.Max.z && Max.z >= other.Min.z;
        }
    }
}
