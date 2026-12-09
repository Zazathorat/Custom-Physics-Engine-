using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// One contact point between two bodies. Normal always points from A to B.
    /// The solver fields are filled in by ContactSolver.Prepare().
    /// </summary>
    public class Contact
    {
        public PhysicsBody A;
        public PhysicsBody B;
        public Vector3 Point;
        public Vector3 Normal;
        public float Penetration;

        // ---------- Solver cache ----------
        public Vector3 RA;              // contact point relative to A's centre
        public Vector3 RB;              // contact point relative to B's centre
        public Vector3 Tangent1;
        public Vector3 Tangent2;
        public float NormalMass;        // 1 / effective mass along the normal
        public float TangentMass1;
        public float TangentMass2;
        public float Bias;              // target separating velocity (restitution / position fix)
        public float Friction;
        public float NormalImpulse;     // accumulated, clamped >= 0
        public float TangentImpulse1;   // accumulated, clamped to the friction cone
        public float TangentImpulse2;

        public void Set(PhysicsBody a, PhysicsBody b, Vector3 point, Vector3 normal, float penetration)
        {
            A = a;
            B = b;
            Point = point;
            Normal = normal;
            Penetration = penetration;
            NormalImpulse = 0f;
            TangentImpulse1 = 0f;
            TangentImpulse2 = 0f;
        }
    }
}
