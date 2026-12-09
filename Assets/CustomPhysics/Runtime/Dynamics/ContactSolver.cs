using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// Sequential-impulse contact solver (the method used by Box2D and Bullet).
    /// For each contact it computes the impulse that stops the bodies moving into
    /// each other, then repeats over all contacts a few times so stacks settle.
    /// </summary>
    public static class ContactSolver
    {
        /// <summary>
        /// Precomputes per-contact values that do not change during the iterations.
        /// </summary>
        public static void Prepare(ContactList contacts, float dt, PhysicsSettings settings)
        {
            float invDt = dt > 0f ? 1f / dt : 0f;

            for (int i = 0; i < contacts.Count; i++)
            {
                Contact c = contacts[i];
                PhysicsBody a = c.A, b = c.B;

                c.RA = c.Point - a.Position;
                c.RB = c.Point - b.Position;

                c.NormalMass = 1f / EffectiveMass(a, b, c.RA, c.RB, c.Normal);

                BuildTangents(c.Normal, out c.Tangent1, out c.Tangent2);
                c.TangentMass1 = 1f / EffectiveMass(a, b, c.RA, c.RB, c.Tangent1);
                c.TangentMass2 = 1f / EffectiveMass(a, b, c.RA, c.RB, c.Tangent2);

                c.Friction = Mathf.Sqrt(a.Friction * b.Friction);

                // Velocity along the normal before solving. Negative = approaching.
                float vn = Vector3.Dot(b.PointVelocity(c.Point) - a.PointVelocity(c.Point), c.Normal);

                // Restitution: bounce back with e * incoming speed (only for real impacts,
                // so resting objects do not jitter).
                float restitution = Mathf.Max(a.Restitution, b.Restitution);
                float bounceBias = vn < -settings.RestitutionThreshold ? -restitution * vn : 0f;

                // Baumgarte stabilisation: push overlapping bodies apart a little each step.
                float positionBias = settings.Baumgarte * invDt * Mathf.Max(0f, c.Penetration - settings.PenetrationSlop);

                c.Bias = Mathf.Max(bounceBias, positionBias);
            }
        }

        /// <summary>One pass over all contacts. Call SolverIterations times per step.</summary>
        public static void SolveVelocities(ContactList contacts)
        {
            for (int i = 0; i < contacts.Count; i++)
            {
                Contact c = contacts[i];
                PhysicsBody a = c.A, b = c.B;

                // ---- Normal impulse (non-penetration) ----
                Vector3 vRel = b.PointVelocity(c.Point) - a.PointVelocity(c.Point);
                float vn = Vector3.Dot(vRel, c.Normal);
                float lambda = c.NormalMass * (c.Bias - vn);

                // Clamp the accumulated impulse, not the increment: contacts can only push.
                float oldImpulse = c.NormalImpulse;
                c.NormalImpulse = Mathf.Max(oldImpulse + lambda, 0f);
                lambda = c.NormalImpulse - oldImpulse;
                ApplyImpulsePair(a, b, c.RA, c.RB, c.Normal * lambda);

                // ---- Friction impulses (Coulomb cone: |jt| <= mu * jn) ----
                float maxFriction = c.Friction * c.NormalImpulse;

                vRel = b.PointVelocity(c.Point) - a.PointVelocity(c.Point);
                float jt1 = -c.TangentMass1 * Vector3.Dot(vRel, c.Tangent1);
                float old1 = c.TangentImpulse1;
                c.TangentImpulse1 = Mathf.Clamp(old1 + jt1, -maxFriction, maxFriction);
                ApplyImpulsePair(a, b, c.RA, c.RB, c.Tangent1 * (c.TangentImpulse1 - old1));

                vRel = b.PointVelocity(c.Point) - a.PointVelocity(c.Point);
                float jt2 = -c.TangentMass2 * Vector3.Dot(vRel, c.Tangent2);
                float old2 = c.TangentImpulse2;
                c.TangentImpulse2 = Mathf.Clamp(old2 + jt2, -maxFriction, maxFriction);
                ApplyImpulsePair(a, b, c.RA, c.RB, c.Tangent2 * (c.TangentImpulse2 - old2));
            }
        }

        /// <summary>
        /// 1 / K where K = 1/mA + 1/mB + d . [(IA^-1 (rA x d)) x rA] + d . [(IB^-1 (rB x d)) x rB].
        /// K is how much the relative velocity along d changes per unit impulse.
        /// </summary>
        static float EffectiveMass(PhysicsBody a, PhysicsBody b, Vector3 ra, Vector3 rb, Vector3 d)
        {
            Vector3 raXd = Vector3.Cross(ra, d);
            Vector3 rbXd = Vector3.Cross(rb, d);
            float k = 0f;
            if (IsMovable(a)) k += a.InvMass + Vector3.Dot(raXd, a.ApplyInvInertia(raXd));
            if (IsMovable(b)) k += b.InvMass + Vector3.Dot(rbXd, b.ApplyInvInertia(rbXd));
            return k > 1e-9f ? k : 1e-9f;
        }

        static void ApplyImpulsePair(PhysicsBody a, PhysicsBody b, Vector3 ra, Vector3 rb, Vector3 impulse)
        {
            if (IsMovable(a))
            {
                a.Velocity -= impulse * a.InvMass;
                a.AngularVelocity -= a.ApplyInvInertia(Vector3.Cross(ra, impulse));
            }
            if (IsMovable(b))
            {
                b.Velocity += impulse * b.InvMass;
                b.AngularVelocity += b.ApplyInvInertia(Vector3.Cross(rb, impulse));
            }
        }

        /// <summary>Sleeping bodies act like static ones in the solver until something wakes them.</summary>
        static bool IsMovable(PhysicsBody body) => !body.IsStatic && !body.IsSleeping;

        /// <summary>Two unit vectors perpendicular to n and to each other.</summary>
        public static void BuildTangents(Vector3 n, out Vector3 t1, out Vector3 t2)
        {
            Vector3 helper = Mathf.Abs(n.x) > 0.57735f ? new Vector3(n.y, -n.x, 0f) : new Vector3(0f, n.z, -n.y);
            t1 = helper.normalized;
            t2 = Vector3.Cross(n, t1);
        }
    }
}
