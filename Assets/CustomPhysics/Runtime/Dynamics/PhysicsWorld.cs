using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;

namespace CustomPhysics
{
    [System.Serializable]
    public class PhysicsSettings
    {
        public Vector3 Gravity = new Vector3(0f, -9.81f, 0f);
        [Tooltip("Seconds per physics step. 1/120 is a good balance of accuracy and cost.")]
        public float FixedTimeStep = 1f / 120f;
        [Tooltip("Caps the steps per frame so a slow frame cannot snowball (the 'spiral of death').")]
        public int MaxStepsPerFrame = 8;
        public int SolverIterations = 12;
        [Range(0f, 1f)] public float Baumgarte = 0.2f;
        public float PenetrationSlop = 0.01f;
        public float RestitutionThreshold = 1.0f;
        public bool UseSpatialHash = true;
        public float CellSize = 2f;
        public bool AllowSleeping = true;
        public float SleepVelocity = 0.08f;
        public float SleepAngularVelocity = 0.1f;
        public float TimeToSleep = 0.5f;
    }

    /// <summary>
    /// The whole simulation. One call to Step(dt):
    ///   1. integrate forces into velocities
    ///   2. broad phase   -> candidate pairs
    ///   3. narrow phase  -> contacts
    ///   4. solve contact impulses
    ///   5. integrate velocities into positions
    ///   6. put resting bodies to sleep
    /// </summary>
    public class PhysicsWorld
    {
        public PhysicsSettings Settings;
        public readonly List<PhysicsBody> Bodies = new List<PhysicsBody>();
        public readonly ContactList Contacts = new ContactList();

        // Profiling numbers for the debug overlay and benchmarks.
        public float LastStepMs { get; private set; }
        public int LastPairCount { get; private set; }
        public int LastBroadPhaseTests { get; private set; }
        public int AwakeCount { get; private set; }

        readonly List<Aabb> aabbs = new List<Aabb>();
        readonly List<BodyPair> pairs = new List<BodyPair>();
        readonly List<int> planeIndices = new List<int>();
        readonly NaiveBroadPhase naive = new NaiveBroadPhase();
        SpatialHashBroadPhase spatialHash;
        readonly Stopwatch stopwatch = new Stopwatch();
        float accumulator;

        public PhysicsWorld(PhysicsSettings settings = null)
        {
            Settings = settings ?? new PhysicsSettings();
            spatialHash = new SpatialHashBroadPhase(Settings.CellSize);
        }

        public PhysicsBody Add(PhysicsBody body)
        {
            body.Id = Bodies.Count;
            Bodies.Add(body);
            return body;
        }

        public void Remove(PhysicsBody body)
        {
            int index = Bodies.IndexOf(body);
            if (index < 0) return;
            Bodies.RemoveAt(index);
            for (int i = index; i < Bodies.Count; i++) Bodies[i].Id = i;
            body.Id = -1;
        }

        public void Clear()
        {
            Bodies.Clear();
            Contacts.Clear();
            accumulator = 0f;
        }

        /// <summary>
        /// Advances by real frame time using a fixed timestep. Leftover time is carried to
        /// the next frame, so the simulation is the same at 30 or 240 FPS.
        /// Returns the number of steps taken.
        /// </summary>
        public int Update(float frameDeltaTime)
        {
            accumulator += frameDeltaTime;
            int steps = 0;
            while (accumulator >= Settings.FixedTimeStep && steps < Settings.MaxStepsPerFrame)
            {
                Step(Settings.FixedTimeStep);
                accumulator -= Settings.FixedTimeStep;
                steps++;
            }
            if (steps == Settings.MaxStepsPerFrame) accumulator = 0f; // drop time we cannot afford
            return steps;
        }

        public void Step(float dt)
        {
            stopwatch.Restart();

            IntegrateVelocities(dt);
            FindContacts();
            ContactSolver.Prepare(Contacts, dt, Settings);
            for (int i = 0; i < Settings.SolverIterations; i++) ContactSolver.SolveVelocities(Contacts);
            IntegratePositions(dt);
            UpdateSleep(dt);

            stopwatch.Stop();
            LastStepMs = (float)stopwatch.Elapsed.TotalMilliseconds;
        }

        // ---------- 1. Forces -> velocities (semi-implicit Euler, part 1) ----------
        void IntegrateVelocities(float dt)
        {
            for (int i = 0; i < Bodies.Count; i++)
            {
                PhysicsBody b = Bodies[i];
                if (b.IsStatic || b.IsSleeping)
                {
                    b.ConsumeForce();
                    b.ConsumeTorque();
                    continue;
                }

                Vector3 acceleration = b.ConsumeForce() * b.InvMass;
                if (b.UseGravity) acceleration += Settings.Gravity;
                b.Velocity += acceleration * dt;
                b.AngularVelocity += b.ApplyInvInertia(b.ConsumeTorque()) * dt;

                // Drag as exponential-style damping: v *= 1 / (1 + c dt). Stable for any dt.
                b.Velocity *= 1f / (1f + b.LinearDrag * dt);
                b.AngularVelocity *= 1f / (1f + b.AngularDrag * dt);
            }
        }

        // ---------- 2 + 3. Broad phase and narrow phase ----------
        void FindContacts()
        {
            Contacts.Clear();
            aabbs.Clear();
            planeIndices.Clear();

            for (int i = 0; i < Bodies.Count; i++)
            {
                aabbs.Add(Bodies[i].ComputeAabb());
                if (Bodies[i].Shape == ShapeType.Plane) planeIndices.Add(i);
            }

            IBroadPhase broadPhase = naive;
            if (Settings.UseSpatialHash)
            {
                spatialHash.CellSize = Settings.CellSize;
                broadPhase = spatialHash;
            }
            broadPhase.FindPairs(Bodies, aabbs, pairs);
            LastBroadPhaseTests = broadPhase.LastTestCount;
            LastPairCount = pairs.Count;

            for (int p = 0; p < pairs.Count; p++)
            {
                TryCollide(Bodies[pairs[p].A], Bodies[pairs[p].B]);
            }

            // Planes are infinite, so they skip the broad phase and are tested against everyone.
            for (int p = 0; p < planeIndices.Count; p++)
            {
                PhysicsBody plane = Bodies[planeIndices[p]];
                for (int i = 0; i < Bodies.Count; i++)
                {
                    PhysicsBody b = Bodies[i];
                    if (b.Shape == ShapeType.Plane) continue;
                    TryCollide(b, plane);
                }
            }
        }

        void TryCollide(PhysicsBody a, PhysicsBody b)
        {
            bool aActive = !a.IsStatic && !a.IsSleeping;
            bool bActive = !b.IsStatic && !b.IsSleeping;
            if (!aActive && !bActive) return; // nothing can change

            int added = CollisionDetection.Collide(a, b, Contacts);
            if (added == 0) return;

            // A sleeping body is only woken by something actually moving. Without this
            // check, two nearly-still neighbours keep waking each other and never sleep.
            if (a.IsSleeping && bActive && IsMovingEnoughToWake(b)) a.Wake();
            if (b.IsSleeping && aActive && IsMovingEnoughToWake(a)) b.Wake();
        }

        bool IsMovingEnoughToWake(PhysicsBody body)
        {
            float lin = 2f * Settings.SleepVelocity;
            float ang = 2f * Settings.SleepAngularVelocity;
            return body.Velocity.sqrMagnitude > lin * lin || body.AngularVelocity.sqrMagnitude > ang * ang;
        }

        // ---------- 5. Velocities -> positions (semi-implicit Euler, part 2) ----------
        void IntegratePositions(float dt)
        {
            for (int i = 0; i < Bodies.Count; i++)
            {
                PhysicsBody b = Bodies[i];
                if (b.IsStatic || b.IsSleeping) continue;

                b.Position += b.Velocity * dt;

                // Quaternion derivative: dq/dt = 0.5 * (0, w) * q
                Vector3 w = b.AngularVelocity;
                Quaternion q = b.Rotation;
                Quaternion spin = new Quaternion(w.x, w.y, w.z, 0f) * q;
                float h = 0.5f * dt;
                q = new Quaternion(q.x + spin.x * h, q.y + spin.y * h, q.z + spin.z * h, q.w + spin.w * h);
                b.Rotation = Normalize(q);
            }
        }

        // ---------- 6. Sleeping ----------
        void UpdateSleep(float dt)
        {
            int awake = 0;
            float linSq = Settings.SleepVelocity * Settings.SleepVelocity;
            float angSq = Settings.SleepAngularVelocity * Settings.SleepAngularVelocity;

            for (int i = 0; i < Bodies.Count; i++)
            {
                PhysicsBody b = Bodies[i];
                if (b.IsStatic || b.IsSleeping) continue;
                awake++;
                if (!Settings.AllowSleeping) continue;

                if (b.Velocity.sqrMagnitude < linSq && b.AngularVelocity.sqrMagnitude < angSq)
                {
                    b.SleepTimer += dt;
                    if (b.SleepTimer >= Settings.TimeToSleep) b.Sleep();
                }
                else
                {
                    b.SleepTimer = 0f;
                }
            }
            AwakeCount = awake;
        }

        static Quaternion Normalize(Quaternion q)
        {
            float mag = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            if (mag < 1e-9f) return Quaternion.identity;
            float inv = 1f / mag;
            return new Quaternion(q.x * inv, q.y * inv, q.z * inv, q.w * inv);
        }

        public float TotalKineticEnergy()
        {
            float e = 0f;
            for (int i = 0; i < Bodies.Count; i++) e += Bodies[i].KineticEnergy();
            return e;
        }
    }
}
