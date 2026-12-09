using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;

namespace CustomPhysics.Tests
{
    /// <summary>
    /// Edit-mode tests: run them from Window > General > Test Runner > EditMode.
    /// The engine is plain C#, so no scene or Play mode is needed.
    /// </summary>
    public class PhysicsTests
    {
        static PhysicsWorld NewWorld(bool sleeping = false)
        {
            var settings = new PhysicsSettings { AllowSleeping = sleeping };
            return new PhysicsWorld(settings);
        }

        // ---------- Integration ----------

        [Test]
        public void FreeFall_MatchesKinematicsFormula()
        {
            // y(t) = y0 - 1/2 g t^2. Semi-implicit Euler is off by about g*dt*t/2 = 0.04 m after 1 s.
            var world = NewWorld();
            var ball = world.Add(PhysicsBody.CreateSphere(new Vector3(0, 100, 0), 0.5f, 1f));
            ball.LinearDrag = 0f;

            for (int i = 0; i < 120; i++) world.Step(1f / 120f);

            float expected = 100f - 0.5f * 9.81f * 1f * 1f;
            Assert.AreEqual(expected, ball.Position.y, 0.05f);
            Assert.AreEqual(-9.81f, ball.Velocity.y, 0.01f);
        }

        [Test]
        public void Projectile_LandsWhereFormulaPredicts()
        {
            // Range on flat ground: R = v^2 sin(2a) / g
            var world = NewWorld();
            float speed = 20f, angle = 45f * Mathf.Deg2Rad;
            var ball = world.Add(PhysicsBody.CreateSphere(Vector3.zero, 0.1f, 1f));
            ball.LinearDrag = 0f;
            ball.Velocity = new Vector3(speed * Mathf.Cos(angle), speed * Mathf.Sin(angle), 0f);

            float dt = 1f / 240f;
            Vector3 previous = ball.Position;
            for (int i = 0; i < 2000; i++)
            {
                previous = ball.Position;
                world.Step(dt);
                if (ball.Position.y < 0f) break;
            }
            float expectedRange = speed * speed * Mathf.Sin(2f * angle) / 9.81f;
            Assert.AreEqual(expectedRange, previous.x, 0.3f);
        }

        // ---------- Narrow phase ----------

        [Test]
        public void SphereSphere_DetectsOverlapAndNormal()
        {
            var a = PhysicsBody.CreateSphere(Vector3.zero, 1f, 1f);
            var b = PhysicsBody.CreateSphere(new Vector3(1.5f, 0, 0), 1f, 1f);
            var contacts = new ContactList();

            Assert.AreEqual(1, CollisionDetection.Collide(a, b, contacts));
            Assert.AreEqual(0.5f, contacts[0].Penetration, 1e-4f);
            Assert.AreEqual(1f, Vector3.Dot(contacts[0].Normal, Vector3.right), 1e-4f);
        }

        [Test]
        public void SphereSphere_SeparatedGivesNoContact()
        {
            var a = PhysicsBody.CreateSphere(Vector3.zero, 1f, 1f);
            var b = PhysicsBody.CreateSphere(new Vector3(2.01f, 0, 0), 1f, 1f);
            Assert.AreEqual(0, CollisionDetection.Collide(a, b, new ContactList()));
        }

        [Test]
        public void SpherePlane_PenetrationDepth()
        {
            var sphere = PhysicsBody.CreateSphere(new Vector3(0, 0.8f, 0), 1f, 1f);
            var plane = PhysicsBody.CreatePlane(Vector3.zero, Vector3.up);
            var contacts = new ContactList();

            Assert.AreEqual(1, CollisionDetection.Collide(sphere, plane, contacts));
            Assert.AreEqual(0.2f, contacts[0].Penetration, 1e-4f);
        }

        [Test]
        public void SphereBox_HitsFace()
        {
            var sphere = PhysicsBody.CreateSphere(new Vector3(0, 1.4f, 0), 0.5f, 1f);
            var box = PhysicsBody.CreateBox(Vector3.zero, Quaternion.identity, Vector3.one, 1f);
            var contacts = new ContactList();

            Assert.AreEqual(1, CollisionDetection.Collide(sphere, box, contacts));
            Assert.AreEqual(0.1f, contacts[0].Penetration, 1e-4f);
            // Normal points from the sphere (A) to the box (B): downwards.
            Assert.AreEqual(-1f, contacts[0].Normal.y, 1e-4f);
        }

        [Test]
        public void BoxBox_SeparatedOnRotatedAxis()
        {
            // Two boxes whose AABBs overlap but which are separated along a face of the rotated box.
            var a = PhysicsBody.CreateBox(Vector3.zero, Quaternion.identity, Vector3.one, 1f);
            var b = PhysicsBody.CreateBox(new Vector3(2.3f, 2.3f, 0), Quaternion.Euler(0, 0, 45), Vector3.one, 1f);
            Assert.AreEqual(0, CollisionDetection.Collide(a, b, new ContactList()));
        }

        [Test]
        public void BoxBox_StackedBoxesGiveFourContacts()
        {
            var bottom = PhysicsBody.CreateBox(Vector3.zero, Quaternion.identity, Vector3.one, 1f);
            var top = PhysicsBody.CreateBox(new Vector3(0, 1.95f, 0), Quaternion.identity, Vector3.one, 1f);
            var contacts = new ContactList();

            Assert.AreEqual(4, CollisionDetection.Collide(bottom, top, contacts));
            for (int i = 0; i < contacts.Count; i++)
            {
                Assert.AreEqual(0.05f, contacts[i].Penetration, 1e-3f);
                Assert.AreEqual(1f, contacts[i].Normal.y, 1e-4f);
            }
        }

        [Test]
        public void BoxPlane_RestingBoxGivesFourContacts()
        {
            var box = PhysicsBody.CreateBox(new Vector3(0, 0.49f, 0), Quaternion.identity, Vector3.one * 0.5f, 1f);
            var plane = PhysicsBody.CreatePlane(Vector3.zero, Vector3.up);
            Assert.AreEqual(4, CollisionDetection.Collide(box, plane, new ContactList()));
        }

        // ---------- Dynamics ----------

        [Test]
        public void HeadOnElasticCollision_ConservesMomentumAndSwapsVelocity()
        {
            var world = NewWorld();
            world.Settings.Gravity = Vector3.zero;
            var a = world.Add(PhysicsBody.CreateSphere(new Vector3(-2, 0, 0), 0.5f, 1f));
            var b = world.Add(PhysicsBody.CreateSphere(new Vector3(2, 0, 0), 0.5f, 1f));
            a.Restitution = b.Restitution = 1f;
            a.LinearDrag = b.LinearDrag = 0f;
            a.Velocity = new Vector3(5, 0, 0);

            float momentumBefore = a.Mass * a.Velocity.x + b.Mass * b.Velocity.x;
            for (int i = 0; i < 240; i++) world.Step(1f / 120f);
            float momentumAfter = a.Mass * a.Velocity.x + b.Mass * b.Velocity.x;

            Assert.AreEqual(momentumBefore, momentumAfter, 1e-3f);
            Assert.AreEqual(0f, a.Velocity.x, 0.1f); // equal masses swap velocities
            Assert.AreEqual(5f, b.Velocity.x, 0.1f);
        }

        [Test]
        public void SphereSettlesOnGround_WithoutSinking()
        {
            var world = NewWorld();
            world.Add(PhysicsBody.CreatePlane(Vector3.zero, Vector3.up));
            var ball = world.Add(PhysicsBody.CreateSphere(new Vector3(0, 3, 0), 0.5f, 1f));
            ball.Restitution = 0.5f;

            for (int i = 0; i < 600; i++) world.Step(1f / 120f);

            Assert.AreEqual(0.5f, ball.Position.y, 0.02f);
            Assert.Less(ball.Velocity.magnitude, 0.05f);
        }

        [Test]
        public void BoxStack_StaysStanding()
        {
            var world = NewWorld(sleeping: true);
            world.Add(PhysicsBody.CreatePlane(Vector3.zero, Vector3.up));
            var boxes = new List<PhysicsBody>();
            for (int i = 0; i < 4; i++)
            {
                boxes.Add(world.Add(PhysicsBody.CreateBox(new Vector3(0, 0.5f + i, 0), Quaternion.identity, Vector3.one * 0.5f, 1f)));
            }

            for (int i = 0; i < 240; i++) world.Step(1f / 120f);

            for (int i = 0; i < boxes.Count; i++)
            {
                Assert.AreEqual(0f, boxes[i].Position.x, 0.05f, $"box {i} slid sideways");
                Assert.AreEqual(0.5f + i, boxes[i].Position.y, 0.06f, $"box {i} sank or jumped");
            }
        }

        [Test]
        public void BouncingBall_EnergyNeverIncreases()
        {
            var world = NewWorld();
            world.Add(PhysicsBody.CreatePlane(Vector3.zero, Vector3.up));
            var ball = world.Add(PhysicsBody.CreateSphere(new Vector3(0, 5, 0), 0.5f, 1f));
            ball.Restitution = 0.8f;
            ball.LinearDrag = 0f;

            float Energy() => ball.KineticEnergy() + ball.Mass * 9.81f * ball.Position.y;
            float start = Energy();
            float maxSeen = start;
            for (int i = 0; i < 1200; i++)
            {
                world.Step(1f / 120f);
                maxSeen = Mathf.Max(maxSeen, Energy());
            }
            Assert.LessOrEqual(maxSeen, start * 1.02f);
            Assert.Less(Energy(), start * 0.5f);
        }

        // ---------- Broad phase ----------

        [Test]
        public void SpatialHash_FindsSamePairsAsNaive()
        {
            var bodies = new List<PhysicsBody>();
            var rng = new System.Random(7);
            for (int i = 0; i < 300; i++)
            {
                var p = new Vector3((float)rng.NextDouble() * 20f, (float)rng.NextDouble() * 20f, (float)rng.NextDouble() * 20f);
                bodies.Add(PhysicsBody.CreateSphere(p, 0.6f, 1f));
            }
            var boxes = new List<Aabb>();
            foreach (var b in bodies) boxes.Add(b.ComputeAabb());

            var naivePairs = new List<BodyPair>();
            var hashPairs = new List<BodyPair>();
            var naive = new NaiveBroadPhase();
            var hash = new SpatialHashBroadPhase(2f);
            naive.FindPairs(bodies, boxes, naivePairs);
            hash.FindPairs(bodies, boxes, hashPairs);

            var expected = new HashSet<long>();
            foreach (var p in naivePairs) expected.Add(((long)p.A << 32) | (uint)p.B);
            var actual = new HashSet<long>();
            foreach (var p in hashPairs) actual.Add(((long)p.A << 32) | (uint)p.B);

            Assert.IsTrue(expected.SetEquals(actual));
            Assert.Less(hash.LastTestCount, naive.LastTestCount / 10);
        }

        [Test]
        public void Benchmark_LogsNaiveVsSpatialHash()
        {
            foreach (int n in new[] { 100, 250, 500, 1000 })
            {
                float naiveMs = RunBenchmark(n, useHash: false);
                float hashMs = RunBenchmark(n, useHash: true);
                Debug.Log($"[Benchmark] {n} spheres: naive {naiveMs:0.00} ms/step, spatial hash {hashMs:0.00} ms/step");
            }
            Assert.Pass();
        }

        static float RunBenchmark(int count, bool useHash)
        {
            var world = NewWorld();
            world.Settings.UseSpatialHash = useHash;
            world.Add(PhysicsBody.CreatePlane(Vector3.zero, Vector3.up));
            var rng = new System.Random(1);
            for (int i = 0; i < count; i++)
            {
                var p = new Vector3((float)rng.NextDouble() * 30f, 0.3f + (float)rng.NextDouble() * 20f, (float)rng.NextDouble() * 30f);
                world.Add(PhysicsBody.CreateSphere(p, 0.3f, 1f));
            }
            for (int i = 0; i < 30; i++) world.Step(1f / 120f); // warm up
            var sw = System.Diagnostics.Stopwatch.StartNew();
            const int steps = 120;
            for (int i = 0; i < steps; i++) world.Step(1f / 120f);
            sw.Stop();
            return (float)sw.Elapsed.TotalMilliseconds / steps;
        }
    }
}
