using UnityEngine;

namespace CustomPhysics.Demo
{
    /// <summary>
    /// Launches balls with v = speed * (cos(angle) * forward + sin(angle) * up)
    /// and draws the predicted path p(t) = p0 + v t + 1/2 g t^2.
    /// The ball is simulated by our engine, so the line is a live accuracy check.
    /// </summary>
    public class Catapult : MonoBehaviour
    {
        public float LaunchAngleDeg = 35f;
        public float LaunchSpeed = 16f;
        public float BallRadius = 0.35f;
        public float BallMass = 4f;
        public Color BallColor = new Color(0.95f, 0.45f, 0.2f);

        public Transform Arm;
        public LineRenderer Trajectory;
        public bool Selected;

        float armSwing; // 0..1 animation after firing

        public Vector3 LaunchPoint => transform.position + Vector3.up * 1.6f + transform.forward * 0.6f;

        public Vector3 LaunchVelocity
        {
            get
            {
                float a = LaunchAngleDeg * Mathf.Deg2Rad;
                return LaunchSpeed * (Mathf.Cos(a) * transform.forward + Mathf.Sin(a) * Vector3.up);
            }
        }

        public PhysicsBody Fire(PhysicsWorldBehaviour world)
        {
            var body = PhysicsBody.CreateSphere(LaunchPoint, BallRadius, BallMass);
            body.Velocity = LaunchVelocity;
            body.Restitution = 0.4f;
            body.Friction = 0.6f;
            body.LinearDrag = 0f; // no drag, so the flight matches the drawn parabola

            Transform visual = SandboxDemo.MakeVisual(PrimitiveType.Sphere, Vector3.one * (2f * BallRadius), BallColor, "Ball");
            world.AddBody(body, visual);
            armSwing = 1f;
            return body;
        }

        void Update()
        {
            if (Arm != null)
            {
                armSwing = Mathf.MoveTowards(armSwing, 0f, Time.deltaTime * 2.5f);
                float restAngle = -55f;
                float firedAngle = 90f - LaunchAngleDeg;
                Arm.localRotation = Quaternion.Euler(Mathf.Lerp(restAngle, firedAngle, armSwing), 0f, 0f);
            }
            UpdateTrajectory();
        }

        void UpdateTrajectory()
        {
            if (Trajectory == null) return;
            Trajectory.enabled = Selected;
            if (!Selected) return;

            Vector3 g = PhysicsWorldBehaviour.Instance != null
                ? PhysicsWorldBehaviour.Instance.Settings.Gravity
                : new Vector3(0f, -9.81f, 0f);
            Vector3 p0 = LaunchPoint;
            Vector3 v0 = LaunchVelocity;

            const int maxPoints = 60;
            const float dt = 0.05f;
            int count = 0;
            for (int i = 0; i < maxPoints; i++)
            {
                float t = i * dt;
                Vector3 p = p0 + v0 * t + 0.5f * g * t * t;
                if (Trajectory.positionCount <= count) Trajectory.positionCount = count + 1;
                Trajectory.SetPosition(count++, p);
                if (p.y < 0f) break;
            }
            Trajectory.positionCount = count;
        }
    }
}
