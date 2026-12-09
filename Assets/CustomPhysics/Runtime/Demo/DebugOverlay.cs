using UnityEngine;

namespace CustomPhysics.Demo
{
    /// <summary>
    /// On-screen stats: FPS, bodies, contacts, broad-phase tests and step time.
    /// Uses OnGUI so it works in every render pipeline without extra packages.
    /// </summary>
    public class DebugOverlay : MonoBehaviour
    {
        public SandboxDemo Demo;
        public bool ShowHelp = true;

        float smoothedFps;
        float smoothedStepMs;
        GUIStyle box;
        GUIStyle label;

        void Update()
        {
            float fps = 1f / Mathf.Max(Time.unscaledDeltaTime, 1e-5f);
            smoothedFps = Mathf.Lerp(smoothedFps, fps, 0.1f);
            if (Demo != null && Demo.PhysicsBehaviour != null)
                smoothedStepMs = Mathf.Lerp(smoothedStepMs, Demo.PhysicsBehaviour.World.LastStepMs, 0.1f);
        }

        void OnGUI()
        {
            if (Demo == null || Demo.PhysicsBehaviour == null) return;
            if (box == null)
            {
                box = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, padding = new RectOffset(10, 10, 8, 8) };
                label = new GUIStyle(GUI.skin.label) { fontSize = 14, richText = true };
            }

            var pw = Demo.PhysicsBehaviour;
            var world = pw.World;
            var c = Demo.SelectedCatapult;

            string text =
                $"<b>Custom Physics Engine</b>\n" +
                $"FPS: {smoothedFps:0}    step: {smoothedStepMs:0.00} ms x {pw.StepsLastFrame}\n" +
                $"Bodies: {world.Bodies.Count}   awake: {world.AwakeCount}\n" +
                $"Contacts: {world.Contacts.Count}   pairs: {world.LastPairCount}\n" +
                $"Broad phase: {(pw.Settings.UseSpatialHash ? "spatial hash" : "naive O(n²)")}   tests: {world.LastBroadPhaseTests}\n" +
                $"Kinetic energy: {world.TotalKineticEnergy():0.0} J\n" +
                (c != null ? $"Catapult: angle {c.LaunchAngleDeg:0}°  speed {c.LaunchSpeed:0.0} m/s\n" : "") +
                (pw.Paused ? "<color=yellow><b>PAUSED</b></color> (N = step)\n" : "");

            if (ShowHelp)
            {
                text += "\n<b>Controls</b>\n" +
                        "Space fire · Tab switch catapult\n" +
                        "↑/↓ angle · ←/→ speed\n" +
                        "P pause · N step · G broad phase\n" +
                        "B drop 500 balls · V contacts\n" +
                        "R reset · 1/2/3 camera · H help";
            }

            float height = ShowHelp ? 290f : 185f;
            GUI.Box(new Rect(10, 10, 360, height), GUIContent.none, box);
            GUI.Label(new Rect(20, 16, 345, height - 10), text, label);
        }
    }
}
