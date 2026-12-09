using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace CustomPhysics.EditorTools
{
    /// <summary>Adds Tools > Custom Physics menu items that set up and play the demo.</summary>
    public static class PhysicsDemoMenu
    {
        const string ScenePath = "Assets/CustomPhysics/PhysicsDemo.unity";

        [MenuItem("Tools/Custom Physics/Create Demo Scene")]
        public static void CreateDemoScene()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            var sandbox = new GameObject("Sandbox");
            sandbox.AddComponent<CustomPhysics.Demo.SandboxDemo>();
            EditorSceneManager.SaveScene(scene, ScenePath);
            Selection.activeGameObject = sandbox;
            Debug.Log("[Custom Physics] Demo scene created at " + ScenePath + ". Press Play.");
        }

        [MenuItem("Tools/Custom Physics/Open Demo Scene and Play")]
        public static void OpenAndPlay()
        {
            if (AssetDatabase.LoadAssetAtPath<SceneAsset>(ScenePath) == null) CreateDemoScene();
            else
            {
                if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
                EditorSceneManager.OpenScene(ScenePath);
            }
            EditorApplication.EnterPlaymode();
        }
    }
}
