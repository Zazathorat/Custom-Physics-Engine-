using UnityEngine;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

namespace CustomPhysics
{
    /// <summary>
    /// Works with both Unity input backends. New Unity 6 projects use the Input System
    /// package by default, where the old Input.GetKeyDown throws an error.
    /// </summary>
    public static class InputHelper
    {
        public static bool Pressed(KeyCode key)
        {
#if ENABLE_INPUT_SYSTEM
            var kb = Keyboard.current;
            if (kb == null) return false;
            var control = ToKey(kb, key);
            return control != null && control.wasPressedThisFrame;
#elif ENABLE_LEGACY_INPUT_MANAGER
            return Input.GetKeyDown(key);
#else
            return false;
#endif
        }

        public static bool Held(KeyCode key)
        {
#if ENABLE_INPUT_SYSTEM
            var kb = Keyboard.current;
            if (kb == null) return false;
            var control = ToKey(kb, key);
            return control != null && control.isPressed;
#elif ENABLE_LEGACY_INPUT_MANAGER
            return Input.GetKey(key);
#else
            return false;
#endif
        }

#if ENABLE_INPUT_SYSTEM
        static UnityEngine.InputSystem.Controls.KeyControl ToKey(Keyboard kb, KeyCode key)
        {
            switch (key)
            {
                case KeyCode.Space: return kb.spaceKey;
                case KeyCode.UpArrow: return kb.upArrowKey;
                case KeyCode.DownArrow: return kb.downArrowKey;
                case KeyCode.LeftArrow: return kb.leftArrowKey;
                case KeyCode.RightArrow: return kb.rightArrowKey;
                case KeyCode.Tab: return kb.tabKey;
                case KeyCode.P: return kb.pKey;
                case KeyCode.N: return kb.nKey;
                case KeyCode.G: return kb.gKey;
                case KeyCode.R: return kb.rKey;
                case KeyCode.B: return kb.bKey;
                case KeyCode.V: return kb.vKey;
                case KeyCode.H: return kb.hKey;
                case KeyCode.Alpha1: return kb.digit1Key;
                case KeyCode.Alpha2: return kb.digit2Key;
                case KeyCode.Alpha3: return kb.digit3Key;
                default: return null;
            }
        }
#endif
    }
}
