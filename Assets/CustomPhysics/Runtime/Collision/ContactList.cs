using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// A growable list of Contact objects that are reused every step,
    /// so the simulation creates no garbage once it has warmed up.
    /// </summary>
    public class ContactList
    {
        readonly List<Contact> pool = new List<Contact>();

        public int Count { get; private set; }

        public Contact this[int index] => pool[index];

        public void Clear()
        {
            Count = 0;
        }

        public void Add(PhysicsBody a, PhysicsBody b, Vector3 point, Vector3 normal, float penetration)
        {
            if (Count == pool.Count) pool.Add(new Contact());
            pool[Count].Set(a, b, point, normal, penetration);
            Count++;
        }
    }
}
