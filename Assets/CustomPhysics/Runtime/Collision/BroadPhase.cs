using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    /// <summary>A candidate pair from the broad phase (indices into the body list, A &lt; B).</summary>
    public struct BodyPair
    {
        public int A;
        public int B;

        public BodyPair(int a, int b)
        {
            A = a;
            B = b;
        }
    }

    public interface IBroadPhase
    {
        /// <summary>Fills <paramref name="pairs"/> with every pair whose AABBs overlap.</summary>
        void FindPairs(List<PhysicsBody> bodies, List<Aabb> boxes, List<BodyPair> pairs);

        /// <summary>How many AABB overlap tests the last call made (for profiling).</summary>
        int LastTestCount { get; }
    }

    /// <summary>Checks every pair: n(n-1)/2 tests. Simple, and the baseline to beat.</summary>
    public class NaiveBroadPhase : IBroadPhase
    {
        public int LastTestCount { get; private set; }

        public void FindPairs(List<PhysicsBody> bodies, List<Aabb> boxes, List<BodyPair> pairs)
        {
            pairs.Clear();
            int tests = 0;
            for (int i = 0; i < bodies.Count; i++)
            {
                if (bodies[i].Shape == ShapeType.Plane) continue;
                for (int j = i + 1; j < bodies.Count; j++)
                {
                    if (bodies[j].Shape == ShapeType.Plane) continue;
                    tests++;
                    if (boxes[i].Overlaps(boxes[j])) pairs.Add(new BodyPair(i, j));
                }
            }
            LastTestCount = tests;
        }
    }

    /// <summary>
    /// Uniform-grid spatial hash. Each body is put into every cell its AABB touches;
    /// only bodies sharing a cell are tested. With evenly spread bodies the cost is
    /// close to O(n) instead of O(n^2).
    /// </summary>
    public class SpatialHashBroadPhase : IBroadPhase
    {
        public float CellSize;
        public int LastTestCount { get; private set; }

        readonly Dictionary<long, List<int>> cells = new Dictionary<long, List<int>>();
        readonly Stack<List<int>> listPool = new Stack<List<int>>();
        readonly HashSet<long> seenPairs = new HashSet<long>();

        public SpatialHashBroadPhase(float cellSize)
        {
            CellSize = Mathf.Max(0.01f, cellSize);
        }

        public void FindPairs(List<PhysicsBody> bodies, List<Aabb> boxes, List<BodyPair> pairs)
        {
            pairs.Clear();
            seenPairs.Clear();
            foreach (var list in cells.Values)
            {
                list.Clear();
                listPool.Push(list);
            }
            cells.Clear();

            float inv = 1f / CellSize;
            for (int i = 0; i < bodies.Count; i++)
            {
                if (bodies[i].Shape == ShapeType.Plane) continue;
                Aabb box = boxes[i];
                int x0 = Mathf.FloorToInt(box.Min.x * inv), x1 = Mathf.FloorToInt(box.Max.x * inv);
                int y0 = Mathf.FloorToInt(box.Min.y * inv), y1 = Mathf.FloorToInt(box.Max.y * inv);
                int z0 = Mathf.FloorToInt(box.Min.z * inv), z1 = Mathf.FloorToInt(box.Max.z * inv);

                for (int x = x0; x <= x1; x++)
                for (int y = y0; y <= y1; y++)
                for (int z = z0; z <= z1; z++)
                {
                    long key = CellKey(x, y, z);
                    if (!cells.TryGetValue(key, out List<int> list))
                    {
                        list = listPool.Count > 0 ? listPool.Pop() : new List<int>();
                        cells[key] = list;
                    }
                    list.Add(i);
                }
            }

            int tests = 0;
            foreach (var list in cells.Values)
            {
                for (int m = 0; m < list.Count; m++)
                {
                    for (int k = m + 1; k < list.Count; k++)
                    {
                        int a = list[m], b = list[k];
                        if (a > b) { int tmp = a; a = b; b = tmp; }
                        long pairKey = ((long)a << 32) | (uint)b;
                        if (!seenPairs.Add(pairKey)) continue; // already tested via another cell
                        tests++;
                        if (boxes[a].Overlaps(boxes[b])) pairs.Add(new BodyPair(a, b));
                    }
                }
            }
            LastTestCount = tests;
        }

        static long CellKey(int x, int y, int z)
        {
            // Pack three 21-bit signed cell coordinates into one 64-bit key (no hash collisions
            // for worlds up to about +/- 1 million cells on each axis).
            const long mask = (1L << 21) - 1;
            return ((x & mask) << 42) | ((y & mask) << 21) | (z & mask);
        }
    }
}
