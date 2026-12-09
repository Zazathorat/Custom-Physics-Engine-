using UnityEngine;

namespace CustomPhysics
{
    /// <summary>
    /// Narrow phase: exact tests between two shapes that produce contact points.
    /// Every contact normal points from the contact's A body to its B body.
    /// </summary>
    public static class CollisionDetection
    {
        // Scratch buffers so box-box clipping allocates nothing.
        static readonly Vector3[] AxA = new Vector3[3];
        static readonly Vector3[] AxB = new Vector3[3];
        static readonly Vector3[] PolyA = new Vector3[16];
        static readonly Vector3[] PolyB = new Vector3[16];

        /// <summary>Tests a pair of bodies and appends any contacts. Returns the number added.</summary>
        public static int Collide(PhysicsBody a, PhysicsBody b, ContactList contacts)
        {
            // Put the pair in a fixed order (Sphere < Box < Plane) so each test is written once.
            if (a.Shape > b.Shape)
            {
                PhysicsBody tmp = a;
                a = b;
                b = tmp;
            }

            switch (a.Shape)
            {
                case ShapeType.Sphere:
                    switch (b.Shape)
                    {
                        case ShapeType.Sphere: return SphereSphere(a, b, contacts);
                        case ShapeType.Box: return SphereBox(a, b, contacts);
                        case ShapeType.Plane: return SpherePlane(a, b, contacts);
                    }
                    break;
                case ShapeType.Box:
                    switch (b.Shape)
                    {
                        case ShapeType.Box: return BoxBox(a, b, contacts);
                        case ShapeType.Plane: return BoxPlane(a, b, contacts);
                    }
                    break;
            }
            return 0; // plane vs plane: both static, nothing to do
        }

        // ------------------------------------------------------------------
        // Sphere vs sphere: overlap when distance between centres < rA + rB.
        // ------------------------------------------------------------------
        public static int SphereSphere(PhysicsBody a, PhysicsBody b, ContactList contacts)
        {
            Vector3 d = b.Position - a.Position;
            float radiusSum = a.Radius + b.Radius;
            float distSq = d.sqrMagnitude;
            if (distSq >= radiusSum * radiusSum) return 0;

            float dist = Mathf.Sqrt(distSq);
            Vector3 normal = dist > 1e-6f ? d / dist : Vector3.up;
            float penetration = radiusSum - dist;
            Vector3 point = a.Position + normal * (a.Radius - 0.5f * penetration);
            contacts.Add(a, b, point, normal, penetration);
            return 1;
        }

        // ------------------------------------------------------------------
        // Sphere vs plane: signed distance of the centre to the plane minus r.
        // ------------------------------------------------------------------
        public static int SpherePlane(PhysicsBody sphere, PhysicsBody plane, ContactList contacts)
        {
            Vector3 n = plane.PlaneNormal;
            float distance = Vector3.Dot(sphere.Position - plane.Position, n) - sphere.Radius;
            if (distance >= 0f) return 0;

            Vector3 point = sphere.Position - n * (sphere.Radius + 0.5f * distance);
            // Normal from sphere (A) to plane (B) points into the plane.
            contacts.Add(sphere, plane, point, -n, -distance);
            return 1;
        }

        // ------------------------------------------------------------------
        // Sphere vs box: find the closest point on the box by clamping the
        // sphere centre (in box space) to the box's half extents.
        // ------------------------------------------------------------------
        public static int SphereBox(PhysicsBody sphere, PhysicsBody box, ContactList contacts)
        {
            Quaternion inv = Quaternion.Inverse(box.Rotation);
            Vector3 local = inv * (sphere.Position - box.Position);
            Vector3 h = box.HalfExtents;
            Vector3 closest = new Vector3(
                Mathf.Clamp(local.x, -h.x, h.x),
                Mathf.Clamp(local.y, -h.y, h.y),
                Mathf.Clamp(local.z, -h.z, h.z));

            Vector3 delta = closest - local;
            float distSq = delta.sqrMagnitude;

            if (distSq > 1e-10f)
            {
                // Centre is outside the box.
                if (distSq >= sphere.Radius * sphere.Radius) return 0;
                float dist = Mathf.Sqrt(distSq);
                Vector3 normal = box.Rotation * (delta / dist); // sphere -> box
                Vector3 point = box.Position + box.Rotation * closest;
                contacts.Add(sphere, box, point, normal, sphere.Radius - dist);
                return 1;
            }

            // Centre is inside the box: push out through the nearest face.
            int axis = 0;
            float minFaceDist = h.x - Mathf.Abs(local.x);
            for (int i = 1; i < 3; i++)
            {
                float faceDist = h[i] - Mathf.Abs(local[i]);
                if (faceDist < minFaceDist)
                {
                    minFaceDist = faceDist;
                    axis = i;
                }
            }
            Vector3 localNormal = Vector3.zero;
            localNormal[axis] = local[axis] >= 0f ? -1f : 1f; // from sphere towards box interior
            contacts.Add(sphere, box, sphere.Position, box.Rotation * localNormal, sphere.Radius + minFaceDist);
            return 1;
        }

        // ------------------------------------------------------------------
        // Box vs plane: every corner below the plane is a contact point.
        // ------------------------------------------------------------------
        public static int BoxPlane(PhysicsBody box, PhysicsBody plane, ContactList contacts)
        {
            Vector3 n = plane.PlaneNormal;
            Vector3 h = box.HalfExtents;
            Vector3 ax = box.Axis(0) * h.x, ay = box.Axis(1) * h.y, az = box.Axis(2) * h.z;
            int added = 0;

            for (int i = 0; i < 8; i++)
            {
                Vector3 corner = box.Position
                                 + ((i & 1) == 0 ? ax : -ax)
                                 + ((i & 2) == 0 ? ay : -ay)
                                 + ((i & 4) == 0 ? az : -az);
                float distance = Vector3.Dot(corner - plane.Position, n);
                if (distance < 0f)
                {
                    contacts.Add(box, plane, corner - n * (0.5f * distance), -n, -distance);
                    added++;
                }
            }
            return added;
        }

        // ------------------------------------------------------------------
        // Box vs box: Separating Axis Theorem over 15 axes
        // (3 face normals of A, 3 of B, 9 edge-edge cross products).
        // If any axis separates the boxes, there is no collision. Otherwise the
        // axis with the smallest overlap gives the contact normal.
        // ------------------------------------------------------------------
        public static int BoxBox(PhysicsBody a, PhysicsBody b, ContactList contacts)
        {
            for (int i = 0; i < 3; i++)
            {
                AxA[i] = a.Axis(i);
                AxB[i] = b.Axis(i);
            }
            Vector3 t = b.Position - a.Position;

            float bestFaceOverlap = float.MaxValue;
            int bestFaceAxis = -1;
            Vector3 bestFaceNormal = Vector3.zero;

            // Face axes of A (0..2) and B (3..5).
            for (int i = 0; i < 6; i++)
            {
                Vector3 axis = i < 3 ? AxA[i] : AxB[i - 3];
                if (!OverlapOnAxis(a, b, axis, t, out float overlap)) return 0;
                if (overlap < bestFaceOverlap - 1e-4f)
                {
                    bestFaceOverlap = overlap;
                    bestFaceAxis = i;
                    bestFaceNormal = axis;
                }
            }

            // Edge-edge axes (6..14).
            float bestEdgeOverlap = float.MaxValue;
            int bestEdgeAxis = -1;
            Vector3 bestEdgeNormal = Vector3.zero;
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    Vector3 axis = Vector3.Cross(AxA[i], AxB[j]);
                    float len = axis.magnitude;
                    if (len < 1e-4f) continue; // parallel edges: already covered by face axes
                    axis /= len;
                    if (!OverlapOnAxis(a, b, axis, t, out float overlap)) return 0;
                    if (overlap < bestEdgeOverlap)
                    {
                        bestEdgeOverlap = overlap;
                        bestEdgeAxis = 6 + i * 3 + j;
                        bestEdgeNormal = axis;
                    }
                }
            }

            // Prefer face contacts: they are more stable. Use an edge only if clearly better.
            bool useEdge = bestEdgeAxis >= 0 && bestEdgeOverlap < bestFaceOverlap * 0.95f - 0.001f;

            Vector3 n = useEdge ? bestEdgeNormal : bestFaceNormal;
            if (Vector3.Dot(n, t) < 0f) n = -n; // make the normal point from A to B

            if (useEdge)
            {
                int i = (bestEdgeAxis - 6) / 3;
                int j = (bestEdgeAxis - 6) % 3;
                return EdgeEdgeContact(a, b, i, j, n, bestEdgeOverlap, contacts);
            }

            if (bestFaceAxis < 3)
                return FaceContact(a, b, a, AxA, bestFaceAxis, n, b, AxB, n, contacts);
            return FaceContact(a, b, b, AxB, bestFaceAxis - 3, -n, a, AxA, n, contacts);
        }

        /// <summary>
        /// Projects both boxes onto an axis. Each box covers [centre - r, centre + r]
        /// where r = sum of |h_i * (axis_i . L)|. Overlap = rA + rB - |t . L|.
        /// </summary>
        static bool OverlapOnAxis(PhysicsBody a, PhysicsBody b, Vector3 axis, Vector3 t, out float overlap)
        {
            float ra = a.HalfExtents.x * Mathf.Abs(Vector3.Dot(AxA[0], axis))
                     + a.HalfExtents.y * Mathf.Abs(Vector3.Dot(AxA[1], axis))
                     + a.HalfExtents.z * Mathf.Abs(Vector3.Dot(AxA[2], axis));
            float rb = b.HalfExtents.x * Mathf.Abs(Vector3.Dot(AxB[0], axis))
                     + b.HalfExtents.y * Mathf.Abs(Vector3.Dot(AxB[1], axis))
                     + b.HalfExtents.z * Mathf.Abs(Vector3.Dot(AxB[2], axis));
            overlap = ra + rb - Mathf.Abs(Vector3.Dot(t, axis));
            return overlap > 0f;
        }

        /// <summary>
        /// Face contact by clipping: take the incident box's face that points most against the
        /// reference face, clip it to the reference face's four side planes (Sutherland-Hodgman),
        /// and keep the points that are below the reference face.
        /// </summary>
        static int FaceContact(PhysicsBody a, PhysicsBody b,
                               PhysicsBody refBody, Vector3[] refAxes, int refAxis, Vector3 refNormal,
                               PhysicsBody incBody, Vector3[] incAxes, Vector3 normalAtoB,
                               ContactList contacts)
        {
            Vector3 hRef = refBody.HalfExtents;
            Vector3 hInc = incBody.HalfExtents;
            Vector3 refFaceCentre = refBody.Position + refNormal * hRef[refAxis];

            // Incident face: most anti-parallel to the reference normal.
            int incAxis = 0;
            float maxDot = -1f;
            for (int k = 0; k < 3; k++)
            {
                float d = Mathf.Abs(Vector3.Dot(incAxes[k], refNormal));
                if (d > maxDot)
                {
                    maxDot = d;
                    incAxis = k;
                }
            }
            Vector3 incFaceNormal = Vector3.Dot(incAxes[incAxis], refNormal) > 0f ? -incAxes[incAxis] : incAxes[incAxis];
            Vector3 incCentre = incBody.Position + incFaceNormal * hInc[incAxis];
            int u = (incAxis + 1) % 3, v = (incAxis + 2) % 3;
            Vector3 eu = incAxes[u] * hInc[u];
            Vector3 ev = incAxes[v] * hInc[v];
            PolyA[0] = incCentre + eu + ev;
            PolyA[1] = incCentre - eu + ev;
            PolyA[2] = incCentre - eu - ev;
            PolyA[3] = incCentre + eu - ev;
            int count = 4;

            // Clip against the 4 side planes of the reference face.
            int s1 = (refAxis + 1) % 3, s2 = (refAxis + 2) % 3;
            Vector3 side1 = refAxes[s1], side2 = refAxes[s2];
            float c1 = Vector3.Dot(refBody.Position, side1);
            float c2 = Vector3.Dot(refBody.Position, side2);

            count = ClipPolygon(PolyA, count, PolyB, side1, c1 + hRef[s1]);
            if (count == 0) return 0;
            count = ClipPolygon(PolyB, count, PolyA, -side1, -c1 + hRef[s1]);
            if (count == 0) return 0;
            count = ClipPolygon(PolyA, count, PolyB, side2, c2 + hRef[s2]);
            if (count == 0) return 0;
            count = ClipPolygon(PolyB, count, PolyA, -side2, -c2 + hRef[s2]);

            int added = 0;
            for (int k = 0; k < count; k++)
            {
                float separation = Vector3.Dot(PolyA[k] - refFaceCentre, refNormal);
                if (separation <= 0f)
                {
                    // Midpoint between the incident point and the reference face.
                    Vector3 point = PolyA[k] - refNormal * (0.5f * separation);
                    contacts.Add(a, b, point, normalAtoB, -separation);
                    added++;
                }
            }
            return added;
        }

        /// <summary>Keeps the part of a convex polygon where dot(n, p) <= d.</summary>
        static int ClipPolygon(Vector3[] input, int inCount, Vector3[] output, Vector3 n, float d)
        {
            int outCount = 0;
            for (int i = 0; i < inCount; i++)
            {
                Vector3 p = input[i];
                Vector3 q = input[(i + 1) % inCount];
                float dp = Vector3.Dot(n, p) - d;
                float dq = Vector3.Dot(n, q) - d;

                if (dp <= 0f && outCount < output.Length) output[outCount++] = p;
                if ((dp < 0f && dq > 0f) || (dp > 0f && dq < 0f))
                {
                    float tParam = dp / (dp - dq);
                    if (outCount < output.Length) output[outCount++] = p + (q - p) * tParam;
                }
            }
            return outCount;
        }

        /// <summary>
        /// Edge-edge contact: find the edge of each box closest to the other box, then the
        /// closest points between the two edge lines. The contact is their midpoint.
        /// </summary>
        static int EdgeEdgeContact(PhysicsBody a, PhysicsBody b, int i, int j, Vector3 n, float overlap, ContactList contacts)
        {
            Vector3 pA = a.Position;
            Vector3 pB = b.Position;
            for (int k = 0; k < 3; k++)
            {
                if (k != i) pA += AxA[k] * a.HalfExtents[k] * Sign(Vector3.Dot(AxA[k], n));
                if (k != j) pB += AxB[k] * b.HalfExtents[k] * Sign(Vector3.Dot(AxB[k], -n));
            }

            Vector3 d1 = AxA[i];
            Vector3 d2 = AxB[j];
            Vector3 r = pA - pB;
            float bDot = Vector3.Dot(d1, d2);
            float c = Vector3.Dot(d1, r);
            float f = Vector3.Dot(d2, r);
            float denom = 1f - bDot * bDot;

            float s = denom > 1e-6f ? (bDot * f - c) / denom : 0f;
            s = Mathf.Clamp(s, -a.HalfExtents[i], a.HalfExtents[i]);
            float tParam = Mathf.Clamp(f + s * bDot, -b.HalfExtents[j], b.HalfExtents[j]);

            Vector3 onA = pA + d1 * s;
            Vector3 onB = pB + d2 * tParam;
            contacts.Add(a, b, 0.5f * (onA + onB), n, overlap);
            return 1;
        }

        static float Sign(float x) => x >= 0f ? 1f : -1f;
    }
}
