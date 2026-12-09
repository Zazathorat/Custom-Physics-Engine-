# Custom 3D Physics Engine (Unity · C#)

A rigid-body physics engine written from scratch in C#. Unity only draws the objects and reads the keyboard:
no `Rigidbody`, no `Collider`, no `Physics.*` calls. Two catapults fire balls at a brick wall and a crate pyramid,
and every bounce, slide and topple is computed by this code.

![Ball hitting the brick wall](docs/images/wall-hit.jpg)

| Catapult shot vs. predicted parabola | 500-ball benchmark |
| --- | --- |
| ![Catapult ball following the predicted parabola](docs/images/catapult-parabola.jpg) | ![500 balls dropped into the scene](docs/images/benchmark-500-balls.jpg) |

📄 [Project presentation (PDF)](docs/Physics_Engine_Presentation.pdf)

## Results (Unity 6.6, HP Victus laptop)

| What | Result |
| --- | --- |
| Demo scene, ~70 bodies | ~120 FPS, 0.23 ms per physics step, every body asleep once settled |
| Projectile at 20 m/s, 45° | Lands at 40.66 m vs. 40.77 m from the formula (0.3% off) |
| 569 bodies, spatial hash | ~2,500 broad-phase checks per step |
| 569 bodies, naive O(n²) | ~161,000 broad-phase checks per step |
| Edit-mode tests | 15 / 15 passing |

## Quick start

1. Create a Unity 6 project (3D, URP) or open an existing one.
2. Copy `Assets/CustomPhysics` into your project's `Assets` folder.
3. Click **Tools → Custom Physics → Open Demo Scene and Play**.

| Key | Action |
| --- | --- |
| Space | Fire the selected catapult |
| Tab | Switch catapult |
| ↑ / ↓ | Launch angle |
| ← / → | Launch speed |
| P / N | Pause / single step |
| G | Toggle spatial hash vs. naive broad phase |
| B | Drop 500 balls (benchmark) |
| V | Show contact points |
| R | Reset scene |
| 1 / 2 / 3 | Camera views |
| H | Hide / show help |

The yellow line is the parabola predicted by the projectile formula; the ball is simulated by the engine,
so the line doubles as a live accuracy check. Works with both the old Input Manager and the new Input System.

## Features

- **Shapes:** spheres, oriented boxes, infinite planes
- **Integration:** semi-implicit Euler at a fixed 120 Hz timestep with an accumulator (frame-rate independent)
- **Rotation:** inertia tensors, torque, angular velocity, quaternion orientation
- **Narrow phase:** sphere–sphere, sphere–box, sphere–plane, box–plane, and box–box using the
  Separating Axis Theorem (15 axes) with Sutherland–Hodgman face clipping for up to 8 contact points
- **Solver:** sequential impulses with accumulated-impulse clamping, Coulomb friction (two tangents),
  restitution with a threshold, Baumgarte stabilisation with slop
- **Broad phase:** uniform-grid spatial hash, switchable against naive O(n²) at runtime
- **Sleeping:** resting bodies stop simulating until something moving hits them
- **Debug overlay:** FPS, step time, bodies, contacts, broad-phase tests, kinetic energy
- **Zero garbage per step:** contacts and grid cells are pooled

## How one step works

1. **Forces → velocities:** `v += (F/m + g)·dt`, `ω += I⁻¹·τ·dt`, then drag
2. **Broad phase:** AABBs go into a spatial hash; only bodies sharing a cell are paired
3. **Narrow phase:** exact tests produce contacts (point, normal from A to B, depth)
4. **Solve:** 12 passes of sequential impulses: `j = (bias − vₙ) / K`,
   total normal impulse clamped ≥ 0, friction clamped to `μ · jₙ`
5. **Velocities → positions:** `x += v·dt`, `q += ½·dt·(0, ω)·q`, normalise
6. **Sleep:** bodies below 0.08 m/s for 0.5 s are frozen

## Project layout

```
Assets/CustomPhysics/
  Runtime/
    Core/PhysicsBody.cs              body state, mass, inertia, AABB
    Collision/BroadPhase.cs          naive + spatial hash
    Collision/CollisionDetection.cs  narrow-phase tests, SAT, clipping
    Collision/Contact.cs, ContactList.cs
    Dynamics/ContactSolver.cs        sequential impulse solver
    Dynamics/PhysicsWorld.cs         the step loop and settings
    Unity/                           world runner, body component, input helper
    Demo/                            sandbox scene, catapult, debug overlay
  Editor/PhysicsDemoMenu.cs          Tools → Custom Physics menu
  Tests/Editor/PhysicsTests.cs       15 edit-mode tests
tools/python-reference/              line-for-line Python port used to cross-check the maths
docs/                                presentation and screenshots
```

The engine core (`Core`, `Collision`, `Dynamics`) is plain C# with no MonoBehaviours, so it is unit-tested
without a scene.

## Tests

**Window → General → Test Runner → EditMode → Run All.**

| Area | What is checked |
| --- | --- |
| Motion | Free fall matches ½gt²; projectile range matches v² sin 2θ / g |
| Collision | Sphere/sphere, sphere/plane, sphere/box depths; rotated boxes correctly separated; box stack and box on ground give 4 contact points |
| Response | Equal balls swap velocity with momentum kept; ball settles without sinking; 4-box stack stays up; bouncing never adds energy |
| Broad phase | Spatial hash returns exactly the same pairs as naive; benchmark logs ms per step |

## What's next

- Warm starting (reuse last step's impulses) for steadier tall stacks
- Continuous collision detection so very fast balls can't tunnel through thin walls
- Capsules and convex meshes
- Multithreading with the Jobs system and Burst (the 500-ball benchmark is CPU-bound on one core)

## License

MIT, see [LICENSE](LICENSE).
