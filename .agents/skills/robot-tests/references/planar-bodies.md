# Issue #4 test classification

The ten regression tests in `src/test/desktop/important/PlanarBodyTest.cpp` protect:

| Test | Lasting contract |
| --- | --- |
| AllFootprintsUseRequestedDimensionsAndRetainConfiguration | Circle, capsule and box dimensions; copied height, mass and material configuration |
| RequestedMassControlsCollisionResponse | Unequal masses transfer momentum correctly |
| FieldRelativeStateIncludesRotationAndAngularVelocity | Field-relative position, rotation and velocity integration |
| CollisionLayersTransferMotionBetweenAllMovingPairs | Robot/robot, robot/piece, piece/robot and piece/piece collisions |
| RobotsAndEveryPieceShapeCollideWithStaticObstacles | Every shape on both moving layers stops at static obstacles; static bodies remain immovable |
| EveryMovingLayerStaysInsideAllFourBoundaryWalls | Both moving layers remain inside all edges, including a corner |
| RestitutionBouncesAndFrictionSlowsSlidingContacts | Material properties affect bounce and sliding |
| BoundsCheckWholeRotatedFootprintAndPermitTouchingEdge | Whole-shape spawn validation, rotations, touching edges and bounds configuration order |
| InvalidConfigurationFailsBeforeChangingWorld | Bad dimensions, mass, height, material, layer, pose, bounds and velocity fail without creating bodies or changing velocity |
| HandlesNeverAliasAfterRemovalResetShutdownOrNewArena | Empty and stale handles fail; removal, reset, shutdown and a new arena cannot alias old identities |

`src/test/desktop/incidental/PlanarBodyImplementationTest.cpp` retains one combined diagnostic, `FootprintsMapToBox2DShapesAndCoefficients`, split from the original first test. It checks exact Box2D primitive kinds, stored engine mass, positive inertia and raw friction/restitution values. Different engine representations could satisfy the same public contracts, so these checks require opt-in. Mass transfer and material response remain important.

Borderline decisions:

- Ray casting uses `ArenaAccess`, but checks physical footprint dimensions rather than an exact engine shape kind. Keep it important: a type getter alone would miss incorrect geometry.
- The invalid-input test reads the engine body count to prove failed creation leaves no bodies behind. Keep this safety observation important.
- Keep both moving-pair and static-obstacle matrices: their layer/shape combinations protect distinct collision routes. Boundary, spawn-validation and lifetime checks also cover distinct failures and should not be merged merely because they share setup.
- Combine the engine mapping assertions across shapes in one incidental diagnostic rather than adding separate tests for each coefficient. Existing Box2D smoke tests, SimArena tests, the main entrypoint and shared fixtures predate issue #4 and stay untouched.
