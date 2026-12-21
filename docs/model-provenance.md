# Third-party model provenance

The following assets are redistributed for offline simulation under their original licenses. Both source revisions are pinned. Visual geometry alone was removed from the source descriptions. Joint frames and inertials are retained.

## ROBOTIS OP3

- Source: [MuJoCo Menagerie OP3 model](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/robotis_op3).
- Revision: `c78175e250ba36b0c131b8886bdce64eb77bb22a`.
- Files: `op3.xml` and the simplified convex collision meshes.
- License: [Apache 2.0](../src/humanoid_pc/assets/open_models/op3/LICENSE).
- Modifications: removed visual mesh declarations and visual geoms. Retained all collision meshes, foot boxes, explicit inertial values, joints and source actuator declarations. The runtime installs its own torque actuator fixture.

## Berkeley Humanoid Lite

- Source: [Berkeley Humanoids lite_description](https://github.com/berkeley-humanoids/lite_description/tree/adfa06d0a9eedae8fef732f78dcd4a36b15d8f21/lite_description/robots/lite/urdf).
- Revision: `adfa06d0a9eedae8fef732f78dcd4a36b15d8f21`.
- File: `lite.urdf`.
- License: [MIT](../src/humanoid_pc/assets/open_models/lite/LICENSE).
- Modifications: removed visual elements referencing display meshes. Preserved the link tree, inertials, primitive collisions, joint axes, limits and URDF effort values.

The V1.0 comparison uses these simulation descriptions. See the upstream projects for official hardware, assembly instructions and control policies.
