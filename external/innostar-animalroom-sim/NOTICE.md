# Third-party resources

The robot arms use the vendored MuJoCo Menagerie ALOHA asset snapshot.
Upstream: https://github.com/google-deepmind/mujoco_menagerie/tree/main/aloha
Its BSD-3-Clause license is preserved at `robot/vendor/aloha/LICENSE`.
Source-file SHA-256 values and upstream URDF ancestry are recorded in `robot/provenance.json`.

The surrounding robot, gimbal, facilities, semantic data and controllers are project-specific proxy/design assets. They are not manufacturer-certified mechanical designs or replicas. Original CAD and dogroom reference images are distributed only in the private source-inputs Release archive.

Python packages and Blender are separately installed dependencies with their respective licenses; their binaries, local Python environments, credentials and caches are not redistributed in this repository. No open-source license is being assigned to first-party project work by this packaging operation.
