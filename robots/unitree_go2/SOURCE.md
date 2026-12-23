# Go2 source and classroom integration

Unitree Go2 from MuJoCo Menagerie: https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/unitree_go2
License: BSD-3-Clause (see LICENSE). The XML and referenced meshes above are unchanged.

The generated mujoco-sampler/go2_hammer.xml adds a floor, camera, dynamic hammer, and initial home pose.
Hammer: Google Scanned Objects Cole_Hardware_Hammer_Black, converted by Kevin Zakka; meshes and texture CC BY 4.0, MJCF MIT. https://github.com/kevinzakka/mujoco_scanned_objects/tree/6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c/models/Cole_Hardware_Hammer_Black
Reuses the bundled hammer and its collision meshes. See mujoco-sampler/README.md and GSO-MJCF-LICENSE.txt.
The Python viewer uses mouse-driven physical hammer grabbing and a chosen impact-force threshold to release the original 13 Go2 body links as separate rigid bodies with inherited geometry, inertia, pose, velocity, and an illustrative scattering impulse.
