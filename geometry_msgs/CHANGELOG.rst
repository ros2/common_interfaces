^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package geometry_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.12.0 (2026-12-23)
-------------------

5.11.0 (2026-12-11)
-------------------
* Remove ADD_LINTER_TESTS from generated-code lint on interface packages (`#351 <https://github.com/ros2/common_interfaces/issues/351>`_)
  rosidl_generate_interfaces(... ADD_LINTER_TESTS) makes the generator
  lint its own generated C/C++/Python message bindings (cpplint,
  cppcheck, uncrustify, mypy) as part of every colcon test run of this
  package. That check belongs to the generator test suite
  (ros2/rosidl rosidl_generator_tests), which exists to catch style
  regressions in the generator itself - it is not actionable from an
  interface package, since any failure here is a rosidl bug, not
  something this package can fix.
  On CI dashboards this shows up as a large, mostly-fixed chunk of test
  wall-clock time spent relinting generated code on every build,
  disproportionately so on Windows where each lint invocation is a
  separate subprocess spawn. See
  https://github.com/mjcarroll/ros-project-management/issues/19 for the
  measurements.
* Contributors: Michael Carroll

5.10.3 (2026-10-22)
-------------------

5.10.2 (2026-09-04)
-------------------

5.10.1 (2026-07-14)
-------------------
* use C++ 20 in default. (`#339 <https://github.com/ros2/common_interfaces/issues/339>`_)
* Add `geometry_msgs/msg/VelocityWithCovarianceStamped` (`#323 <https://github.com/ros2/common_interfaces/issues/323>`_)
* Contributors: Ethan J. Musser, Tomoya Fujita

5.10.0 (2026-05-06)
-------------------

5.9.2 (2026-04-14)
------------------

* Clarify ``Inertia.msg`` expresses inertia about the center of mass (`#313 <https://github.com/ros2/common_interfaces/issues/313>`_)

* Contributors: Andrew Symington

5.9.1 (2025-10-17)
------------------

5.9.0 (2025-10-02)
------------------

5.8.3 (2025-10-01)
------------------

5.8.2 (2025-07-29)
------------------

5.8.1 (2025-07-01)
------------------
* Fix CMAKE deprecation (`#288 <https://github.com/ros2/common_interfaces/issues/288>`_)
* Contributors: mosfet80

5.8.0 (2025-06-24)
------------------
* Removed deprecated geometry_msgs/Pose2d (`#283 <https://github.com/ros2/common_interfaces/issues/283>`_)
* Contributors: Alejandro Hernández Cordero

5.7.0 (2025-05-19)
------------------

5.6.0 (2025-04-25)
------------------

5.5.0 (2025-03-20)
------------------
* Complete Removal of PoseStampedArray (`#270 <https://github.com/ros2/common_interfaces/issues/270>`_)
* Move geometry_msgs/PoseStampedArray to nav_msgs/Goals (`#269 <https://github.com/ros2/common_interfaces/issues/269>`_)
* Add PoseStampedArray (`#262 <https://github.com/ros2/common_interfaces/issues/262>`_)
* Contributors: Tony Najjar, Tully Foote

5.4.2 (2024-11-20)
------------------

5.4.1 (2024-06-17)
------------------

5.4.0 (2024-04-26)
------------------
* Update quality declaration documents (`#245 <https://github.com/ros2/common_interfaces/issues/245>`_)
* Remove references to index.ros.org. (`#244 <https://github.com/ros2/common_interfaces/issues/244>`_)
* Contributors: Chris Lalancette, Christophe Bedard

5.3.4 (2024-04-16)
------------------

5.3.3 (2024-04-10)
------------------

5.3.2 (2024-04-10)
------------------
* Create new messages with all fields needed to define a velocity and transform it  (`#240 <https://github.com/ros2/common_interfaces/issues/240>`_)
  Co-authored-by: Dr. Denis <denis@stoglrobotics.de>
  Co-authored-by: Addisu Z. Taddese <addisuzt@intrinsic.ai>
  Co-authored-by: Tully Foote <tullyfoote@intrinsic.ai>
* Clarify the license. (`#241 <https://github.com/ros2/common_interfaces/issues/241>`_)
  In particular, every package in this repository is Apache 2.0
  licensed except for sensor_msgs_py.  So move the CONTRIBUTING.md
  and LICENSE files down into the individual packages, and
  make sure that sensor_msgs_py has the correct CONTRIBUTING.md
  file (it already had the correct LICENSE file).
* Contributors: Alejandro Hernández Cordero, Chris Lalancette

5.3.1 (2024-03-28)
------------------

5.3.0 (2024-01-24)
------------------
* adding IDs to geometry_msgs/Polygon, PolygonStamped (`#232 <https://github.com/ros2/common_interfaces/issues/232>`_)
* Contributors: Steve Macenski

5.2.2 (2023-12-26)
------------------

5.2.1 (2023-11-06)
------------------

5.2.0 (2023-06-07)
------------------

5.1.0 (2023-04-27)
------------------

5.0.0 (2023-04-11)
------------------

4.7.0 (2023-02-13)
------------------
* Update common_interfaces to C++17. (`#215 <https://github.com/ros2/common_interfaces/issues/215>`_)
* [rolling] Update maintainers - 2022-11-07 (`#210 <https://github.com/ros2/common_interfaces/issues/210>`_)
* Contributors: Audrow Nash, Chris Lalancette

4.6.1 (2022-11-02)
------------------

4.6.0 (2022-09-13)
------------------

4.5.0 (2022-05-19)
------------------

4.4.0 (2022-04-29)
------------------

4.3.0 (2022-04-29)
------------------

4.2.1 (2022-03-31)
------------------

4.2.0 (2022-03-30)
------------------

4.1.1 (2022-03-26)
------------------

4.1.0 (2022-03-01)
------------------
* Interface packages should fully <depend> on the interface packages that they depend on (`#173 <https://github.com/ros2/common_interfaces/issues/173>`_)
* Contributors: Grey

4.0.0 (2021-12-14)
------------------
* Update maintainers to Geoffrey Biggs and Tully Foote (`#163 <https://github.com/ros2/common_interfaces/issues/163>`_)
* Contributors: Audrow Nash

3.0.0 (2021-08-24)
------------------

2.3.0 (2021-08-11)
------------------

2.2.3 (2021-04-27)
------------------

2.2.2 (2021-04-06)
------------------
* Change index.ros.org -> docs.ros.org. (`#149 <https://github.com/ros2/common_interfaces/issues/149>`_)
* updating quality declaration links (re: `ros2/docs.ros2.org#52 <https://github.com/ros2/docs.ros2.org/issues/52>`_) (`#145 <https://github.com/ros2/common_interfaces/issues/145>`_)
* Contributors: Chris Lalancette, shonigmann

2.2.1 (2021-01-25)
------------------

2.2.0 (2020-12-10)
------------------
* Update QDs to QL 1 (`#135 <https://github.com/ros2/common_interfaces/issues/135>`_)
* Update package maintainers. (`#132 <https://github.com/ros2/common_interfaces/issues/132>`_)
* Updated Quality Level to 2 (`#131 <https://github.com/ros2/common_interfaces/issues/131>`_)
* Contributors: Alejandro Hernández Cordero, Michel Hidalgo, Stephen Brawner

2.1.0 (2020-07-21)
------------------

2.0.2 (2020-07-21)
------------------
* Update Quality levels to level 3 (`#124 <https://github.com/ros2/common_interfaces/issues/124>`_)
* Finish up API documentation (`#123 <https://github.com/ros2/common_interfaces/issues/123>`_)
* Add Security Vulnerability Policy pointing to REP-2006. (`#120 <https://github.com/ros2/common_interfaces/issues/120>`_)
* Contributors: Chris Lalancette, brawner

2.0.1 (2020-05-26)
------------------
* QD Update Version Stability to stable version (`#121 <https://github.com/ros2/common_interfaces/issues/121>`_)
* Contributors: Alejandro Hernández Cordero

1.0.0 (2020-05-20)
------------------
* Clarify vector semantics (`#115 <https://github.com/ros2/common_interfaces/issues/115>`_)
* Improve documentation for TransformStamped.msg (`#113 <https://github.com/ros2/common_interfaces/issues/113>`_)
* Add current-level quality declarations (`#109 <https://github.com/ros2/common_interfaces/issues/109>`_)
* Contributors: Tully Foote, brawner
