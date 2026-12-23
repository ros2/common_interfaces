^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package sensor_msgs_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.12.0 (2026-12-23)
-------------------
* Support INT64, UINT64 and BOOL in sensor_msgs_py point clouds (`#366 <https://github.com/ros2/common_interfaces/issues/366>`_)
  Generated-by: OpenAI Codex (GPT-6)
* Read field_names and fields only once in point_cloud2 (`#364 <https://github.com/ros2/common_interfaces/issues/364>`_)
  read_points, read_points_list and read_points_numpy read field_names
  twice (a name or datatype check, or the namedtuple, then the selection),
  so a generator or map gave zero points without an error. create_cloud
  read fields twice (the dtype, then the message), so a generator gave a
  cloud with no fields for list or structured points, or a TypeError for an
  unstructured array. Turn both into lists first, and type field_names as
  the Iterable the docstrings describe.
  read_points_list now reads the points before it builds the namedtuple,
  so a name the cloud does not have is still reported by read_points.
* Contributors: Armaandeep Singh, Rahul Seervi

5.11.0 (2026-12-11)
-------------------
* Keep read_points from byte-swapping the cloud's data in place (`#354 <https://github.com/ros2/common_interfaces/issues/354>`_)
  When a cloud's byte order differed from the machine's, read_points()
  swapped the array with byteswap(inplace=True). The array shares its
  memory with cloud.data, so each call flipped the message's bytes: the
  first read returned the right points, the next one returned garbage,
  and reading a subset of fields corrupted only those fields.
  Swap a copy instead, and add a test that reads a foreign byte order
  cloud several times and checks the message data is unchanged.
* Contributors: Rahul Seervi

5.10.3 (2026-10-22)
-------------------

5.10.2 (2026-09-04)
-------------------

5.10.1 (2026-07-14)
-------------------

5.10.0 (2026-05-06)
-------------------

5.9.1 (2025-10-17)
------------------
* Use structured NumPy points.dtype.itemsize as default point_step in create_cloud (`#295 <https://github.com/ros2/common_interfaces/issues/295>`_)
* Contributors: xndcn

5.9.0 (2025-10-02)
------------------

5.8.3 (2025-10-01)
------------------

5.8.2 (2025-07-29)
------------------
* fix setuptools deprecation (`#293 <https://github.com/ros2/common_interfaces/issues/293>`_)
* Contributors: mosfet80

5.8.1 (2025-07-01)
------------------

5.8.0 (2025-06-24)
------------------

5.7.0 (2025-05-19)
------------------

5.6.0 (2025-04-25)
------------------

5.5.0 (2025-03-20)
------------------

5.4.2 (2024-11-20)
------------------
* Add ament_xmllint to sensor_msgs_py. (`#259 <https://github.com/ros2/common_interfaces/issues/259>`_)
* Contributors: Chris Lalancette

5.4.1 (2024-06-17)
------------------
* Fix formatting in sensor_msgs_py (`#248 <https://github.com/ros2/common_interfaces/issues/248>`_)
* Contributors: Christophe Bedard

5.4.0 (2024-04-26)
------------------

5.3.4 (2024-04-16)
------------------

5.3.3 (2024-04-10)
------------------

5.3.2 (2024-04-10)
------------------
* Clarify the license. (`#241 <https://github.com/ros2/common_interfaces/issues/241>`_)
  In particular, every package in this repository is Apache 2.0
  licensed except for sensor_msgs_py.  So move the CONTRIBUTING.md
  and LICENSE files down into the individual packages, and
  make sure that sensor_msgs_py has the correct CONTRIBUTING.md
  file (it already had the correct LICENSE file).
* Contributors: Chris Lalancette

5.3.1 (2024-03-28)
------------------

5.3.0 (2024-01-24)
------------------

5.2.2 (2023-12-26)
------------------

5.2.1 (2023-11-06)
------------------

5.2.0 (2023-06-07)
------------------
* Allow pointcloud create_cloud function to set specific point_step (`#223 <https://github.com/ros2/common_interfaces/issues/223>`_)
* Fix read_points_numpy field_names parameter
* Contributors: George Broughton

5.1.0 (2023-04-27)
------------------

5.0.0 (2023-04-11)
------------------
* Add missing dep for sensor_msgs_py (`#217 <https://github.com/ros2/common_interfaces/issues/217>`_)
* Contributors: Yadu

4.7.0 (2023-02-13)
------------------
* [rolling] Update maintainers - 2022-11-07 (`#210 <https://github.com/ros2/common_interfaces/issues/210>`_)
* Contributors: Audrow Nash

4.6.1 (2022-11-02)
------------------

4.6.0 (2022-09-13)
------------------
* Add support for non standard point step sizes (`#199 <https://github.com/ros2/common_interfaces/issues/199>`_)
* Remove reference to old implementation (`#198 <https://github.com/ros2/common_interfaces/issues/198>`_)
* Contributors: Florian Vahl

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
* Add in a compatibility layer for older versions of numpy. (`#185 <https://github.com/ros2/common_interfaces/issues/185>`_)
* Port pointcloud creation to numpy. (`#175 <https://github.com/ros2/common_interfaces/issues/175>`_)
* Contributors: Chris Lalancette, Florian Vahl

4.1.1 (2022-03-26)
------------------

4.1.0 (2022-03-01)
------------------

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
* Use underscores instead of dashes in setup.cfg (`#150 <https://github.com/ros2/common_interfaces/issues/150>`_)
* Contributors: Ivan Santiago Paunovic

2.2.2 (2021-04-06)
------------------

2.2.1 (2021-01-25)
------------------

2.2.0 (2020-12-10)
------------------
* Port of point_cloud2.py from ROS1 to ROS2. As seperate pkg. (`#128 <https://github.com/ros2/common_interfaces/issues/128>`_)
* Contributors: Sebastian Grans

2.1.0 (2020-07-21 18:27)
------------------------

2.0.2 (2020-07-21 18:21)
------------------------

2.0.1 (2020-05-26)
------------------

2.0.0 (2020-05-21 11:53)
------------------------

1.0.0 (2020-05-21 01:49)
------------------------

0.9.0 (2020-04-25)
------------------

0.8.1 (2019-10-23)
------------------

0.8.0 (2019-09-26)
------------------

0.7.0 (2019-04-14)
------------------

0.6.1 (2018-12-06)
------------------

0.6.0 (2018-11-16)
------------------

0.5.1 (2018-08-20)
------------------

0.5.0 (2018-06-25)
------------------

0.4.0 (2017-12-08)
------------------
