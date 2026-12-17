Reference
=========

Using the package
-----------------

In ``package.xml``:

.. code-block:: xml

   <build_depend>sros2_cmake</build_depend>

``sros2_cmake`` exports a build dependency on ``sros2`` and ``ros2cli``, which provide ``ros2 security``.

In ``CMakeLists.txt``:

.. code-block:: cmake

   find_package(sros2_cmake REQUIRED)
   # ... the rest of the file, including ament_package() ...
   sros2_generate_artifacts(ENCLAVES <enclave> [<enclave> ...])

``sros2_generate_artifacts()``
------------------------------

.. code-block:: cmake

   sros2_generate_artifacts(ENCLAVES <enclave_1> <enclave_2> ... <enclave_n>)

It runs, when CMake configures the package:

.. code-block:: text

   ros2 security generate_artifacts -k <keystore> [-e <enclave_1> ... <enclave_n>] [-p <POLICY_FILE>]

``generate_artifacts`` creates the keystore if it doesn't exist, creates every enclave given with ``-e``
or named in the policy file, and writes the permissions of the enclaves in the policy.
Enclaves without a policy get permissions that allow everything.
See the `sros2 reference <https://docs.ros.org/en/rolling/p/sros2/user_docs/reference.html>`__.

Arguments and variables
^^^^^^^^^^^^^^^^^^^^^^^

``ENCLAVES`` (macro argument)
   Enclave names to create, for example ``/my_robot/talker``. Each name must be absolute.
   Optional if ``POLICY_FILE`` names the enclaves.

``SECURITY`` (CMake variable)
   If it is not set or is false, the macro prints ``Not generating security files`` and calls ``return()``,
   which ends the ``CMakeLists.txt`` that called the macro. Call the macro at the end of the file.
   Usually given with ``--cmake-args -DSECURITY=ON``. It is kept in the CMake cache.

``POLICY_FILE`` (CMake variable)
   Policy file passed to ``generate_artifacts`` with ``-p``. A relative path is relative to the directory of the
   ``CMakeLists.txt`` that calls the macro. If the file doesn't exist, the configure step fails.

``ROS_SECURITY_KEYSTORE`` (environment variable, read when CMake runs)
   Directory of the keystore. If it is not set, the keystore is ``${CMAKE_INSTALL_PREFIX}/ros2_security/keystore``.

``ROS_DOMAIN_ID`` (environment variable, read by ``ros2 security`` when CMake runs)
   The domain ID written in the governance and permissions files. The nodes must use the same domain ID.

Keystore location
^^^^^^^^^^^^^^^^^

.. list-table::
   :header-rows: 1

   * - Build
     - Keystore
   * - ``colcon build``
     - ``install/<package>/ros2_security/keystore``
   * - ``colcon build --merge-install``
     - ``install/ros2_security/keystore``
   * - ``ROS_SECURITY_KEYSTORE`` set
     - ``$ROS_SECURITY_KEYSTORE``

The keystore is written while CMake configures the package, not by the install step,
so it is not listed in ``install_manifest.txt``.

When it runs
^^^^^^^^^^^^

Only when CMake configures the package: on the first build, when ``CMakeLists.txt`` or the CMake arguments change,
and with ``colcon build --cmake-force-configure``.
CMake also configures the package again, on the next build, when the policy file or a file it includes changes,
or when the keystore's ``enclaves/governance.p7s`` or the ``permissions.p7s`` of an enclave in ``ENCLAVES`` is deleted.
Running it on an existing keystore keeps the certificate authority and the enclave keys and certificates.

Messages
^^^^^^^^

All the messages are printed by CMake while it configures the package.
Use ``colcon build --event-handlers console_cohesion+`` to see them.

``-- Not generating security files``
   ``SECURITY`` is not set. Nothing is generated.

``-- Executing: <ros2>;security;generate_artifacts;-k;<keystore>;-e;<enclaves>;-p;<policy>``
   The command that is run, as a CMake list.

``<keystore> is not a valid keystore, creating new keystore``
   Printed by ``ros2 security`` when the keystore doesn't exist yet.

``-- artifacts generated successfully``
   The command succeeded.

``CMake Error ... policy file '<file>' doesn't exist (looked for '<path>')``
   ``POLICY_FILE`` doesn't point to a file. ``<path>`` is the absolute path that was checked. The configure step fails.

``CMake Warning ... Failed to generate security artifacts: <error>``
   The command failed; ``<error>`` is what it printed on stderr. The configure step, and the build, continue.

Variables left in the calling scope
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Because it is a macro, the variables it uses stay defined in the ``CMakeLists.txt`` that called it:
``PROGRAM`` (the ``ros2`` executable, also cached by ``find_program``), ``SECURITY_KEYSTORE``,
``generate_artifacts_command``, ``nb_enclaves``, ``policy`` and ``GENERATE_ARTIFACTS_RESULT`` / ``GENERATE_ARTIFACTS_ERROR``.
If the calling project already uses a variable named ``PROGRAM``, the macro runs that value instead of ``ros2``.

Package variable
----------------

``DEFAULT_KEYSTORE``
   Set by ``find_package(sros2_cmake)`` to ``${CMAKE_INSTALL_PREFIX}/ros2_security/keystore``.
   The macro uses it when ``ROS_SECURITY_KEYSTORE`` is not set.
