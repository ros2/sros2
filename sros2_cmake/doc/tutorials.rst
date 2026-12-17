Tutorials
=========

These tutorials extend the ``secure_chatter`` package from :doc:`getting_started`.
The complete package, with every change below, is:

``CMakeLists.txt``

.. literalinclude:: examples/secure_chatter/CMakeLists.txt
   :language: cmake

``package.xml``

.. literalinclude:: examples/secure_chatter/package.xml
   :language: xml

The examples were run with ``ROS_DOMAIN_ID=105`` and ``RMW_IMPLEMENTATION=rmw_cyclonedds_cpp``.

Restrict the enclaves with a policy file
----------------------------------------

Without a policy, each enclave may use every topic and service.
A policy file lists what each enclave may publish, subscribe to and call.
Its format is explained in the `sros2 docs <https://docs.ros.org/en/rolling/p/sros2/user_docs/tutorials.html>`__.

``security/chatter.policy.xml`` only lets the talker publish ``chatter`` and the listener subscribe to it,
plus what every node needs (``rosout``, ``parameter_events`` and its parameter services):

.. literalinclude:: examples/secure_chatter/security/chatter.policy.xml
   :language: xml

The macro reads the policy file from the CMake variable ``POLICY_FILE``.
Set it in ``CMakeLists.txt`` before the call:

.. code-block:: cmake

   set(POLICY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/security/chatter.policy.xml")
   sros2_generate_artifacts(ENCLAVES /secure_chatter/talker /secure_chatter/listener)

You can also pass it with ``--cmake-args -DPOLICY_FILE=security/chatter.policy.xml``.
A relative path is relative to the directory of the ``CMakeLists.txt`` that calls the macro.
If the file doesn't exist, the configure step fails, so the permissions are never generated without the policy you asked for:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --cmake-args -DPOLICY_FILE=security/missing.policy.xml --event-handlers console_cohesion+
   ...
   CMake Error at /opt/ros/rolling/share/sros2_cmake/cmake/sros2_generate_artifacts.cmake:47 (message):
     policy file 'security/missing.policy.xml' doesn't exist (looked for
     '~/ws/src/secure_chatter/security/missing.policy.xml')
   ...
   Failed   <<< secure_chatter [0.26s, exited with code 1]

With the policy, the command gets a ``-p`` argument:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --cmake-args -DSECURITY=ON --event-handlers console_cohesion+
   ...
   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/secure_chatter/ros2_security/keystore;-e;/secure_chatter/talker;/secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml
   ~/ws/install/secure_chatter/ros2_security/keystore is not a valid keystore, creating new keystore
   -- artifacts generated successfully

``generate_artifacts`` creates every enclave named in ``ENCLAVES`` or in the policy file,
and writes the permissions of the enclaves in the policy.
The listener's ``permissions.xml`` now only allows ``chatter`` and the basic node topics:

.. code-block:: xml

   <grant name="/secure_chatter/listener">
     <subject_name>CN=/secure_chatter/listener</subject_name>
     ...
     <allow_rule>
       <domains>
         <id>105</id>
       </domains>
       <publish>
         <topics>
           <topic>rr/listener/*Reply</topic>
           <topic>rt/rosout</topic>
           <topic>rt/parameter_events</topic>
         </topics>
       </publish>
       <subscribe>
         <topics>
           <topic>rq/listener/*Request</topic>
           <topic>rt/chatter</topic>
         </topics>
       </subscribe>
     </allow_rule>
     ...
     <default>DENY</default>
   </grant>

``<id>105</id>`` is the ``ROS_DOMAIN_ID`` that was set when CMake ran.

Start the launch file as in :doc:`getting_started`; the talker and listener work as before.
In a second terminal, with the same security variables, start another listener in the listener enclave,
remapped to a topic the policy doesn't allow:

.. code-block:: console

   $ ros2 run demo_nodes_py listener --ros-args --enclave /secure_chatter/listener -r chatter:=news
   [INFO] [...] [rcl]: Found security directory: ~/ws/install/secure_chatter/ros2_security/keystore/enclaves/secure_chatter/listener
   Traceback (most recent call last):
   ...
   rclpy._rclpy_pybind11.RCLError: Failed to create subscription: failed to create topic [rt/news] for unknown reasons, at ...

The subscription to ``news`` is denied.

Choose where the keystore goes
------------------------------

By default the keystore is written to ``<install prefix>/ros2_security/keystore``:

* With the default colcon layout, that is ``~/ws/install/<package>/ros2_security/keystore``, one keystore per package.
* With ``colcon build --merge-install``, all the packages share ``~/ws/install/ros2_security/keystore``:

  .. code-block:: text

     -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/ros2_security/keystore;-e;/secure_chatter/talker;/secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml

The keystore is written while CMake configures the package, directly in the install prefix:
it is not part of the files installed by ``make install``.

If ``ROS_SECURITY_KEYSTORE`` is set in the environment when CMake runs, the keystore is written there instead.
This is how several packages can add their enclaves to one keystore:

.. code-block:: console

   $ ROS_SECURITY_KEYSTORE=~/keystores/chatter colcon build --packages-select secure_chatter --cmake-force-configure --event-handlers console_cohesion+
   ...
   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/keystores/chatter;-e;/secure_chatter/talker;/secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml
   ~/keystores/chatter is not a valid keystore, creating new keystore
   -- artifacts generated successfully

Keep this in mind if you export ``ROS_SECURITY_KEYSTORE`` in the shell you use to build:
the build then writes into that keystore.

When the keystore is regenerated
--------------------------------

The macro runs ``ros2 security generate_artifacts`` when CMake configures the package, not on every build.
colcon configures a package the first time it builds it, when its ``CMakeLists.txt`` changes,
when the ``--cmake-args`` change, and with ``--cmake-force-configure``.
A second build with the same arguments doesn't run the command again:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --event-handlers console_cohesion+
   ...
   Summary: 1 package finished [0.61s]

The macro also tells CMake to configure the package again when one of these files changes or disappears:

* the policy file and the files it includes with ``xi:include``;
* ``enclaves/governance.p7s`` in the keystore, and the ``permissions.p7s`` of each enclave in ``ENCLAVES``.

So editing the policy, or deleting the keystore, regenerates the artifacts on the next build.
Here the listener's policy also allows ``news``:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --cmake-args -DSECURITY=ON --event-handlers console_cohesion+
   ...
   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/secure_chatter/ros2_security/keystore;-e;/secure_chatter/talker;/secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml
   -- artifacts generated successfully
   ...
   $ grep -o 'rt/[a-z_]*' install/secure_chatter/ros2_security/keystore/enclaves/secure_chatter/listener/permissions.xml | sort -u
   rt/chatter
   rt/news
   rt/parameter_events
   rt/rosout

Other changes, like a different ``ROS_DOMAIN_ID`` or ``ROS_SECURITY_KEYSTORE`` in the environment,
are not tracked. Use ``--cmake-force-configure`` for those:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --cmake-force-configure --event-handlers console_cohesion+
   ...
   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/secure_chatter/ros2_security/keystore;-e;/secure_chatter/talker;/secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml
   -- artifacts generated successfully

Running it again on an existing keystore keeps the certificate authority and the enclave keys and certificates,
and writes the permissions again.

``SECURITY`` is stored in the CMake cache (``SECURITY:UNINITIALIZED=ON`` in ``build/secure_chatter/CMakeCache.txt``),
so later builds of the same build directory keep it even without ``-DSECURITY=ON``.
To turn it off again, pass ``-DSECURITY=OFF``.

When the generation fails
-------------------------

If ``ros2 security generate_artifacts`` fails, the macro prints a CMake warning and the build goes on.
For example, with a relative enclave name (``secure_chatter/listener`` instead of ``/secure_chatter/listener``):

.. code-block:: text

   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/secure_chatter/ros2_security/keystore;-e;/secure_chatter/talker;secure_chatter/listener;-p;~/ws/src/secure_chatter/security/chatter.policy.xml
   Invalid namespace: namespace must be absolute, it must lead with a '/':
     'secure_chatter/listener'
      ^
   CMake Warning at /opt/ros/rolling/share/sros2_cmake/cmake/sros2_generate_artifacts.cmake:59 (message):
     Failed to generate security artifacts: Unable to generate artifacts:
     'secure_chatter/listener' is not a valid enclave name

   Call Stack (most recent call first):
     CMakeLists.txt:22 (sros2_generate_artifacts)

   -- Configuring done (0.5s)
   Summary: 1 package finished [0.61s]

colcon reports the package as finished, so look for ``Failed to generate security artifacts``
in the output (or in ``log/latest_build/secure_chatter/stderr.log``) when the nodes don't find their enclaves.

Use the keystore in tests
-------------------------

Tests can run the nodes with the generated keystore.
This launch test starts the talker and listener in their enclaves and checks that the listener receives a message:

.. literalinclude:: examples/secure_chatter/test/test_secure_chatter.py
   :language: python
   :lines: 15-

``add_launch_test`` (from ``launch_testing_ament_cmake``) passes the security variables to the test with ``ENV``.
The test is only added when ``SECURITY`` is set, because without it there is no keystore:

.. code-block:: cmake

   if(BUILD_TESTING AND SECURITY)
     find_package(launch_testing_ament_cmake REQUIRED)
     add_launch_test(test/test_secure_chatter.py
       ENV
         ROS_SECURITY_KEYSTORE=${CMAKE_INSTALL_PREFIX}/ros2_security/keystore
         ROS_SECURITY_ENABLE=true
         ROS_SECURITY_STRATEGY=Enforce
         RMW_IMPLEMENTATION=rmw_cyclonedds_cpp)
   endif()

The keystore exists before the tests run, because it is created when CMake configures the package.

.. code-block:: console

   $ colcon build --packages-select secure_chatter --cmake-args -DSECURITY=ON
   $ colcon test --packages-select secure_chatter
   $ colcon test-result --verbose
   Summary: 3 tests, 0 errors, 0 failures, 0 skipped

With a keystore that doesn't have the enclaves, the nodes fail to start
(``SECURITY ERROR: directory '.../enclaves/secure_chatter/talker' does not exist``) and the test fails.
See the `launch_testing_ament_cmake docs <https://docs.ros.org/en/rolling/p/launch_testing_ament_cmake/>`__
for more about ``add_launch_test``.
