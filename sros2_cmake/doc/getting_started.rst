Getting started
===============

``sros2_cmake`` provides one CMake macro, ``sros2_generate_artifacts()``.
It creates a ROS 2 security keystore and the enclaves your package needs while the package is built,
so nobody has to run ``ros2 security`` by hand before starting the nodes.

The macro only calls ``ros2 security generate_artifacts`` for you.
For what a keystore, an enclave and a policy are, and for the security environment variables,
see the `sros2 documentation <https://docs.ros.org/en/rolling/p/sros2/>`__.

.. image:: images/build_flow.png
   :width: 75%
   :alt: colcon build runs CMake, which calls sros2_generate_artifacts. If SECURITY is set, the macro runs ros2 security generate_artifacts and writes the keystore. The nodes use it at run time.

Nothing happens unless the CMake variable ``SECURITY`` is set, so a normal build of the package doesn't need any of this.

Requirements
------------

The keystore only works with an RMW implementation that has the DDS Security plugins.
These examples use ``rmw_cyclonedds_cpp``.
See `the sros2 docs <https://docs.ros.org/en/rolling/p/sros2/user_docs/getting_started.html>`__ for the details.

A package that generates its own keystore
-----------------------------------------

This package, ``secure_chatter``, has no code.
It installs a launch file that starts the ``demo_nodes_py`` talker and listener, each one in its own enclave,
and it generates the keystore for those two enclaves.

Create it in a workspace:

.. code-block:: bash

   mkdir -p ~/ws/src/secure_chatter/launch
   cd ~/ws/src/secure_chatter

``package.xml``: ``sros2_cmake`` is a build dependency.

.. literalinclude:: examples/secure_chatter/package.xml
   :language: xml
   :lines: 1-15,18-

``launch/chatter.launch.py``: each node gets its enclave with the ``--enclave`` ROS argument.

.. literalinclude:: examples/secure_chatter/launch/chatter.launch.py
   :language: python
   :lines: 15-

``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(secure_chatter)

   find_package(ament_cmake REQUIRED)
   find_package(sros2_cmake REQUIRED)

   install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

   ament_package()

   # Keep this call at the end of the file (see below).
   sros2_generate_artifacts(ENCLAVES /secure_chatter/talker /secure_chatter/listener)

``ENCLAVES`` lists the enclave names.
They are absolute names, like ROS namespaces.
Several nodes or processes can share an enclave, and all the nodes in one process use the same enclave.

.. note::

   Put the ``sros2_generate_artifacts()`` call at the end of ``CMakeLists.txt``, after ``ament_package()``.
   It is a macro, and when ``SECURITY`` is not set it calls ``return()``, which ends the ``CMakeLists.txt`` that called it.
   Anything written after the call is then skipped. For example, with the call before ``install()`` and ``ament_package()``,
   a build without ``SECURITY`` installs nothing and the package can't be found:

   .. code-block:: console

      $ ros2 pkg prefix secure_chatter
      Package 'secure_chatter' not found

Build it with ``SECURITY`` set
------------------------------

Pass ``-DSECURITY=ON`` to CMake.
Add ``--event-handlers console_cohesion+`` to see what the macro does, because colcon hides the CMake output:

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select secure_chatter --cmake-args -DSECURITY=ON --event-handlers console_cohesion+
   ...
   -- Found sros2_cmake: 0.17.1 (/opt/ros/rolling/share/sros2_cmake/cmake)
   -- Executing: /opt/ros/rolling/bin/ros2;security;generate_artifacts;-k;~/ws/install/secure_chatter/ros2_security/keystore;-e;/secure_chatter/talker;/secure_chatter/listener
   ~/ws/install/secure_chatter/ros2_security/keystore is not a valid keystore, creating new keystore
   -- artifacts generated successfully
   -- Configuring done (0.7s)
   ...
   Summary: 1 package finished [0.87s]

The ``Executing`` line is the ``ros2 security generate_artifacts`` command, printed as a CMake list (``;`` between the arguments).
The keystore is created in ``ros2_security/keystore`` under the install prefix of the package:

.. code-block:: console

   $ cd ~/ws/install/secure_chatter/ros2_security
   $ find keystore | sort
   keystore
   keystore/enclaves
   keystore/enclaves/governance.p7s
   keystore/enclaves/governance.xml
   keystore/enclaves/secure_chatter
   keystore/enclaves/secure_chatter/listener
   ...
   keystore/enclaves/secure_chatter/talker
   keystore/enclaves/secure_chatter/talker/cert.pem
   keystore/enclaves/secure_chatter/talker/governance.p7s
   keystore/enclaves/secure_chatter/talker/identity_ca.cert.pem
   keystore/enclaves/secure_chatter/talker/key.pem
   keystore/enclaves/secure_chatter/talker/permissions_ca.cert.pem
   keystore/enclaves/secure_chatter/talker/permissions.p7s
   keystore/enclaves/secure_chatter/talker/permissions.xml
   keystore/private
   keystore/private/ca.key.pem
   keystore/private/identity_ca.key.pem
   keystore/private/permissions_ca.key.pem
   keystore/public
   keystore/public/ca.cert.pem
   keystore/public/identity_ca.cert.pem
   keystore/public/permissions_ca.cert.pem

.. code-block:: console

   $ ros2 security list_enclaves ~/ws/install/secure_chatter/ros2_security/keystore
   /secure_chatter/listener
   /secure_chatter/talker

Without a policy file, each enclave gets permissions that allow every topic and service.
:doc:`tutorials` shows how to restrict them.

Without ``SECURITY``, the macro only prints one line and no keystore is created:

.. code-block:: console

   $ colcon build --packages-select secure_chatter --event-handlers console_cohesion+
   ...
   -- Not generating security files
   ...

Run the nodes with the keystore
-------------------------------

In a first terminal, point the security variables at the generated keystore and start the launch file:

.. code-block:: console

   $ source ~/ws/install/setup.bash
   $ export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   $ export ROS_SECURITY_KEYSTORE=~/ws/install/secure_chatter/ros2_security/keystore
   $ export ROS_SECURITY_ENABLE=true
   $ export ROS_SECURITY_STRATEGY=Enforce
   $ ros2 launch secure_chatter chatter.launch.py
   [INFO] [talker-1]: process started with pid [...]
   [INFO] [listener-2]: process started with pid [...]
   [talker-1] [INFO] [...] [rcl]: Found security directory: ~/ws/install/secure_chatter/ros2_security/keystore/enclaves/secure_chatter/talker
   [listener-2] [INFO] [...] [rcl]: Found security directory: ~/ws/install/secure_chatter/ros2_security/keystore/enclaves/secure_chatter/listener
   [talker-1] [INFO] [...] [talker]: Publishing: "Hello World: 0"
   [listener-2] [INFO] [...] [listener]: I heard: [Hello World: 0]
   [talker-1] [INFO] [...] [talker]: Publishing: "Hello World: 1"
   [listener-2] [INFO] [...] [listener]: I heard: [Hello World: 1]

The ``Found security directory`` lines show that each node found its enclave in the keystore.

In a second terminal, start a listener without the security variables:

.. code-block:: console

   $ source ~/ws/install/setup.bash
   $ export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   $ ros2 run demo_nodes_py listener

It prints nothing: the talker's messages are only sent to authenticated participants.

The permissions in the keystore are only valid for the ``ROS_DOMAIN_ID`` that was set when CMake ran.
Run the nodes with the same domain ID you used to build the package.

Next steps
----------

* :doc:`tutorials`: restrict what each enclave can do with a policy file, choose where the keystore goes,
  regenerate it, and use it from tests.
* :doc:`reference`: the macro arguments and variables, and the messages it prints.
