Getting started
===============

``sros2`` provides the ``ros2 security`` command line tools.
They create the keys, certificates and signed policy files that ROS 2 needs to run on top of DDS-Security:

- **Authentication**: every participant proves who it is with a certificate signed by a certificate authority (CA) that all the others trust.
- **Encryption**: messages and discovery data are encrypted, so other programs on the network can't read them.
- **Access control**: each participant only gets the topics and services it is allowed to use.

This guide creates a keystore, secures the ``talker`` and ``listener`` demo nodes, and checks that a node without credentials can't hear them.

.. contents:: On this page
   :local:

Concepts
--------

Keystore
   A directory with the certificate authority and the credentials of every enclave.
   ``ros2 security create_keystore`` creates it.

Enclave
   A set of credentials (a certificate, a private key and the signed permissions) that one or more nodes use.
   Enclaves have names like namespaces, for example ``/talker_listener/talker``, and live in ``<keystore>/enclaves/<name>``.
   A node chooses its enclave with the ``--enclave`` (or ``-e``) ROS argument.

Governance
   A signed file shared by the whole keystore that turns on authentication, encryption and access control for the ROS domain.

Permissions
   A signed file per enclave that lists what it may publish, subscribe to, request and reply to.

.. image:: images/keystore.png
   :alt: Layout of a keystore: public, private and enclaves directories

Requirements
------------

The RMW implementation must be built with DDS-Security support:

- **Cyclone DDS** (``rmw_cyclonedds_cpp``) supports it out of the box.
  All the examples in these pages use it, so every terminal sets:

  .. code-block:: bash

     export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

- **Fast DDS** (``rmw_fastrtps_cpp``) supports it when Fast DDS is built with the ``-DSECURITY=ON`` CMake option.
  When it isn't, every secured node stops with:

  .. code-block:: text

     RCLError: error creating node: This Fast DDS version doesn't have the security libraries
     Please compile Fast DDS using the -DSECURITY=ON CMake option

- **Connext** (``rmw_connextdds``) needs RTI's security plugins and license.

A secured participant can only talk to participants that use the same RMW implementation.

Create a keystore
-----------------

Create a directory for the demo and a keystore inside it:

.. code-block:: bash

   mkdir ~/sros2_demo
   cd ~/sros2_demo
   ros2 security create_keystore demo_keystore

The keystore stores the ``ROS_DOMAIN_ID`` of the terminal that creates it in its governance file.
Create it in a terminal that uses the same ``ROS_DOMAIN_ID`` as the nodes, or the nodes won't start (see :ref:`domain-id`).

Create one enclave for each node:

.. code-block:: bash

   ros2 security create_enclave demo_keystore /talker_listener/talker
   ros2 security create_enclave demo_keystore /talker_listener/listener

Both commands print nothing when they succeed.
``list_enclaves`` shows what the keystore contains:

.. code-block:: console

   $ ros2 security list_enclaves demo_keystore
   /talker_listener/listener
   /talker_listener/talker

A new enclave may use every topic and service.
:doc:`tutorials` shows how to restrict that with a policy.

Turn security on
----------------

Three environment variables turn security on.
Set them in every terminal that runs a secured node:

.. code-block:: bash

   export ROS_SECURITY_KEYSTORE=~/sros2_demo/demo_keystore
   export ROS_SECURITY_ENABLE=true
   export ROS_SECURITY_STRATEGY=Enforce

With ``Enforce``, a node that can't find its credentials doesn't start.
:doc:`reference` lists all the variables.

Run the talker and the listener
-------------------------------

In the first terminal, start the talker with its enclave:

.. code-block:: bash

   ros2 run demo_nodes_py talker --ros-args --enclave /talker_listener/talker

In a second terminal, start the listener with its own enclave:

.. code-block:: bash

   ros2 run demo_nodes_py listener --ros-args --enclave /talker_listener/listener

Each node prints the enclave directory it found, and then they talk as usual, but authenticated and encrypted.
The outputs in these pages show the keystore directory as ``<keystore>``.

.. code-block:: text

   [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/talker
   [INFO] [talker]: Publishing: "Hello World: 0"
   [INFO] [talker]: Publishing: "Hello World: 1"
   [INFO] [talker]: Publishing: "Hello World: 2"

.. code-block:: text

   [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/listener
   [INFO] [listener]: I heard: [Hello World: 1]
   [INFO] [listener]: I heard: [Hello World: 2]

A node without credentials hears nothing
----------------------------------------

Keep the secured talker running.
In another terminal, run a listener without security:

.. code-block:: bash

   unset ROS_SECURITY_ENABLE
   ros2 run demo_nodes_py listener

It starts, but it never prints a message: the talker only accepts participants that authenticate with a certificate from the keystore's CA.

Use ``ros2`` command line tools
-------------------------------

The ``ros2`` command line tools create their own node, so they need an enclave too.
``ROS_SECURITY_ENCLAVE_OVERRIDE`` gives them one without a ``--enclave`` argument.
Use ``--no-daemon``, because the ROS 2 daemon was started without credentials, and give discovery a few seconds with ``--spin-time``:

.. code-block:: console

   $ export ROS_SECURITY_ENCLAVE_OVERRIDE=/talker_listener/listener
   $ ros2 node list --no-daemon --spin-time 4
   /talker
   $ ros2 topic list --no-daemon --spin-time 4
   /chatter
   /parameter_events
   /rosout
   $ ros2 topic echo /chatter --spin-time 4 --once
   data: 'Hello World: 21'
   ---

Each command also logs ``Found security directory: <keystore>/enclaves/talker_listener/listener``.
Without an enclave, ``ros2 node list --no-daemon`` fails to create its node and exits with code 1.

.. _domain-id:

Keystores are tied to a domain
------------------------------

``create_keystore`` and ``create_enclave`` write the current ``ROS_DOMAIN_ID`` (0 if it isn't set) into the governance and permission files.
A node that runs in another domain is rejected when it creates its participant.
With a keystore created in domain 104 and ``ROS_DOMAIN_ID=105``:

.. code-block:: text

   [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/talker
   talker: It is not allowed to create participant: Could not find domain 105 in governance(code: 141)
   ...
   RCLError: error creating node: rmw_create_node: failed to create DDS participant

To use another domain, create the keystore and its enclaves again in a terminal with that ``ROS_DOMAIN_ID``.

Where to go next
----------------

- :doc:`tutorials`: restrict topics and services with a policy, generate a policy from a running system, use launch files, and move enclaves to other machines.
- :doc:`reference`: every ``ros2 security`` command, the environment variables, the keystore layout and the policy format.
- `About security <https://docs.ros.org/en/rolling/Developer-Tools/Launch/Security/About-Security.html>`_ and the `security tutorials <https://docs.ros.org/en/rolling/Developer-Tools/Launch/Security/Introducing-ros2-security.html>`_ in the ROS 2 documentation.
