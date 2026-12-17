Tutorials
=========

These tutorials continue from :doc:`getting_started`: they use the keystore ``~/sros2_demo/demo_keystore`` with the ``/talker_listener/talker`` and ``/talker_listener/listener`` enclaves, and Cyclone DDS.
Every terminal that runs a secured node needs:

.. code-block:: bash

   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export ROS_SECURITY_KEYSTORE=~/sros2_demo/demo_keystore
   export ROS_SECURITY_ENABLE=true
   export ROS_SECURITY_STRATEGY=Enforce

The commands that create files run from ``~/sros2_demo``.
Outputs show the keystore directory as ``<keystore>``, and long Python tracebacks are shortened to their last line.

.. contents:: On this page
   :local:
   :depth: 1

What is in a keystore
---------------------

After ``create_keystore`` and two ``create_enclave`` calls, the keystore looks like this:

.. code-block:: text

   demo_keystore
   ├── enclaves
   │   ├── governance.p7s
   │   ├── governance.xml
   │   └── talker_listener
   │       ├── listener
   │       │   └── (same files as talker)
   │       └── talker
   │           ├── cert.pem
   │           ├── governance.p7s -> ../../governance.p7s
   │           ├── identity_ca.cert.pem -> ../../../public/identity_ca.cert.pem
   │           ├── key.pem
   │           ├── permissions_ca.cert.pem -> ../../../public/permissions_ca.cert.pem
   │           ├── permissions.p7s
   │           └── permissions.xml
   ├── private
   │   ├── ca.key.pem
   │   ├── identity_ca.key.pem -> ca.key.pem
   │   └── permissions_ca.key.pem -> ca.key.pem
   └── public
       ├── ca.cert.pem
       ├── identity_ca.cert.pem -> ca.cert.pem
       └── permissions_ca.cert.pem -> ca.cert.pem

- ``public/ca.cert.pem`` and ``private/ca.key.pem`` are the keystore's certificate authority.
  It is used both as the *identity CA*, which signs the enclave certificates, and as the *permissions CA*, which signs the governance and permission files.
- ``enclaves/governance.xml`` turns on authentication, encryption and access control for the domain; ``governance.p7s`` is the signed copy that DDS reads.
- Each enclave has its certificate (``cert.pem``, with ``CN=<enclave name>``), its private key (``key.pem``), its permissions (``permissions.xml`` and the signed ``permissions.p7s``), and links to the CA certificates and the governance file.

.. image:: images/trust.png
   :alt: The keystore CA signs the enclave certificates, the permissions and the governance file

The private CA key can create new identities and change what any of them may do.
Keep ``private/`` only on the machine where you create enclaves.
``ros2 security`` creates ``private/`` readable only by its owner (mode ``700``), and every private key, including the enclaves' ``key.pem``, with mode ``600``.

Restrict topics with a policy
-----------------------------

``create_enclave`` gives a new enclave permission to use every topic, service and action.
A *policy* file lists what each enclave may really do.
This one lets the talker publish ``chatter`` and the listener subscribe to it.
Both may also publish their logs (``rosout``) and parameter events, and answer their own parameter services:

.. literalinclude:: examples/policies/talker_listener.policy.xml
   :language: xml
   :caption: talker_listener.policy.xml

Save it as ``~/sros2_demo/talker_listener.policy.xml``.
Topic and service names are relative to the namespace in ``ns``, and ``~`` is the node in ``node``.
So ``~/*`` is every service of the ``talker`` node, such as ``/talker/get_parameters``.

``create_permission`` writes and signs the permissions of one enclave from the policy:

.. code-block:: bash

   ros2 security create_permission demo_keystore /talker_listener/talker talker_listener.policy.xml
   ros2 security create_permission demo_keystore /talker_listener/listener talker_listener.policy.xml

They print nothing when they succeed.
The listener's new ``permissions.xml`` translates the policy into DDS topic names (``rt/`` for topics, ``rq/`` and ``rr/`` for service requests and replies) and denies everything else:

.. code-block:: xml

   <grant name="/talker_listener/listener">
     <subject_name>CN=/talker_listener/listener</subject_name>
     ...
     <allow_rule>
       <domains>
         <id>104</id>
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

The other ``allow_rule`` lets the participant use ``ros_discovery_info``, the topic that ROS 2 uses to share node information.

Start the talker and the listener as in :doc:`getting_started`; they talk as before.
Now start a third terminal with a listener that uses the same enclave but is remapped to another topic:

.. code-block:: bash

   ros2 run demo_nodes_py listener --ros-args -r chatter:=not_chatter --enclave /talker_listener/listener

The enclave may not subscribe to ``not_chatter``, so the node can't create its subscription:

.. code-block:: text

   [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/listener
   Traceback (most recent call last):
   ...
   rclpy._rclpy_pybind11.RCLError: Failed to create subscription: failed to create topic [rt/not_chatter] for unknown reasons, at .../rmw_cyclonedds_cpp/src/rmw_node.cpp:2070, ...

Deny some topics
^^^^^^^^^^^^^^^^

A ``DENY`` rule takes priority over ``ALLOW`` rules, wherever it is in the profile.
This listener may subscribe to every topic except ``secret``.
It includes a shared file with the permissions every node needs:

.. literalinclude:: examples/policies/deny.policy.xml
   :language: xml
   :caption: deny.policy.xml

.. literalinclude:: examples/policies/common/node.xml
   :language: xml
   :caption: common/node.xml

Save them as ``~/sros2_demo/deny.policy.xml`` and ``~/sros2_demo/common/node.xml``, and update the listener's permissions:

.. code-block:: bash

   ros2 security create_permission demo_keystore /talker_listener/listener deny.policy.xml

``create_permission`` resolves the ``xi:include`` relative to the policy file, and writes the ``DENY`` rule before the ``ALLOW`` rules in ``permissions.xml``.
With these permissions, the listener still receives ``chatter``, while ``-r chatter:=secret`` fails with ``failed to create topic [rt/secret]``.
The result is the same if the ``ALLOW`` block comes first in the policy.

Restrict services
-----------------

Services work the same way, with ``reply`` for the server and ``request`` for the client.
This policy has three enclaves: a server, a client that may call ``add_two_ints``, and a client that may not:

.. literalinclude:: examples/policies/add_two_ints.policy.xml
   :language: xml
   :caption: add_two_ints.policy.xml

Save it as ``~/sros2_demo/add_two_ints.policy.xml``; it uses the same ``common/node.xml``.
``generate_artifacts`` creates every enclave in the policy that doesn't exist yet, and writes the permissions of each:

.. code-block:: console

   $ ros2 security generate_artifacts -k demo_keystore -p add_two_ints.policy.xml
   $ ros2 security list_enclaves demo_keystore
   /add_two_ints/client
   /add_two_ints/no_access
   /add_two_ints/server
   /talker_listener/listener
   /talker_listener/talker

Start the server:

.. code-block:: bash

   ros2 run demo_nodes_py add_two_ints_server --ros-args --enclave /add_two_ints/server

The client with permission gets its answer:

.. code-block:: console

   $ ros2 run demo_nodes_py add_two_ints_client --ros-args --enclave /add_two_ints/client
   [INFO] [rcl]: Found security directory: <keystore>/enclaves/add_two_ints/client
   [INFO] [add_two_ints_client]: Result of add_two_ints: 5

The other one can't even create its client:

.. code-block:: console

   $ ros2 run demo_nodes_py add_two_ints_client --ros-args --enclave /add_two_ints/no_access
   [INFO] [rcl]: Found security directory: <keystore>/enclaves/add_two_ints/no_access
   Traceback (most recent call last):
   ...
   rclpy._rclpy_pybind11.RCLError: failed to create client: failed to create topic [rq/add_two_intsRequest] for unknown reasons, ...

The profile also has to match the node name.
``~/*`` in ``common/node.xml`` becomes ``rq/add_two_ints_client/*Request``, so a node with another name in that enclave can't create its parameter services and fails when it starts.

Generate a policy from a running system
---------------------------------------

Writing a policy by hand is error-prone.
``generate_policy`` reads the ROS graph and writes the topics and services that each running node uses.
Run the system **without** security, but with the enclave arguments you want to use, so the policy gets the right enclave paths.
In two terminals:

.. code-block:: bash

   unset ROS_SECURITY_ENABLE
   ros2 run demo_nodes_py talker --ros-args --enclave /talker_listener/talker

.. code-block:: bash

   unset ROS_SECURITY_ENABLE
   ros2 run demo_nodes_py listener --ros-args --enclave /talker_listener/listener

In a third terminal, also without security:

.. code-block:: bash

   ros2 security generate_policy my_policy.xml --no-daemon --spin-time 3

It prints nothing when it succeeds.
``my_policy.xml`` has one enclave per enclave path, with a profile per node:

.. code-block:: xml

   <policy version="0.2.0">
     <enclaves>
       <enclave path="/talker_listener/listener">
         <profiles>
           <profile node="listener" ns="/">
             <services reply="ALLOW">
               <service>~/describe_parameters</service>
               <service>~/get_parameter_types</service>
               <service>~/get_parameters</service>
               <service>~/get_type_description</service>
               <service>~/list_parameters</service>
               <service>~/set_parameters</service>
               <service>~/set_parameters_atomically</service>
             </services>
             <topics subscribe="ALLOW">
               <topic>chatter</topic>
             </topics>
             <topics publish="ALLOW">
               <topic>parameter_events</topic>
               <topic>rosout</topic>
             </topics>
           </profile>
         </profiles>
       </enclave>
       <enclave path="/talker_listener/talker">
         ...
       </enclave>
     </enclaves>
   </policy>

Nodes started without ``--enclave`` end up in the ``/`` enclave.
If ``my_policy.xml`` already exists, ``generate_policy`` adds what it finds to it instead of replacing it, so you can run it several times while you exercise different parts of the system.
If it finds no nodes, it prints ``No nodes detected in the ROS graph. No policy file was generated.`` and exits with code 1.

Review the file, and then create the keystore artifacts from it:

.. code-block:: bash

   ros2 security generate_artifacts -k demo_keystore -p my_policy.xml

Enforce and Permissive
----------------------

``ROS_SECURITY_STRATEGY`` decides what happens when a node can't find its enclave:

- ``Enforce`` stops the node:

  .. code-block:: text

     rclpy._rclpy_pybind11.RCLError: failed to initialize rcl: SECURITY ERROR: directory '<keystore>/enclaves/not_created' does not exist., at .../rcl/src/rcl/security.c:207

- ``Permissive`` (or any other value) runs the node **without** security.
  It can only talk to nodes that also run without security; the secured talker ignores it.

Use ``Enforce`` everywhere except while you set a system up.

Launch files
------------

Pass the enclave to each node with its ROS arguments, and set the security variables for the launched processes:

.. literalinclude:: examples/secure_talker_listener.launch.py
   :language: python
   :caption: secure_talker_listener.launch.py
   :lines: 15-

.. literalinclude:: examples/secure_talker_listener.launch.xml
   :language: xml
   :caption: secure_talker_listener.launch.xml

``ROS_SECURITY_KEYSTORE`` comes from the terminal here, so the same launch file works with any keystore.
``ros2 launch secure_talker_listener.launch.py`` prints:

.. code-block:: text

   [INFO] [talker-1]: process started with pid N
   [INFO] [listener-2]: process started with pid N
   [talker-1] [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/talker
   [listener-2] [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/listener
   [talker-1] [INFO] [talker]: Publishing: "Hello World: 0"
   [listener-2] [INFO] [listener]: I heard: [Hello World: 0]
   [talker-1] [INFO] [talker]: Publishing: "Hello World: 1"
   [listener-2] [INFO] [listener]: I heard: [Hello World: 1]

Run an enclave on another machine
---------------------------------

A machine only needs the directories of the enclaves it runs, not the whole keystore.
Copy an enclave keeping its path under ``enclaves/``, and copy the files its links point to instead of the links.
For example, to run the talker on a robot, ``tar -h`` follows the links:

.. code-block:: bash

   ssh robot mkdir -p sros2_demo
   tar -chf - -C ~/sros2_demo demo_keystore/enclaves/talker_listener/talker | ssh robot tar -xf - -C sros2_demo

The robot ends up with seven regular files, and no private CA key:

.. code-block:: text

   demo_keystore/enclaves/talker_listener/talker/cert.pem
   demo_keystore/enclaves/talker_listener/talker/governance.p7s
   demo_keystore/enclaves/talker_listener/talker/identity_ca.cert.pem
   demo_keystore/enclaves/talker_listener/talker/key.pem
   demo_keystore/enclaves/talker_listener/talker/permissions_ca.cert.pem
   demo_keystore/enclaves/talker_listener/talker/permissions.p7s
   demo_keystore/enclaves/talker_listener/talker/permissions.xml

On the robot, point ``ROS_SECURITY_KEYSTORE`` at its ``sros2_demo/demo_keystore`` and start the talker as usual; the listener on the first machine hears it.

Revoke a certificate
--------------------

To stop trusting an enclave before its certificate expires (after ten years), add it to a certificate revocation list (CRL) signed by the keystore's CA, and give the CRL to the enclaves that must reject it.
This uses ``openssl`` directly, from the keystore directory.
Create a minimal CA configuration, revoke the listener's certificate and write the CRL:

.. code-block:: bash

   cd ~/sros2_demo/demo_keystore
   cat > crl_openssl.conf << EOF
   [ ca ]
   default_ca = CA_default

   [ CA_default ]
   database = index.txt
   crlnumber = crlnumber
   default_days = 365
   default_crl_days = 30
   default_md = default
   preserve = no

   [ crl_ext ]
   authorityKeyIdentifier = keyid:always,issuer:always
   EOF
   echo 00 > crlnumber
   touch index.txt
   openssl ca -revoke enclaves/talker_listener/listener/cert.pem -keyfile private/identity_ca.key.pem -cert public/identity_ca.cert.pem -config crl_openssl.conf
   openssl ca -gencrl -keyfile private/identity_ca.key.pem -cert public/identity_ca.cert.pem -out public/crl.pem -config crl_openssl.conf

Link the CRL into the talker's enclave, so the talker rejects the listener:

.. code-block:: bash

   ln -s ../../../public/crl.pem enclaves/talker_listener/talker

Start the talker and the listener again.
The listener prints nothing, and the talker reports each refused handshake:

.. code-block:: text

   [INFO] [rcl]: Found security directory: <keystore>/enclaves/talker_listener/talker
   fsm: Begin handshake reply failed: Certificate not valid: error: certificate revoked; subject: /CN=\/talker_listener\/listener(code: 200)
   [INFO] [talker]: Publishing: "Hello World: 0"

To trust the listener again, delete the ``crl.pem`` link.
