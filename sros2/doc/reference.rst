Reference
=========

.. contents:: On this page
   :local:

``ros2 security`` commands
--------------------------

Every command exits with code 0 on success and 1 on error, and prints nothing when it succeeds, unless noted otherwise.

``create_keystore ROOT``
   Create a keystore in the ``ROOT`` directory: a new certificate authority and a signed governance file for the current ``ROS_DOMAIN_ID``.
   Fails with ``Unable to create keystore: keystore 'ROOT' already exists`` if ``ROOT`` is already a keystore.

``create_enclave ROOT NAME``
   Create the enclave ``NAME`` in the keystore ``ROOT``: a key, a certificate signed by the keystore CA, and permissions that allow every topic, service and action.
   ``NAME`` must be an absolute namespace, such as ``/talker_listener/talker``; otherwise it fails with a message that says why, for example ``Unable to create enclave: 'relative/name' is not a valid enclave name: the name must be absolute, it must lead with a '/'``.
   If the enclave exists, its key and certificate are kept, but its permissions go back to allowing everything, replacing any written from a policy.

``create_permission ROOT NAME POLICY_FILE_PATH``
   Write and sign the permissions of the existing enclave ``NAME`` from the ``<enclave path="NAME">`` element of a policy file.
   It fails, with exit code 1 and a message on stderr, if:

   - the policy file doesn't exist: ``Unable to create permission: policy file 'POLICY_FILE_PATH' does not exist``;
   - the policy file isn't a valid policy (malformed XML, a missing include, or an element the schema doesn't allow): ``Unable to create permission: invalid policy file 'POLICY_FILE_PATH': ...``;
   - the policy doesn't have that enclave: ``Unable to create permission: unable to find enclave "NAME" in the policy``;
   - the enclave hasn't been created yet: ``Unable to create permission: enclave 'NAME' doesn't exist in keystore 'ROOT', create it first with create_enclave``.

``generate_artifacts [-k ROOT] [-e [NAME ...]] [-p [POLICY ...]]``
   Create several enclaves and their permissions at once:

   - ``-k``, ``--keystore-root-path``: the keystore; ``ROS_SECURITY_KEYSTORE`` if not given.
     With neither, it fails with ``Unable to generate artifacts: 'ROS_SECURITY_KEYSTORE' is not set, give the keystore with -k or set it``.
     If it isn't a keystore yet, prints ``ROOT is not a valid keystore, creating new keystore`` and creates it.
   - ``-e``, ``--enclaves``: enclaves to create with the default permissions.
   - ``-p``, ``--policy-files``: policy files; every enclave in them is created if needed, and gets its permissions from the policy.
     A missing or invalid policy file fails with the same messages as ``create_permission``.

``generate_policy [--spin-time SECONDS] [-s] [--no-daemon] POLICY_FILE_PATH``
   Write a policy with the topics and services of every node in the ROS graph, grouped by enclave and node.
   If the file exists, the new permissions are added to it.
   Hidden nodes (names starting with ``_``) are skipped.
   With no nodes, prints ``No nodes detected in the ROS graph. No policy file was generated.`` and exits with code 1.
   ``--spin-time``, ``--use-sim-time`` and ``--no-daemon`` work as in other ``ros2`` commands.

``list_enclaves ROOT``
   Print the enclaves of the keystore, one per line and sorted.
   Fails with ``Unable to list enclaves: 'ROOT' is not a valid keystore`` if ``ROOT`` isn't one.

Environment variables
---------------------

These are read by every ROS 2 node (in ``rcl``), not by ``ros2 security``, except where noted.

``ROS_SECURITY_ENABLE``
   ``true`` turns security on. Any other value, or none, turns it off.

``ROS_SECURITY_STRATEGY``
   ``Enforce``: a node that can't find its enclave stops.
   Any other value, or none: it runs without security.

``ROS_SECURITY_KEYSTORE``
   The keystore.
   Also the default keystore of ``generate_artifacts``.

``ROS_SECURITY_ENCLAVE_OVERRIDE``
   Enclave used by every node of the process, instead of the one given with ``--enclave``.

``ROS_DOMAIN_ID``
   ``ros2 security`` writes it into the governance and permission files.

``RMW_IMPLEMENTATION``
   The RMW implementation must support DDS-Security.

A node uses the enclave ``/`` (the ``enclaves`` directory itself) when it gets no ``--enclave`` argument.

Keystore layout
---------------

``public/ca.cert.pem``
   Certificate of the keystore CA (``CN=sros2CA``).

``public/identity_ca.cert.pem``
   Link to ``ca.cert.pem``: the CA of the enclave certificates.

``public/permissions_ca.cert.pem``
   Link to ``ca.cert.pem``: the CA of the governance and permission files.

``private/ca.key.pem``
   Private key of the CA.
   Keep it secret.

``private/identity_ca.key.pem``, ``private/permissions_ca.key.pem``
   Links to ``ca.key.pem``.

``enclaves/governance.xml``
   Domain rules for every participant.

``enclaves/governance.p7s``
   ``governance.xml`` signed by the permissions CA.

``enclaves/<name>/cert.pem``
   Certificate of the enclave, with ``CN=<name>``, valid for ten years.

``enclaves/<name>/key.pem``
   Private key of the enclave.

``enclaves/<name>/permissions.xml``
   What the enclave may do, as DDS permissions.

``enclaves/<name>/permissions.p7s``
   ``permissions.xml`` signed by the permissions CA.

``enclaves/<name>/identity_ca.cert.pem``, ``permissions_ca.cert.pem``, ``governance.p7s``
   Links to the public CA certificates and to the governance.

The keys use the ``prime256v1`` curve (SECP256R1), and signatures use SHA-256.

The default governance requires authentication (``allow_unauthenticated_participants`` is false), turns on access control for joining the domain and for every topic, encrypts discovery, liveliness, metadata and data, and signs the RTPS messages.

Policy files
------------

A policy is an XML file with this structure:

.. code-block:: xml

   <policy version="0.2.0">
     <enclaves>
       <enclave path="/talker_listener/talker">
         <profiles>
           <profile ns="/" node="talker">
             <topics publish="ALLOW" subscribe="DENY">
               <topic>chatter</topic>
             </topics>
             <services reply="ALLOW" request="ALLOW">
               <service>~/*</service>
             </services>
             <actions call="ALLOW" execute="ALLOW">
               <action>fibonacci</action>
             </actions>
           </profile>
         </profiles>
       </enclave>
     </enclaves>
   </policy>

``policy``
   Root element; ``version`` must be ``0.2.0``.

``enclave``
   One per enclave; ``path`` is the enclave name.
   It has one ``profiles`` element with one or more ``profile`` elements.

``profile``
   The permissions of one node: ``ns`` is its namespace and ``node`` its name.
   All the profiles of an enclave go into the same permissions file.

``topics``, ``services``, ``actions``
   A list of names with the rule that applies to them.
   Each attribute is ``ALLOW`` or ``DENY``:

   - ``topics``: ``publish`` and ``subscribe``.
   - ``services``: ``reply`` (server) and ``request`` (client).
   - ``actions``: ``execute`` (server) and ``call`` (client).

   A list may have several attributes, and a profile may have several lists.
   ``DENY`` rules always take priority over ``ALLOW`` rules.

``topic``, ``service``, ``action``
   A name, relative to ``ns`` unless it starts with ``/``.
   ``~`` is the node itself (``~/get_parameters`` is ``/talker/get_parameters``), and ``*`` matches any characters.

Anything that isn't allowed is denied.
Policies may use XInclude to share parts; the ``href`` is relative to the policy file.
``create_permission`` and ``generate_artifacts`` validate the policy against ``sros2/policy/schemas/policy.xsd`` and report the first error, for example:

.. code-block:: text

   Element 'topic': This element is not expected. Expected is one of ( topics, services, actions )., line 11

Python API
----------

The commands are thin wrappers around these functions, documented in the API pages:

- ``sros2.keystore.create_keystore(path)``
- ``sros2.keystore.create_enclave(keystore_path, name)``
- ``sros2.keystore.create_permission(keystore_path, name, policy_file_path)``
- ``sros2.keystore.get_enclaves(keystore_path)``
- ``sros2.keystore.is_valid_keystore(path)``
- ``sros2.policy.load_policy(path)`` and ``sros2.policy.dump_policy(policy, stream)``

They raise subclasses of ``sros2.errors.SROS2Error``, such as ``KeystoreExistsError``, ``InvalidEnclaveNameError``, ``EnclaveNotFoundError``, ``PolicyNotFoundError`` and ``InvalidPolicyError``.
