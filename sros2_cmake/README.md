# Security Helper
Add authentication, cryptography, and access control security keys using a cmake macro.
The macro will generate the secure root directory if it does not exists, then create authentication and cryptography keys.

In package.xml add:  
`<depend>sros2_cmake</depend>`  
In CMakeLists add:  
`find_package(sros2_cmake REQUIRED)`  
`sros2_generate_artifacts(ENCLAVES <enclave_name>)`  
at the end of the file, after `ament_package()`, and build with `--cmake-args -DSECURITY=ON`.
The keystore is generated when CMake configures the package.

Macro definition:  
```
    # sros2_generate_artifacts(ENCLAVES <enclave_1> <enclave_2>...<enclave_n>)

    # ENCLAVES (macro multi-arg) takes the enclaves names for which keys will be generated
    #   Executables can use a different or the same enclaves.
    #   All nodes in the same process use the same enclave.
    # SECURITY (cmake arg) if not define or OFF, will not generate key/keystores
    #   (the macro then calls return(), so call it last in CMakeLists.txt)
    # ROS_SECURITY_KEYSTORE (env variable) the location of the keystore
    #   (default: <install prefix>/ros2_security/keystore)
    # POLICY_FILE (cmake arg) if defined, will generate security artifacts for each enclave defined in the policy file.
    #   A relative path is relative to the calling CMakeLists.txt; a missing file is an error.
```

See the [sros2_cmake documentation](https://docs.ros.org/en/rolling/p/sros2_cmake/) for a complete example.
