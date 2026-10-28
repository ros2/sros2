# Copyright 2016-2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import pathlib

from sros2 import _utilities, keystore
from sros2.policy import load_policy

from . import _policy


def generate_artifacts(
    keystore_path: pathlib.Path | None,
    identity_names: list[str],
    policy_files: list[pathlib.Path],
    *,
    pkcs11: bool = False,
    pin_file: str | None = None,
    module: str | None = None,
    token_label: str | None = None,
    module_env: dict[str, str | None] | None = None
) -> None:
    if keystore_path is None:
        keystore_path = _utilities.get_keystore_path_from_env()
    kind = keystore.keystore_kind(keystore_path)
    if kind in ('external_ca', 'pending_ca'):
        # Never silently create a new keystore over one that is only missing its CA
        keystore.require_ca_keystore(keystore_path)
    if kind is None:
        print(f'{keystore_path} is not a valid keystore, creating new keystore')
        keystore.create_keystore(
            keystore_path, pkcs11=pkcs11, pin_file=pin_file, module=module,
            token_label=token_label, module_env=module_env)

    # Create enclaves for all provided identities
    for identity in identity_names:
        keystore.create_enclave(
            keystore_path, identity,
            pkcs11=pkcs11, pin_file=pin_file, module=module, token_label=token_label,
            module_env=module_env)
    for policy_file in policy_files:
        # FIXME load_policy should raise something else
        # than RuntimeError and it should be caught here
        policy_tree = load_policy(policy_file)
        enclaves_element = policy_tree.find('enclaves')
        for enclave in enclaves_element:
            identity_name = enclave.get('path')
            if identity_name not in identity_names:
                keystore.create_enclave(
                    keystore_path, identity_name,
                    pkcs11=pkcs11, pin_file=pin_file, module=module, token_label=token_label,
                    module_env=module_env)
            policy_element = _policy.get_policy_from_tree(identity_name, policy_tree)
            keystore._permission.create_permissions_from_policy_element(
                keystore_path, identity_name, policy_element)
