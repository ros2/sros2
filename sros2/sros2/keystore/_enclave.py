# Copyright 2019-2020 Canonical Ltd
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

import os
import pathlib

from cryptography import x509
from cryptography.hazmat.primitives import serialization

from rclpy.exceptions import InvalidNamespaceException
from rclpy.validate_namespace import validate_namespace

from sros2 import _pkcs11
from sros2 import _utilities
from sros2.api import _policy
import sros2.errors
from sros2.policy import get_policy_default

from . import _keystore, _permission


def create_enclave(
        keystore_path: pathlib.Path,
        identity: str,
        *,
        pkcs11: bool = False,
        pin_file: str | None = None,
        module: str | None = None,
        token_label: str | None = None,
        module_env: dict[str, str | None] | None = None) -> None:
    """
    Create an enclave in the keystore.

    With ``pkcs11=True`` the enclave's private key is generated on a PKCS#11
    token (the one recorded in the keystore unless ``module``/``token_label``
    override it) and ``key.p11`` holds the PKCS#11 URI the middleware loads at
    runtime. The certificate is issued by the keystore's identity CA, which may
    itself be a software key or a PKCS#11 key.
    """
    if not _keystore.is_valid_keystore(keystore_path):
        raise sros2.errors.InvalidKeystoreError(keystore_path)

    if not _is_enclave_name_valid(identity):
        raise sros2.errors.InvalidEnclaveNameError(identity)

    relative_path = os.path.normpath(identity.lstrip('/'))
    key_dir = _keystore.get_keystore_enclaves_dir(keystore_path).joinpath(relative_path)
    key_dir.mkdir(parents=True, exist_ok=True)

    # symlink the CA cert in there
    public_certs = ['identity_ca.cert.pem', 'permissions_ca.cert.pem']
    for public_cert in public_certs:
        dst = key_dir.joinpath(public_cert)
        keystore_ca_cert_path = _keystore.get_keystore_public_dir(
            keystore_path).joinpath(public_cert)
        relativepath = pathlib.Path(
            os.path.relpath(keystore_ca_cert_path, key_dir))
        _utilities.create_symlink(src=relativepath, dst=dst)

    # symlink the governance file in there
    keystore_governance_path = _keystore.get_keystore_enclaves_dir(
        keystore_path).joinpath('governance.p7s')
    dest_governance_path = key_dir.joinpath('governance.p7s')
    relativepath = pathlib.Path(
        os.path.relpath(keystore_governance_path, key_dir))
    _utilities.create_symlink(src=relativepath, dst=dest_governance_path)

    keystore_identity_ca_cert_path = _keystore.get_keystore_public_dir(
        keystore_path).joinpath('identity_ca.cert.pem')
    keystore_identity_ca_key_path = _keystore.get_keystore_private_dir(
        keystore_path).joinpath('identity_ca.key.pem')

    # Only create certs/keys if they don't already exist
    cert_path = key_dir.joinpath('cert.pem')
    key_path = key_dir.joinpath('key.pem')
    if not cert_path.is_file() or not key_path.is_file():
        if pkcs11:
            config, pin = _keystore.setup_pkcs11(
                keystore_path, pin_file=pin_file, module=module, token_label=token_label,
                module_env=module_env)
            _create_pkcs11_key_and_cert(
                config,
                keystore_path,
                pin,
                keystore_identity_ca_cert_path,
                keystore_identity_ca_key_path,
                identity,
                key_dir
            )
        else:
            _create_key_and_cert(
                keystore_identity_ca_cert_path,
                keystore_identity_ca_key_path,
                identity,
                cert_path,
                key_path,
                keystore_path=keystore_path
            )

    # create a wildcard permissions file for this node which can be overridden
    # later using a policy if desired
    policy_file_path = get_policy_default('policy.xml')
    policy_element = _policy.get_policy('/', policy_file_path)
    enclave_element = policy_element.find('enclaves/enclave')
    enclave_element.attrib['path'] = identity

    permissions_path = key_dir.joinpath('permissions.xml')
    _permission.create_permission_file(permissions_path, _utilities.domain_id(), policy_element)

    signed_permissions_path = key_dir.joinpath('permissions.p7s')
    keystore_permissions_ca_cert_path = _keystore.get_keystore_public_dir(
        keystore_path).joinpath('permissions_ca.cert.pem')
    keystore_permissions_ca_key_path = _keystore.get_keystore_private_dir(
        keystore_path).joinpath('permissions_ca.key.pem')
    _utilities.create_smime_signed_file(
        keystore_permissions_ca_cert_path,
        keystore_permissions_ca_key_path,
        permissions_path,
        signed_permissions_path
    )


def get_enclaves(keystore_path: pathlib.Path) -> set[str]:
    if not _keystore.is_valid_keystore(keystore_path):
        raise sros2.errors.InvalidKeystoreError(keystore_path)

    enclaves_path = _keystore.get_keystore_enclaves_dir(keystore_path)
    enclaves: set[str] = set()
    if enclaves_path.is_dir():
        key_file_paths = enclaves_path.glob('**/key.pem')

        for key_file_path in key_file_paths:
            enclaves.add(f'/{key_file_path.parent.relative_to(enclaves_path).as_posix()}')

    return enclaves


def _is_enclave_name_valid(name: str) -> bool:
    # TODO(ivanpauno): Use validate_enclave_name when it's propagated to `rclpy`.
    #   This is not to bad for the moment.
    #   Related with https://github.com/ros2/rclpy/issues/528.
    try:
        return validate_namespace(name)
    except InvalidNamespaceException as e:
        print(e)
        return False


def _create_key_and_cert(
        keystore_ca_cert_path: pathlib.Path,
        keystore_ca_key_path: pathlib.Path,
        identity: str,
        cert_path: pathlib.Path,
        key_path: pathlib.Path,
        keystore_path: pathlib.Path | None = None):
    # Load the CA cert and key from disk; the CA key may be a PKCS#11 reference
    ca_cert = _utilities.load_cert(keystore_ca_cert_path)
    ca_key = _utilities.load_private_key(keystore_ca_key_path)

    cert, private_key = _utilities.build_key_and_cert(
        x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, identity)]),
        issuer_name=ca_cert.subject,
        ca_key=ca_key,
        keystore_path=keystore_path)

    _utilities.write_key(private_key, key_path)
    _utilities.write_cert(cert, cert_path)


def _enclave_key_label(keystore_path: pathlib.Path, identity: str) -> str:
    # Unique per keystore and enclave so that enclaves sharing a leaf name
    # (e.g. /a/talker and /b/talker) never collide on the token.
    return f"{keystore_path.resolve().name}/{identity.strip('/')}"


def _create_pkcs11_key_and_cert(
        config: _pkcs11.Pkcs11Config,
        keystore_path: pathlib.Path,
        pin: str,
        keystore_ca_cert_path: pathlib.Path,
        keystore_ca_key_path: pathlib.Path,
        identity: str,
        key_dir: pathlib.Path):
    subject_name = x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, identity)])

    key = _pkcs11.generate_key(
        config, keystore_path, pin, _enclave_key_label(keystore_path, identity),
        pin_file=config.pin_file)
    _utilities.write_pkcs11_key(key, key_dir.joinpath('key.pem'))
    _utilities.write_public_key(key.public_key(), key_dir.joinpath('public_key.pem'))

    # The CSR is signed on the token: it proves possession of the hardware key
    csr = _utilities.create_csr(key, subject_name, key.public_key())
    key_dir.joinpath('req.csr').write_bytes(csr.public_bytes(serialization.Encoding.PEM))

    # The identity CA may be a software key or live on a token as well
    ca_cert = _utilities.load_cert(keystore_ca_cert_path)
    ca_key = _utilities.load_private_key(keystore_ca_key_path)
    cert = _utilities.build_cert(
        subject_name, key.public_key(), ca_key=ca_key, issuer_name=ca_cert.subject)
    _utilities.write_cert(cert, key_dir.joinpath('cert.pem'))
