# Copyright 2020 Canonical Ltd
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
import sys

from cryptography import x509

import lxml

from sros2 import _pkcs11
from sros2 import _utilities
import sros2.errors
from sros2.policy import get_transport_default, get_transport_schema


_KS_ENCLAVES = 'enclaves'
_KS_PUBLIC = 'public'
_KS_PRIVATE = 'private'
_DEFAULT_COMMON_NAME = 'sros2CA'


def create_keystore(
        keystore_path: pathlib.Path,
        *,
        pkcs11: bool = False,
        pin_file: str | None = None,
        module: str | None = None,
        token_label: str | None = None,
        module_env: dict[str, str | None] | None = None) -> None:
    """
    Create a keystore with a fresh CA.

    With ``pkcs11=True`` the CA private key is generated on a PKCS#11 token and
    never leaves it; ``module`` and ``token_label`` select the module and token
    (auto-detected when omitted) and are recorded in the keystore so later
    commands reuse them. The token PIN is read from ``pin_file``; without one a
    random PIN is generated into ``<keystore>/private/pkcs11.pin``.
    """
    if is_valid_keystore(keystore_path):
        raise sros2.errors.KeystoreExistsError(keystore_path)

    for path in (
            keystore_path,
            keystore_path.joinpath(_KS_PUBLIC),
            keystore_path.joinpath(_KS_PRIVATE),
            keystore_path.joinpath(_KS_ENCLAVES)):
        path.mkdir(parents=True, exist_ok=True)

    keystore_ca_cert_path = keystore_path.joinpath(_KS_PUBLIC, 'ca.cert.pem')
    keystore_ca_key_path = keystore_path.joinpath(_KS_PRIVATE, 'ca.key.pem')

    keystore_permissions_ca_cert_path = keystore_path.joinpath(
        _KS_PUBLIC, 'permissions_ca.cert.pem')
    keystore_permissions_ca_key_path = keystore_path.joinpath(
        _KS_PRIVATE, 'permissions_ca.key.pem')

    keystore_identity_ca_cert_path = keystore_path.joinpath(
        _KS_PUBLIC, 'identity_ca.cert.pem')
    keystore_identity_ca_key_path = keystore_path.joinpath(
        _KS_PRIVATE, 'identity_ca.key.pem')

    required_files = (
        keystore_permissions_ca_cert_path,
        keystore_permissions_ca_key_path,
        keystore_identity_ca_cert_path,
        keystore_identity_ca_key_path,
    )

    # Create new CA if one doesn't already exist
    if not all(x.is_file() for x in required_files):
        if pkcs11:
            config, pin = setup_pkcs11(
                keystore_path, pin_file=pin_file, module=module, token_label=token_label,
                module_env=module_env)
            _create_ca_key_cert_pkcs11(
                config, keystore_path, pin, keystore_ca_key_path, keystore_ca_cert_path)
        else:
            _create_ca_key_cert(keystore_ca_key_path, keystore_ca_cert_path, keystore_path)

        for path in (keystore_permissions_ca_cert_path, keystore_identity_ca_cert_path):
            _utilities.create_symlink(src=pathlib.Path('ca.cert.pem'), dst=path)

        for path in (keystore_permissions_ca_key_path, keystore_identity_ca_key_path):
            _utilities.create_symlink(src=pathlib.Path('ca.key.pem'), dst=path)

    # Create governance file if it doesn't already exist
    gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.xml')
    if not gov_path.is_file():
        _create_governance_file(gov_path, _utilities.domain_id())

    # Sign governance file if it hasn't already been signed
    signed_gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.p7s')
    if not signed_gov_path.is_file():
        _utilities.create_smime_signed_file(
            keystore_permissions_ca_cert_path,
            keystore_permissions_ca_key_path,
            gov_path,
            signed_gov_path)


def is_valid_keystore(path: pathlib.Path) -> bool:
    return (
        path.joinpath(_KS_PUBLIC, 'permissions_ca.cert.pem').is_file() and
        path.joinpath(_KS_PUBLIC, 'identity_ca.cert.pem').is_file() and
        path.joinpath(_KS_PRIVATE, 'permissions_ca.key.pem').is_file() and
        path.joinpath(_KS_PRIVATE, 'identity_ca.key.pem').is_file() and
        path.joinpath(_KS_ENCLAVES, 'governance.p7s').is_file()
    )


def get_keystore_enclaves_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_ENCLAVES)


def get_keystore_public_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_PUBLIC)


def get_keystore_private_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_PRIVATE)


def setup_pkcs11(
        keystore_path: pathlib.Path,
        *,
        pin_file: str | None = None,
        module: str | None = None,
        token_label: str | None = None,
        module_env: dict[str, str | None] | None = None
        ) -> tuple[_pkcs11.Pkcs11Config, str]:
    """
    Select the PKCS#11 module/token for a keystore, record it and make sure the token exists.

    Returns the configuration and the user PIN. The PIN comes from ``pin_file``,
    ``$SROS2_PKCS11_PIN_FILE`` or the file recorded in ``pkcs11.json``; when
    none exists a random one is generated into ``<keystore>/private/pkcs11.pin``.
    Idempotent: an existing ``pkcs11.json``, PIN file and token are reused.
    """
    config = _pkcs11.Pkcs11Config.resolve(
        keystore_path, module=module, token_label=token_label, module_env=module_env)
    first_time = _pkcs11.Pkcs11Config.load(keystore_path) is None
    if first_time and config.auto_detected:
        print(f'Using PKCS#11 module {config.module} (auto-detected; pass --module to '
              'choose another one)', file=sys.stderr)
    pin, pin_path = _pkcs11.resolve_pin(keystore_path, pin_file, create=True)
    if config.pin_file not in (None, str(pin_path)):
        # The PIN file moved: keep the runtime URIs pointing at the right place
        rewritten = _pkcs11.rewrite_pin_source(keystore_path, pin_path)
        print(f'PIN file is now {pin_path}; updated pin-source in {rewritten} key.p11 file(s)',
              file=sys.stderr)
    config.pin_file = str(pin_path)
    config.save(keystore_path)
    env_file = config.write_env_file(keystore_path)
    if first_time:
        # The middleware loads the module itself and needs the same settings
        print(f'Before running nodes with this keystore: source {env_file}', file=sys.stderr)
    created = _pkcs11.initialize_token(config, keystore_path, pin)
    if not created:
        # The token predates this keystore (another keystore on the same module, or
        # a token set up with the module's own tools): make sure our PIN unlocks it
        try:
            with _pkcs11.Session(config, keystore_path, pin):
                pass
        except sros2.errors.Pkcs11Error as e:
            raise sros2.errors.Pkcs11Error(
                f"token '{config.token_label}' already exists in {config.module} and the PIN "
                f'in {pin_path} does not unlock it ({e}). Pass --pin-file with the PIN of '
                'that token, or choose a different --token-label for this keystore') from e
    return config, pin


def _create_ca_key_cert_pkcs11(config, keystore_path, pin, ca_key_out_path, ca_cert_out_path):
    label = f'{keystore_path.resolve().name}/ca'
    key = _pkcs11.generate_key(config, keystore_path, pin, label, pin_file=config.pin_file)
    _utilities.write_pkcs11_key(key, ca_key_out_path)

    subject_name = x509.Name([
        x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, _DEFAULT_COMMON_NAME)])
    cert = _utilities.build_cert(subject_name, key.public_key(), ca=True, ca_key=key)
    _utilities.write_cert(cert, ca_cert_out_path)


def _create_ca_key_cert(
        ca_key_out_path: pathlib.Path,
        ca_cert_out_path: pathlib.Path,
        keystore_path: pathlib.Path | None = None):
    cert, private_key = _utilities.build_key_and_cert(
        x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, _DEFAULT_COMMON_NAME)]),
        ca=True, keystore_path=keystore_path)

    _utilities.write_key(private_key, ca_key_out_path)
    _utilities.write_cert(cert, ca_cert_out_path)


def _create_governance_file(path: pathlib.Path, domain_id: str):
    # for this application we are only looking to authenticate and encrypt;
    # we do not need/want access control at this point.
    governance_xml_path = get_transport_default('dds', 'governance.xml')
    governance_xml = lxml.etree.parse(str(governance_xml_path))

    governance_xsd_path = get_transport_schema('dds', 'governance.xsd')
    governance_xsd = lxml.etree.XMLSchema(lxml.etree.parse(str(governance_xsd_path)))

    domain_id_elements = governance_xml.findall(
        'domain_access_rules/domain_rule/domains/id')
    for domain_id_element in domain_id_elements:
        domain_id_element.text = domain_id

    try:
        governance_xsd.assertValid(governance_xml)
    except lxml.etree.DocumentInvalid as e:
        raise sros2.errors.InvalidGovernanceXMLError(e) from e

    path.write_bytes(lxml.etree.tostring(governance_xml, pretty_print=True))
