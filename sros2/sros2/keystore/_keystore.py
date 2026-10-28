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
import shutil
import sys

from cryptography import x509

import lxml

from sros2 import _enrollment
from sros2 import _pkcs11
from sros2 import _utilities
import sros2.errors
from sros2.policy import get_transport_default, get_transport_schema


_KS_ENCLAVES = 'enclaves'
_KS_PUBLIC = 'public'
_KS_PRIVATE = 'private'
_KS_POLICIES = 'policies'
_DEFAULT_COMMON_NAME = 'sros2CA'


def create_keystore(
        keystore_path: pathlib.Path,
        *,
        pkcs11: bool = False,
        pin_file: str | None = None,
        module: str | None = None,
        token_label: str | None = None,
        module_env: dict[str, str | None] | None = None,
        external_ca: bool = False,
        trust_bundle: pathlib.Path | None = None,
        intermediate_ca: bool = False,
        csr_out: pathlib.Path | None = None,
        ca_common_name: str = _DEFAULT_COMMON_NAME) -> None:
    """
    Create a keystore with a fresh CA.

    With ``pkcs11=True`` the CA private key is generated on a PKCS#11 token and
    never leaves it; ``module`` and ``token_label`` select the module and token
    (auto-detected when omitted) and are recorded in the keystore so later
    commands reuse them. The token PIN is read from ``pin_file``; without one a
    random PIN is generated into ``<keystore>/private/pkcs11.pin``.

    With ``external_ca=True`` no CA key or self-signed CA certificate is
    created: the keystore receives the directory layout, the unsigned
    governance file and, from ``trust_bundle``, the authenticated CA
    certificates that enrollment responses will be verified against. Enclaves
    are still created with ``create_enclave``; they stay pending until
    ``enrollment --prepare`` / ``--import`` bring their certificates.
    With ``pkcs11`` the token is prepared so that enclave keys can be
    generated locally.

    With ``intermediate_ca=True`` the CA key is created (software or PKCS#11)
    but no self-signed certificate: a CA certificate request is written to
    ``csr_out`` for another CA to sign, and the keystore stays pending until
    ``enrollment --import --ca-cert`` installs the issued certificate and chain.
    ``ca_common_name`` names the CA in the certificate or request.
    """
    if (is_valid_keystore(keystore_path) or is_external_ca_keystore(keystore_path)
            or is_pending_ca_keystore(keystore_path)):
        raise sros2.errors.KeystoreExistsError(keystore_path)
    if intermediate_ca and csr_out is None:
        raise sros2.errors.EnrollmentError(
            'an intermediate CA keystore needs --csr-out to write the certificate request to')

    # A failure half way (wrong trust bundle, token that another PIN unlocks, module
    # not found...) must not leave a directory that later verbs cannot classify.
    pre_existing = keystore_path.exists()
    before = set(keystore_path.iterdir()) if pre_existing else set()
    try:
        _create_keystore(
            keystore_path, pkcs11=pkcs11, pin_file=pin_file, module=module,
            token_label=token_label, module_env=module_env, external_ca=external_ca,
            trust_bundle=trust_bundle, intermediate_ca=intermediate_ca, csr_out=csr_out,
            ca_common_name=ca_common_name)
    except BaseException:
        if not pre_existing:
            shutil.rmtree(keystore_path, ignore_errors=True)
        else:
            for entry in set(keystore_path.iterdir()) - before:
                if entry.is_dir() and not entry.is_symlink():
                    shutil.rmtree(entry, ignore_errors=True)
                else:
                    entry.unlink(missing_ok=True)
        raise


def _create_keystore(
        keystore_path: pathlib.Path,
        *,
        pkcs11: bool,
        pin_file: str | None,
        module: str | None,
        token_label: str | None,
        module_env: dict[str, str | None] | None,
        external_ca: bool,
        trust_bundle: pathlib.Path | None,
        intermediate_ca: bool,
        csr_out: pathlib.Path | None,
        ca_common_name: str) -> None:
    for path in (
            keystore_path,
            keystore_path.joinpath(_KS_PUBLIC),
            keystore_path.joinpath(_KS_PRIVATE),
            keystore_path.joinpath(_KS_ENCLAVES)):
        path.mkdir(parents=True, exist_ok=True)

    if external_ca:
        if trust_bundle is None:
            raise sros2.errors.EnrollmentError(
                'an external CA keystore needs the CA certificates to trust; pass --trust-bundle')
        _enrollment.install_trust_bundle(keystore_path, trust_bundle)
        if pkcs11:
            setup_pkcs11(keystore_path, pin_file=pin_file, module=module,
                         token_label=token_label, module_env=module_env)
        gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.xml')
        if not gov_path.is_file():
            _create_governance_file(gov_path, _utilities.domain_id())
        # governance.p7s arrives, signed, in the first enrollment response
        return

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

    subject_name = x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, ca_common_name)])

    # Create new CA if one doesn't already exist
    if not all(x.is_file() for x in required_files):
        if pkcs11:
            config, pin = setup_pkcs11(
                keystore_path, pin_file=pin_file, module=module, token_label=token_label,
                module_env=module_env)
            key = _create_ca_key_pkcs11(config, keystore_path, pin, keystore_ca_key_path)
        else:
            key = _create_ca_key(keystore_ca_key_path, keystore_path)

        for path in (keystore_permissions_ca_key_path, keystore_identity_ca_key_path):
            _utilities.create_symlink(src=pathlib.Path('ca.key.pem'), dst=path)

        if intermediate_ca:
            # No certificate yet: ask another CA to issue one (see enrollment --import --ca-cert)
            assert csr_out is not None
            _enrollment.write_ca_request(keystore_path, key, subject_name, csr_out)
            gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.xml')
            if not gov_path.is_file():
                _create_governance_file(gov_path, _utilities.domain_id())
            return

        cert = _utilities.build_cert(subject_name, key.public_key(), ca=True, ca_key=key)
        _utilities.write_cert(cert, keystore_ca_cert_path)
        _complete_ca(keystore_path)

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


_NOT_A_KEYSTORE = (
    'it holds neither a CA, trust anchors nor a pending CA request; either the path is wrong '
    'or create_keystore did not complete for it')


def keystore_kind(path: pathlib.Path) -> str | None:
    """
    Classify a keystore directory.

    Returns ``'ca'`` for a keystore with its own CA key and certificate,
    ``'external_ca'`` for one created with ``--external-ca`` (trust anchors,
    no CA key), ``'pending_ca'`` for one created with ``--intermediate-ca``
    that has not imported its CA certificate yet, and ``None`` for anything
    else.
    """
    if is_valid_keystore(path):
        return 'ca'
    if is_external_ca_keystore(path):
        return 'external_ca'
    if is_pending_ca_keystore(path):
        return 'pending_ca'
    return None


def require_ca_keystore(path: pathlib.Path) -> None:
    """Raise unless the keystore can sign with its own CA, explaining what it is otherwise."""
    kind = keystore_kind(path)
    if kind == 'ca':
        return
    if kind == 'external_ca':
        raise sros2.errors.InvalidKeystoreError(
            path, 'it was created with --external-ca and holds no CA key, so it cannot sign; '
            'enclaves created there with create_enclave get their certificates through '
            'enrollment --prepare, enrollment --sign on the CA machine and enrollment --import')
    if kind == 'pending_ca':
        raise sros2.errors.InvalidKeystoreError(
            path, 'it was created with --intermediate-ca and has no CA certificate yet; have '
            'public/ca.csr signed and run enrollment --import --ca-cert first')
    raise sros2.errors.InvalidKeystoreError(path, _NOT_A_KEYSTORE)


def require_external_ca_keystore(path: pathlib.Path) -> None:
    """Raise unless the keystore is an external-CA keystore, explaining what it is otherwise."""
    kind = keystore_kind(path)
    if kind == 'external_ca':
        return
    if kind == 'ca':
        raise sros2.errors.InvalidKeystoreError(
            path, 'it has its own CA, so create_enclave already issues certificates there; '
            'enrollment is for a keystore created with --external-ca --trust-bundle')
    if kind == 'pending_ca':
        raise sros2.errors.InvalidKeystoreError(
            path, 'it is an intermediate CA keystore waiting for its certificate; run '
            'enrollment --import --ca-cert, then it signs enrollments with enrollment --sign')
    raise sros2.errors.InvalidKeystoreError(path, _NOT_A_KEYSTORE)


def is_pending_ca_keystore(path: pathlib.Path) -> bool:
    """Return whether the keystore has a CA key and request but no CA certificate yet."""
    return (
        path.joinpath(_KS_PRIVATE, 'ca.key.pem').is_file() and
        path.joinpath(_KS_PUBLIC, _enrollment.CA_CSR_FILE).is_file() and
        not path.joinpath(_KS_PUBLIC, 'ca.cert.pem').exists()
    )


def import_ca_certificate(
        keystore_path: pathlib.Path,
        cert_path: pathlib.Path,
        chain_paths: list[pathlib.Path] | None = None) -> None:
    """
    Complete a keystore created with ``intermediate_ca=True``.

    Validates and installs the issued CA certificate with its chain (see
    ``sros2._enrollment.import_ca_certificate``), links the identity and
    permissions CA roles to it and signs the governance file, after which the
    keystore is a valid CA keystore for ``create_enclave`` and
    ``enrollment --sign``.
    """
    # _enrollment.import_ca_certificate distinguishes "no CA key" from "already has a cert"
    _enrollment.import_ca_certificate(keystore_path, cert_path, list(chain_paths or []))
    _complete_ca(keystore_path)
    gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.xml')
    if not gov_path.is_file():
        _create_governance_file(gov_path, _utilities.domain_id())
    signed_gov_path = keystore_path.joinpath(_KS_ENCLAVES, 'governance.p7s')
    if not signed_gov_path.is_file():
        _utilities.create_smime_signed_file(
            keystore_path.joinpath(_KS_PUBLIC, 'permissions_ca.cert.pem'),
            keystore_path.joinpath(_KS_PRIVATE, 'permissions_ca.key.pem'),
            gov_path,
            signed_gov_path)


def _complete_ca(keystore_path: pathlib.Path) -> None:
    """Point both CA roles at ca.cert.pem once it exists."""
    for name in ('permissions_ca.cert.pem', 'identity_ca.cert.pem'):
        _utilities.create_symlink(
            src=pathlib.Path('ca.cert.pem'), dst=keystore_path.joinpath(_KS_PUBLIC, name))


def is_external_ca_keystore(path: pathlib.Path) -> bool:
    """Return whether the keystore holds trust anchors and governance but no CA private key."""
    return (
        path.joinpath(_KS_PUBLIC, 'permissions_ca.cert.pem').is_file() and
        path.joinpath(_KS_PUBLIC, 'identity_ca.cert.pem').is_file() and
        not path.joinpath(_KS_PRIVATE, 'identity_ca.key.pem').exists() and
        path.joinpath(_KS_ENCLAVES, 'governance.xml').is_file()
    )


def get_keystore_enclaves_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_ENCLAVES)


def get_keystore_public_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_PUBLIC)


def get_keystore_private_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    return keystore_path.joinpath(_KS_PRIVATE)


def get_keystore_policies_dir(keystore_path: pathlib.Path) -> pathlib.Path:
    """
    Approved SROS2 policy files (``*.policy.xml``) applied when enrolling enclaves.

    Created on first use by ``enrollment --sign``; absent in keystores that never
    act as an enrollment CA, so the upstream keystore layout is unchanged.
    """
    return keystore_path.joinpath(_KS_POLICIES)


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
    if not _pkcs11.has_pin_file(keystore_path, pin_file) and _pkcs11.token_exists(
            config, keystore_path):
        # Generating a PIN here would only produce a failed login against someone
        # else's token (and, on a TPM, count towards its dictionary-attack lockout)
        raise sros2.errors.Pkcs11Error(
            f"token '{config.token_label}' already exists in {config.module} but this keystore "
            "has no PIN for it. Pass --pin-file with that token's PIN (for a token created by "
            'another SROS2 keystore on this machine, its private/pkcs11.pin), or choose a '
            'different --token-label for this keystore. No PIN was tried')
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


def configure_pkcs11_signing(
        keystore_path: pathlib.Path,
        *,
        pin_file: str | None = None,
        module: str | None = None,
        module_env: dict[str, str | None] | None = None) -> _pkcs11.Pkcs11Config:
    """
    Make sure a CA keystore can sign with its PKCS#11 keys on this machine.

    Used by ``enrollment --sign`` with PKCS#11 options: the CA keys must
    already live on a token (``private/ca.key.p11``), otherwise this raises.
    ``module``, ``pin_file`` and ``module_env`` update where this machine
    finds the module and the PIN (recorded in ``pkcs11.json``; a moved PIN
    file rewrites ``pin-source`` in every ``key.p11``), and the PIN is checked
    to unlock the token. Nothing is generated: no token, no key, no PIN.
    """
    ca_uri_path = keystore_path.joinpath(_KS_PRIVATE, 'ca.key.p11')
    if not ca_uri_path.is_file():
        raise sros2.errors.Pkcs11Error(
            f"the CA keys of '{keystore_path}' are software keys (no private/ca.key.p11); "
            '--pkcs11 asks for signing on a token, which this keystore cannot do')
    token_label = _pkcs11.parse_uri(ca_uri_path.read_text().strip()).get('token')
    config = _pkcs11.Pkcs11Config.resolve(
        keystore_path, module=module, token_label=token_label, module_env=module_env)
    if not _pkcs11.has_pin_file(keystore_path, pin_file):
        raise sros2.errors.Pkcs11Error(
            f"no PIN file for the CA token of '{keystore_path}'; pass --pin-file with the "
            'PIN of that token (nothing is generated when signing)')
    pin, pin_path = _pkcs11.resolve_pin(keystore_path, pin_file)
    if config.pin_file not in (None, str(pin_path)):
        rewritten = _pkcs11.rewrite_pin_source(keystore_path, pin_path)
        print(f'PIN file is now {pin_path}; updated pin-source in {rewritten} key.p11 file(s)',
              file=sys.stderr)
    config.pin_file = str(pin_path)
    if not _pkcs11.token_exists(config, keystore_path):
        raise sros2.errors.Pkcs11Error(
            f"token '{config.token_label}' holding the CA keys of '{keystore_path}' is not "
            f'present in {config.module}; check --module and the module configuration')
    try:
        with _pkcs11.Session(config, keystore_path, pin):
            pass
    except sros2.errors.Pkcs11Error as e:
        raise sros2.errors.Pkcs11Error(
            f"the PIN in {pin_path} does not unlock token '{config.token_label}' ({e})") from e
    config.save(keystore_path)
    config.write_env_file(keystore_path)
    return config


def _create_ca_key_pkcs11(config, keystore_path, pin, ca_key_out_path):
    label = f'{keystore_path.resolve().name}/ca'
    key = _pkcs11.generate_key(config, keystore_path, pin, label, pin_file=config.pin_file)
    _utilities.write_pkcs11_key(key, ca_key_out_path)
    return key


def _create_ca_key(ca_key_out_path: pathlib.Path, keystore_path: pathlib.Path | None = None):
    private_key = _utilities.generate_private_key(keystore_path)
    _utilities.write_key(private_key, ca_key_out_path)
    return private_key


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
