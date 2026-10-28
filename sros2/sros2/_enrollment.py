# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""
Enclave enrollment with a CA that lives on another machine.

The target device never holds CA private keys. It creates the enclave key
(software or PKCS#11), signs a CSR with it and packages every document that
needs a CA signature into **one request bundle**. The CA machine validates the
bundle, issues the certificate, signs the policies and returns **one response
bundle**. The device verifies the complete response against the trust anchors
that were installed when its keystore was created and only then activates the
enclave. Partial, mismatched or rejected results leave the enclave pending.

Bundles are zip files. A request contains ``manifest.json``, ``req.csr`` and
``governance.xml``; a response contains ``manifest.json``, ``cert.pem``,
``identity_ca.cert.pem``, ``permissions_ca.cert.pem``, ``permissions.xml``,
``permissions.p7s`` and ``governance.p7s``. No private key, PIN, PKCS#11 URI,
token store or module configuration is ever placed in a bundle.

Permissions are decided on the CA machine, never requested by the device: the
CA keystore keeps its approved SROS2 policies in ``<ca_keystore>/policies/``
and the enclave's grants are derived from the policy that names its identity,
or from the default wildcard policy when none does.
"""

import datetime
import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import tempfile
import uuid
import zipfile

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec

from lxml import etree

from sros2 import _utilities
import sros2.errors

FORMAT_VERSION = 1
MANIFEST = 'manifest.json'
PENDING_DIR = '.enrollment'
PENDING_SUFFIX = '.pending'
TRUST_ANCHORS = ('identity_ca.cert.pem', 'permissions_ca.cert.pem')
TRUST_ANCHORS_FILE = 'trust_anchors.pem'
CA_CSR_FILE = 'ca.csr'

# Documents the device sends for CA signing and the artifacts it expects back
REQUEST_FILES = ('req.csr', 'governance.xml')
POLICIES_DIR = 'policies'
POLICY_GLOB = '*.policy.xml'
RESPONSE_FILES = ('cert.pem', 'permissions.p7s', 'governance.p7s') + TRUST_ANCHORS


def _sha256(data: bytes) -> str:
    return 'sha256:' + hashlib.sha256(data).hexdigest()


def _utcnow() -> str:
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')


def _cert_fingerprint(cert: x509.Certificate) -> str:
    return 'sha256:' + cert.fingerprint(hashes.SHA256()).hex()


def _spki_fingerprint(public_key) -> str:
    return _sha256(public_key.public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo))


def pending_dir(keystore_path: pathlib.Path, identity: str) -> pathlib.Path:
    """Enrollment state for an identity, kept outside the enclave directory the runtime reads."""
    relative = os.path.normpath(identity.lstrip('/'))
    return pathlib.Path(keystore_path) / PENDING_DIR / relative


def is_pending(keystore_path: pathlib.Path, identity: str) -> bool:
    return (pending_dir(keystore_path, identity) / MANIFEST).is_file()


def write_request(
        keystore_path: pathlib.Path,
        identity: str,
        enclave_dir: pathlib.Path,
        request_out: pathlib.Path,
        *,
        public_key,
        pkcs11: bool) -> dict:
    """
    Package the CSR and governance of a pending enclave into ``request_out``.

    ``enclave_dir`` must already hold ``req.csr``; the keystore's unsigned
    ``governance.xml`` is included so that the same CA exchange signs every
    document the enclave needs. The manifest is also stored under
    ``<keystore>/.enrollment/<identity>/`` as the pending state that
    ``import_response`` later correlates with.
    """
    governance_path = pathlib.Path(keystore_path) / 'enclaves' / 'governance.xml'
    sources = {
        'req.csr': enclave_dir / 'req.csr',
        'governance.xml': governance_path,
    }
    for name, path in sources.items():
        if not path.is_file():
            raise sros2.errors.EnrollmentError(f"{name} is missing for '{identity}' ({path})")

    with open(sources['req.csr'], 'rb') as f:
        csr = x509.load_pem_x509_csr(f.read())
    if not csr.is_signature_valid:
        raise sros2.errors.EnrollmentError(f"the CSR for '{identity}' is not signed by its key")
    if csr.public_key() != public_key:
        raise sros2.errors.EnrollmentError(f"the CSR for '{identity}' does not match its key")

    state = pending_dir(keystore_path, identity)
    state.mkdir(parents=True, exist_ok=True)
    existing = state / MANIFEST
    if existing.is_file():
        # A retry reuses the request ID so the CA can reconcile instead of re-issuing
        with open(existing) as f:
            request_id = json.load(f)['request_id']
    else:
        request_id = str(uuid.uuid4())

    manifest = {
        'format': FORMAT_VERSION,
        'kind': 'sros2-enrollment-request',
        'request_id': request_id,
        'identity': identity,
        'created': _utcnow(),
        'key_type': 'pkcs11' if pkcs11 else 'software',
        'public_key_fingerprint': _spki_fingerprint(public_key),
        'inputs': {name: _sha256(path.read_bytes()) for name, path in sources.items()},
    }
    with open(existing, 'w') as f:
        json.dump(manifest, f, indent=2)
        f.write('\n')

    request_out = pathlib.Path(request_out)
    request_out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(request_out, 'w', zipfile.ZIP_DEFLATED) as bundle:
        bundle.writestr(MANIFEST, json.dumps(manifest, indent=2) + '\n')
        for name, path in sources.items():
            bundle.write(path, name)
    return manifest


def _read_bundle(path: pathlib.Path, expected_kind: str, required: tuple
                 ) -> tuple[dict, dict[str, bytes]]:
    """Open a bundle and return its manifest and its files, after checking integrity."""
    path = pathlib.Path(path)
    if not zipfile.is_zipfile(path):
        raise sros2.errors.EnrollmentError(f"'{path}' is not an enrollment bundle")
    with zipfile.ZipFile(path) as bundle:
        names = set(bundle.namelist())
        missing = {MANIFEST, *required} - names
        if missing:
            raise sros2.errors.EnrollmentError(
                f"'{path}' is incomplete, missing: {', '.join(sorted(missing))}")
        files = {name: bundle.read(name) for name in names}
    try:
        manifest = json.loads(files[MANIFEST])
    except ValueError as e:
        raise sros2.errors.EnrollmentError(f"'{path}' has an unreadable manifest") from e
    if manifest.get('kind') != expected_kind or manifest.get('format') != FORMAT_VERSION:
        raise sros2.errors.EnrollmentError(
            f"'{path}' is not a {expected_kind} bundle of format {FORMAT_VERSION}")
    for name, digest in manifest.get('inputs', {}).items():
        if name in files and _sha256(files[name]) != digest:
            raise sros2.errors.EnrollmentError(f"'{name}' in '{path}' does not match its manifest")
    return manifest, files


def _authorize_identity(identity: str, allowed: list[str] | None) -> None:
    if allowed is not None and identity not in allowed:
        raise sros2.errors.EnrollmentError(
            f"identity '{identity}' is not authorized for enrollment by this CA")


def policies_dir(ca_keystore_path: pathlib.Path) -> pathlib.Path:
    return pathlib.Path(ca_keystore_path) / POLICIES_DIR


def find_policy(ca_keystore_path: pathlib.Path, identity: str) -> pathlib.Path | None:
    """
    Return the policy file under ``<ca_keystore>/policies/`` that defines ``identity``.

    Files are matched by ``*.policy.xml`` and searched in sorted order. Two
    files defining the same identity is a configuration error and is reported
    rather than resolved silently.
    """
    from sros2.policy import load_policy

    matches = []
    directory = policies_dir(ca_keystore_path)
    # Created on first use so the operator can see where approved policies belong
    directory.mkdir(parents=True, exist_ok=True)
    if directory.is_dir():
        for path in sorted(directory.glob(POLICY_GLOB)):
            try:
                tree = load_policy(path)
            except (OSError, etree.LxmlError) as e:
                # includes XIncludeError: policies may xi:include files next to them
                raise sros2.errors.EnrollmentError(f"policy '{path}' cannot be loaded: {e}") from e
            if tree.find(f'enclaves/enclave[@path="{identity}"]') is not None:
                matches.append(path)
    if len(matches) > 1:
        raise sros2.errors.EnrollmentError(
            f"'{identity}' is defined in more than one policy: "
            + ', '.join(str(m) for m in matches))
    return matches[0] if matches else None


def _approved_permissions(
        ca_keystore_path: pathlib.Path,
        identity: str,
        policy_file: pathlib.Path | None,
        domain_id: str,
        not_valid_before: datetime.datetime,
        not_valid_after: datetime.datetime) -> tuple[bytes, pathlib.Path | None]:
    """
    Derive the permissions the CA signs for ``identity``.

    The source is, in order: an explicit ``policy_file``, the policy under the
    CA keystore's ``policies/`` directory that defines the identity, or the
    default wildcard policy that ``create_enclave`` also uses. The device has
    no say in its own grants. Returns the permissions XML and the policy it
    came from (``None`` for the default).
    """
    from sros2.api import _policy
    from sros2.keystore import _permission
    from sros2.policy import get_policy_default, load_policy

    if policy_file is None:
        policy_file = find_policy(ca_keystore_path, identity)
    if policy_file is not None:
        policy_element = _policy.get_policy_from_tree(identity, load_policy(policy_file))
    else:
        policy_element = _policy.get_policy('/', get_policy_default('policy.xml'))
        policy_element.find('enclaves/enclave').attrib['path'] = identity

    with tempfile.TemporaryDirectory() as tmp:
        out = pathlib.Path(tmp) / 'permissions.xml'
        _permission.create_permission_file(
            out, domain_id, policy_element,
            not_valid_before=not_valid_before, not_valid_after=not_valid_after)
        return out.read_bytes(), policy_file


def sign_request(
        ca_keystore_path: pathlib.Path,
        request_path: pathlib.Path,
        response_out: pathlib.Path,
        *,
        policy_file: pathlib.Path | None = None,
        allowed_identities: list[str] | None = None,
        validity_days: int = 3650) -> dict:
    """
    CA-side half of the exchange: validate one request and produce one response.

    Verifies the CSR's proof of possession and the manifest digests, authorizes
    the identity (``allowed_identities``), derives the permissions from the CA
    keystore's policies (or ``policy_file`` when given), then issues the
    certificate with the identity CA and signs permissions and governance with
    the permissions CA. The governance the CA signs is its own approved ``governance.xml``;
    the request's copy must be identical, so a new enclave can never replace
    the domain's governance. A rejected request produces no response.
    """
    from sros2.keystore import _keystore

    _keystore.require_ca_keystore(ca_keystore_path)
    manifest, files = _read_bundle(request_path, 'sros2-enrollment-request', REQUEST_FILES)
    identity = manifest['identity']
    _authorize_identity(identity, allowed_identities)

    csr = x509.load_pem_x509_csr(files['req.csr'])
    if not csr.is_signature_valid:
        raise sros2.errors.EnrollmentError('the CSR is not signed by the key it contains')
    public_key = csr.public_key()
    if not isinstance(public_key, ec.EllipticCurvePublicKey):
        raise sros2.errors.EnrollmentError('the CSR does not contain an EC key')
    if _spki_fingerprint(public_key) != manifest.get('public_key_fingerprint'):
        raise sros2.errors.EnrollmentError('the CSR does not match the manifest fingerprint')
    common_names = csr.subject.get_attributes_for_oid(x509.oid.NameOID.COMMON_NAME)
    if len(common_names) != 1 or common_names[0].value != identity:
        raise sros2.errors.EnrollmentError(
            f"the CSR subject does not name the requested identity '{identity}'")

    public_dir = _keystore.get_keystore_public_dir(ca_keystore_path)
    private_dir = _keystore.get_keystore_private_dir(ca_keystore_path)
    enclaves_dir = _keystore.get_keystore_enclaves_dir(ca_keystore_path)
    identity_ca_cert = _utilities.load_cert(public_dir / 'identity_ca.cert.pem')
    identity_ca_key = _utilities.load_private_key(private_dir / 'identity_ca.key.pem')
    permissions_ca_cert_path = public_dir / 'permissions_ca.cert.pem'
    permissions_ca_key_path = private_dir / 'permissions_ca.key.pem'

    # The CA's governance is authoritative; the device may only ask for exactly that
    approved_governance = (enclaves_dir / 'governance.xml').read_bytes()
    if files['governance.xml'] != approved_governance:
        raise sros2.errors.EnrollmentError(
            'requested governance differs from the governance approved by this CA')

    now = datetime.datetime.now(datetime.timezone.utc)
    not_valid_before = now - datetime.timedelta(days=1)
    not_valid_after = now + datetime.timedelta(days=validity_days)
    permissions_xml, policy_used = _approved_permissions(
        ca_keystore_path, identity, policy_file, _utilities.domain_id(),
        not_valid_before, not_valid_after)

    cert = _utilities.build_cert(
        csr.subject, public_key, ca_key=identity_ca_key, issuer_name=identity_ca_cert.subject,
        not_valid_before=not_valid_before, not_valid_after=not_valid_after)

    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = pathlib.Path(tmp)
        (tmp_path / 'permissions.xml').write_bytes(permissions_xml)
        _utilities.create_smime_signed_file(
            permissions_ca_cert_path, permissions_ca_key_path,
            tmp_path / 'permissions.xml', tmp_path / 'permissions.p7s')
        permissions_p7s = (tmp_path / 'permissions.p7s').read_bytes()
        governance_p7s_path = enclaves_dir / 'governance.p7s'
        if governance_p7s_path.is_file():
            governance_p7s = governance_p7s_path.read_bytes()
        else:
            _utilities.create_smime_signed_file(
                permissions_ca_cert_path, permissions_ca_key_path,
                enclaves_dir / 'governance.xml', tmp_path / 'governance.p7s')
            governance_p7s = (tmp_path / 'governance.p7s').read_bytes()

    outputs = {
        'cert.pem': cert.public_bytes(serialization.Encoding.PEM),
        'identity_ca.cert.pem': (public_dir / 'identity_ca.cert.pem').read_bytes(),
        'permissions_ca.cert.pem': permissions_ca_cert_path.read_bytes(),
        'permissions.xml': permissions_xml,
        'permissions.p7s': permissions_p7s,
        'governance.p7s': governance_p7s,
    }
    response_manifest = {
        'format': FORMAT_VERSION,
        'kind': 'sros2-enrollment-response',
        'request_id': manifest['request_id'],
        'identity': identity,
        'created': _utcnow(),
        'public_key_fingerprint': manifest['public_key_fingerprint'],
        'certificate_fingerprint': _cert_fingerprint(cert),
        'policy': policy_used.name if policy_used is not None else 'default',
        'request_inputs': manifest['inputs'],
        'inputs': {name: _sha256(data) for name, data in outputs.items()},
    }
    response_out = pathlib.Path(response_out)
    response_out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(response_out, 'w', zipfile.ZIP_DEFLATED) as bundle:
        bundle.writestr(MANIFEST, json.dumps(response_manifest, indent=2) + '\n')
        for name, data in outputs.items():
            bundle.writestr(name, data)
    return response_manifest


def _is_ca(cert: x509.Certificate) -> bool:
    try:
        return bool(cert.extensions.get_extension_for_class(x509.BasicConstraints).value.ca)
    except x509.ExtensionNotFound:
        return False


def _is_self_signed(cert: x509.Certificate) -> bool:
    return cert.issuer == cert.subject and _signature_ok(cert, cert)


def _signature_ok(cert: x509.Certificate, issuer: x509.Certificate) -> bool:
    public_key = issuer.public_key()
    if not isinstance(public_key, ec.EllipticCurvePublicKey):
        return False
    try:
        public_key.verify(cert.signature, cert.tbs_certificate_bytes, ec.ECDSA(hashes.SHA256()))
    except Exception:
        return False
    return True


def _currently_valid(cert: x509.Certificate) -> bool:
    now = datetime.datetime.now(datetime.timezone.utc)
    return cert.not_valid_before_utc <= now <= cert.not_valid_after_utc


def verify_chain_to_anchor(
        leaf: x509.Certificate,
        pool: list[x509.Certificate],
        anchors: list[x509.Certificate],
        what: str) -> list[x509.Certificate]:
    """
    Build and check the issuer chain from ``leaf`` to one of ``anchors``.

    Intermediates are taken from ``pool``; each must be a currently valid CA
    certificate that signed the previous one. Returns the chain from the
    leaf's issuer up to and including the matching anchor, so the caller can
    install exactly the certificates it verified. Raises if no chain reaches
    an anchor: a root that only arrived in the response is never trusted.
    """
    chain: list[x509.Certificate] = []
    current = leaf
    for _ in range(len(pool) + 1):
        for anchor in anchors:
            if current.issuer == anchor.subject and _signature_ok(current, anchor):
                return chain + [anchor]
        issuer = next(
            (c for c in pool if c.subject == current.issuer and c not in chain
             and c is not current and _signature_ok(current, c)), None)
        if issuer is None:
            break
        if not _is_ca(issuer):
            raise sros2.errors.EnrollmentError(
                f'{what}: issuer {issuer.subject.rfc4514_string()} is not a CA certificate')
        if not _currently_valid(issuer):
            raise sros2.errors.EnrollmentError(
                f'{what}: issuer {issuer.subject.rfc4514_string()} is not currently valid')
        chain.append(issuer)
        current = issuer
    raise sros2.errors.EnrollmentError(
        f'{what} does not chain to an installed trust anchor '
        f'(issued by {leaf.issuer.rfc4514_string()})')


def _load_chain(pem: bytes, what: str) -> list[x509.Certificate]:
    try:
        certificates = x509.load_pem_x509_certificates(pem)
    except ValueError as e:
        raise sros2.errors.EnrollmentError(f'{what} is not a PEM certificate chain') from e
    return list(certificates)


def _chain_pem(certificates: list[x509.Certificate]) -> bytes:
    return b''.join(c.public_bytes(serialization.Encoding.PEM) for c in certificates)


STRICT_REQUIREMENTS = (
    'the DDS security plugins verify the first certificate of a CA file against the rest of '
    'the file with X509_V_FLAG_X509_STRICT once it holds a chain, so every CA certificate in '
    'it needs critical basicConstraints, a keyUsage with keyCertSign, a subject key '
    'identifier and, unless self-signed, an authority key identifier; a root created by an '
    'older SROS2 lacks these and must be re-created before it can head a chain')


def verify_runtime_ca_chain(chain: list[x509.Certificate], what: str) -> None:
    """
    Check a CA file's content the way the DDS runtime will at participant start.

    Fast-DDS ``load_identity_ca`` loads every certificate of the file into an
    ``X509_STORE`` and runs ``X509_verify_cert`` on the first one with
    ``X509_V_FLAG_X509_STRICT | X509_V_FLAG_CHECK_SS_SIGNATURE |
    X509_V_FLAG_POLICY_CHECK``. Doing the same with the ``openssl`` tool here
    turns a node that refuses to start into a provisioning error naming the
    certificate at fault.
    """
    if not chain:
        raise sros2.errors.EnrollmentError(f'{what} is empty')
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = pathlib.Path(tmp)
        (tmp_path / 'file.pem').write_bytes(_chain_pem(chain))
        (tmp_path / 'first.pem').write_bytes(chain[0].public_bytes(serialization.Encoding.PEM))
        result = subprocess.run([
            'openssl', 'verify', '-x509_strict', '-check_ss_sig', '-policy_check',
            '-CAfile', str(tmp_path / 'file.pem'), str(tmp_path / 'first.pem')],
            capture_output=True, text=True)
    if result.returncode == 0:
        return
    problems = [
        line.strip() for line in (result.stderr + result.stdout).splitlines()
        if 'error' in line and 'depth' in line]
    raise sros2.errors.EnrollmentError(
        f'{what} would be rejected by the DDS runtime: '
        + ('; '.join(problems) or result.stderr.strip()) + f'. {STRICT_REQUIREMENTS}')


def _merged_runtime_chain(
        path: pathlib.Path, verified: list[x509.Certificate]) -> list[x509.Certificate]:
    """
    Compute a runtime CA file's content with verified certificates added, intermediates first.

    The DDS runtime loads every certificate of ``identity_ca.cert.pem`` and
    ``permissions_ca.cert.pem`` into its trust store and builds chains from
    them, so after enrolling through an intermediate the file must carry the
    intermediate as well as the root. Nothing is ever removed.
    """
    existing = _load_chain(path.read_bytes(), str(path)) if path.is_file() else []
    merged = existing + [c for c in verified if c not in existing]
    return [c for c in merged if not _is_self_signed(c)] + [
        c for c in merged if _is_self_signed(c)]


def load_trust_anchors(keystore_path: pathlib.Path) -> list[x509.Certificate]:
    from sros2.keystore import _keystore

    path = _keystore.get_keystore_public_dir(keystore_path) / TRUST_ANCHORS_FILE
    if not path.is_file():
        raise sros2.errors.EnrollmentError(
            'the keystore has no trust anchors; create it with --trust-bundle')
    return _load_chain(path.read_bytes(), str(path))


def _verify_smime(signed: bytes, expected_content: bytes, anchors: list[x509.Certificate],
                  intermediates: list[x509.Certificate], name: str) -> None:
    """
    Check a detached S/MIME signature with OpenSSL, the tool the DDS runtime relies on.

    The signer's chain may only end at one of ``anchors``; ``intermediates``
    are offered as additional, untrusted chain material (``-certfile``),
    exactly as a verified issuer chain would be at runtime.
    """
    openssl = shutil.which('openssl')
    if openssl is None:
        raise sros2.errors.EnrollmentError(
            f'cannot verify {name}: the openssl command line tool is not installed')
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = pathlib.Path(tmp)
        (tmp_path / 'signed').write_bytes(signed)
        (tmp_path / 'anchors.pem').write_bytes(_chain_pem(anchors))
        command = [openssl, 'smime', '-verify', '-text', '-in', str(tmp_path / 'signed'),
                   '-CAfile', str(tmp_path / 'anchors.pem'), '-purpose', 'any',
                   '-out', str(tmp_path / 'content')]
        if intermediates:
            (tmp_path / 'intermediates.pem').write_bytes(_chain_pem(intermediates))
            command += ['-certfile', str(tmp_path / 'intermediates.pem')]
        result = subprocess.run(command, capture_output=True)
        # openssl exits 0 for an unknown option, so require the output as well
        if result.returncode != 0 or not (tmp_path / 'content').is_file():
            raise sros2.errors.EnrollmentError(
                f'{name} is not signed by the trusted permissions CA')
        content = (tmp_path / 'content').read_bytes()
    # The signed body is text/plain MIME: drop a leftover header block and
    # canonical CRLF line endings before comparing with the approved document
    if content.startswith(b'Content-Type:'):
        separator = content.find(b'\r\n\r\n')
        if separator == -1:
            separator = content.find(b'\n\n')
        content = content[separator:] if separator != -1 else content
    canonical = content.replace(b'\r\n', b'\n').strip()
    if canonical != expected_content.replace(b'\r\n', b'\n').strip():
        raise sros2.errors.EnrollmentError(
            f'the signed content of {name} is not what was approved')


def import_response(
        keystore_path: pathlib.Path,
        identity: str,
        response_path: pathlib.Path) -> dict:
    """
    Device-side half of the exchange: verify one response and activate the enclave.

    Checks, in order: the response correlates with the outstanding request
    (request ID, identity, public-key fingerprint); the returned CA
    certificates are exactly the trust anchors installed in the keystore; the
    enclave certificate chains to the identity CA, names the identity and
    binds the enclave's own public key; ``permissions.p7s`` and
    ``governance.p7s`` verify against the permissions CA and sign the expected
    content. Only then are all files moved into the enclave directory
    together. Any failure leaves the enclave pending and the directory
    untouched.
    """
    from sros2.keystore import _keystore

    state = pending_dir(keystore_path, identity)
    if not (state / MANIFEST).is_file():
        raise sros2.errors.EnrollmentError(f"no enrollment is pending for '{identity}'")
    with open(state / MANIFEST) as f:
        request = json.load(f)

    manifest, files = _read_bundle(response_path, 'sros2-enrollment-response', RESPONSE_FILES)
    if manifest.get('request_id') != request['request_id']:
        raise sros2.errors.EnrollmentError(
            'the response does not answer the outstanding request (request ID mismatch)')
    if manifest.get('identity') != identity:
        raise sros2.errors.EnrollmentError('the response is for a different identity')
    if manifest.get('public_key_fingerprint') != request['public_key_fingerprint']:
        raise sros2.errors.EnrollmentError('the response refers to a different key')

    # Trust anchors come from the keystore, never from the response; the
    # response may add intermediates, which must chain to those anchors
    public_dir = _keystore.get_keystore_public_dir(keystore_path)
    anchors = load_trust_anchors(keystore_path)
    identity_pool = _load_chain(files['identity_ca.cert.pem'], 'identity_ca.cert.pem')
    permissions_pool = _load_chain(files['permissions_ca.cert.pem'], 'permissions_ca.cert.pem')

    enclave_dir = _keystore.get_keystore_enclaves_dir(keystore_path) / os.path.normpath(
        identity.lstrip('/'))
    public_key_path = enclave_dir / 'public_key.pem'
    with open(public_key_path, 'rb') as f:
        enclave_public_key = serialization.load_pem_public_key(f.read())
    if _spki_fingerprint(enclave_public_key) != request['public_key_fingerprint']:
        raise sros2.errors.EnrollmentError('the local key no longer matches the pending request')

    cert = x509.load_pem_x509_certificate(files['cert.pem'])
    if cert.public_key() != enclave_public_key:
        raise sros2.errors.EnrollmentError('the certificate does not contain the enclave key')
    common_names = cert.subject.get_attributes_for_oid(x509.oid.NameOID.COMMON_NAME)
    if len(common_names) != 1 or common_names[0].value != identity:
        raise sros2.errors.EnrollmentError(f"the certificate does not name '{identity}'")
    identity_chain = verify_chain_to_anchor(cert, identity_pool, anchors, 'the certificate')
    if not _currently_valid(cert):
        raise sros2.errors.EnrollmentError('the certificate is not currently valid')
    if _cert_fingerprint(cert) != manifest.get('certificate_fingerprint'):
        raise sros2.errors.EnrollmentError('the certificate does not match the response manifest')

    # Every intermediate offered for the permissions role must itself chain to an anchor
    permissions_chain: list[x509.Certificate] = []
    for candidate in permissions_pool:
        if candidate in anchors:
            continue
        for verified in verify_chain_to_anchor(
                candidate, permissions_pool, anchors, 'permissions CA chain'):
            if verified not in permissions_chain:
                permissions_chain.append(verified)
        if candidate not in permissions_chain:
            permissions_chain.insert(0, candidate)
    intermediates = [c for c in permissions_chain if c not in anchors]
    _verify_smime(files['permissions.p7s'], files['permissions.xml'], anchors, intermediates,
                  'permissions.p7s')
    governance_xml = _keystore.get_keystore_enclaves_dir(keystore_path) / 'governance.xml'
    _verify_smime(files['governance.p7s'], governance_xml.read_bytes(), anchors, intermediates,
                  'governance.p7s')
    _check_permissions_binding(files['permissions.xml'], identity)

    # Runtime CA files: anchors plus the intermediates verified above, checked
    # the way the runtime will check them before anything is written
    runtime_files = {
        public_dir / 'identity_ca.cert.pem': _merged_runtime_chain(
            public_dir / 'identity_ca.cert.pem', identity_chain),
        public_dir / 'permissions_ca.cert.pem': _merged_runtime_chain(
            public_dir / 'permissions_ca.cert.pem', permissions_chain or anchors),
    }
    for path, chain in runtime_files.items():
        verify_runtime_ca_chain(chain, f'the CA chain in the response ({path.name})')
    for path, chain in runtime_files.items():
        path.write_bytes(_chain_pem(chain))

    # Everything verified: stage next to the enclave, then publish in one rename pass
    staging = enclave_dir.with_name(enclave_dir.name + PENDING_SUFFIX)
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir()
    for name in ('cert.pem', 'permissions.xml', 'permissions.p7s'):
        (staging / name).write_bytes(files[name])
    governance_target = _keystore.get_keystore_enclaves_dir(keystore_path) / 'governance.p7s'
    if not governance_target.is_file():
        governance_target.write_bytes(files['governance.p7s'])
    for staged in staging.iterdir():
        os.replace(staged, enclave_dir / staged.name)
    staging.rmdir()
    for name in TRUST_ANCHORS + ('governance.p7s',):
        source = public_dir / name if name in TRUST_ANCHORS else governance_target
        destination = enclave_dir / name
        if not destination.exists():
            _utilities.create_symlink(
                src=pathlib.Path(os.path.relpath(source, enclave_dir)), dst=destination)

    with open(state / 'response.json', 'w') as f:
        json.dump(manifest, f, indent=2)
        f.write('\n')
    os.replace(state / MANIFEST, state / 'request.json')
    return manifest


def _check_permissions_binding(permissions_xml: bytes, identity: str) -> None:
    document = etree.fromstring(permissions_xml)
    subjects = [s.text for s in document.findall('.//grant/subject_name')]
    if subjects != [f'CN={identity}']:
        raise sros2.errors.EnrollmentError(
            f"the signed permissions do not belong to '{identity}'")


def install_trust_bundle(keystore_path: pathlib.Path, trust_bundle: pathlib.Path) -> None:
    """
    Install authenticated root CA certificates as the keystore's trust anchors.

    ``trust_bundle`` is a PEM file with one or more self-signed CA certificates.
    They are kept in ``public/trust_anchors.pem``, which enrollment responses
    are verified against, and copied to ``public/identity_ca.cert.pem`` and
    ``public/permissions_ca.cert.pem``, the files the DDS runtime loads;
    intermediates verified during enrollment are appended to those two files
    later. Anchors must be roots because the runtime builds certificate chains
    to a self-signed certificate; an intermediate on its own cannot anchor a
    chain there.
    """
    from sros2.keystore import _keystore

    try:
        with open(trust_bundle, 'rb') as f:
            certificates = x509.load_pem_x509_certificates(f.read())
    except (OSError, ValueError) as e:
        raise sros2.errors.EnrollmentError(
            f"'{trust_bundle}' does not contain PEM certificates: {e}") from e
    for cert in certificates:
        if not _is_ca(cert):
            raise sros2.errors.EnrollmentError(
                f"'{trust_bundle}' contains a certificate that is not a CA certificate "
                f'({cert.subject.rfc4514_string()})')
        if not _is_self_signed(cert):
            raise sros2.errors.EnrollmentError(
                f"'{trust_bundle}' contains {cert.subject.rfc4514_string()}, which is not a "
                'self-signed root; trust anchors must be roots, intermediates arrive with the '
                'enrollment response')
    public_dir = _keystore.get_keystore_public_dir(keystore_path)
    public_dir.mkdir(parents=True, exist_ok=True)
    pem = _chain_pem(list(certificates))
    (public_dir / TRUST_ANCHORS_FILE).write_bytes(pem)
    for name in TRUST_ANCHORS:
        (public_dir / name).write_bytes(pem)


def write_ca_request(keystore_path: pathlib.Path, key, subject_name, csr_out: pathlib.Path
                     ) -> x509.CertificateSigningRequest:
    """
    Write the CSR for a keystore whose CA certificate will be issued by another CA.

    The request asks for a CA certificate (``CA:TRUE, pathlen:0``, key usage
    ``keyCertSign``, ``cRLSign``, ``digitalSignature``) and is signed by the
    keystore's CA key, software or PKCS#11. A copy is kept at
    ``public/ca.csr`` so it can be resubmitted without touching the key.
    """
    from sros2.keystore import _keystore

    csr = _utilities.create_csr(key, subject_name, key.public_key(), ca=True)
    pem = csr.public_bytes(serialization.Encoding.PEM)
    (_keystore.get_keystore_public_dir(keystore_path) / CA_CSR_FILE).write_bytes(pem)
    csr_out = pathlib.Path(csr_out)
    csr_out.parent.mkdir(parents=True, exist_ok=True)
    csr_out.write_bytes(pem)
    return csr


def issue_ca_certificate(
        ca_keystore_path: pathlib.Path,
        csr_path: pathlib.Path,
        cert_out: pathlib.Path,
        *,
        validity_days: int = 3650) -> x509.Certificate:
    """
    Issue an intermediate CA certificate from a CSR, using this keystore's identity CA.

    The CSR must be self-consistent and ask for a CA certificate. The output is
    the new certificate followed by this keystore's own CA chain, ready for
    ``enrollment --import --ca-cert`` on the requesting keystore.
    """
    from sros2.keystore import _keystore

    _keystore.require_ca_keystore(ca_keystore_path)
    try:
        csr = x509.load_pem_x509_csr(pathlib.Path(csr_path).read_bytes())
    except (OSError, ValueError) as e:
        raise sros2.errors.EnrollmentError(f"'{csr_path}' is not a PEM CSR: {e}") from e
    if not csr.is_signature_valid:
        raise sros2.errors.EnrollmentError('the CA request is not signed by the key it contains')
    try:
        constraints = csr.extensions.get_extension_for_class(x509.BasicConstraints).value
    except x509.ExtensionNotFound:
        constraints = None
    if constraints is None or not constraints.ca:
        raise sros2.errors.EnrollmentError(
            'the request does not ask for a CA certificate; use create_keystore --intermediate-ca')
    public_key = csr.public_key()
    if not isinstance(public_key, ec.EllipticCurvePublicKey):
        raise sros2.errors.EnrollmentError('the CA request does not contain an EC key')

    public_dir = _keystore.get_keystore_public_dir(ca_keystore_path)
    issuer_chain = _load_chain((public_dir / 'identity_ca.cert.pem').read_bytes(),
                               'identity_ca.cert.pem')
    issuer_key = _utilities.load_private_key(
        _keystore.get_keystore_private_dir(ca_keystore_path) / 'identity_ca.key.pem')
    issuer_cert = issuer_chain[0]
    issuer_constraints = issuer_cert.extensions.get_extension_for_class(
        x509.BasicConstraints).value
    if issuer_constraints.path_length is not None and issuer_constraints.path_length < 1:
        raise sros2.errors.EnrollmentError(
            f'{issuer_cert.subject.rfc4514_string()} may not issue further CA certificates '
            f'(pathlen {issuer_constraints.path_length})')
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = _utilities.build_cert(
        csr.subject, public_key, ca=True, ca_key=issuer_key, issuer_name=issuer_cert.subject,
        not_valid_before=now - datetime.timedelta(days=1),
        not_valid_after=min(now + datetime.timedelta(days=validity_days),
                            issuer_cert.not_valid_after_utc),
        path_length=0, key_usage=_utilities.ca_key_usage())
    cert_out = pathlib.Path(cert_out)
    cert_out.parent.mkdir(parents=True, exist_ok=True)
    verify_runtime_ca_chain([cert] + issuer_chain, 'the issued CA chain')
    cert_out.write_bytes(_chain_pem([cert] + issuer_chain))
    return cert


def import_ca_certificate(
        keystore_path: pathlib.Path,
        cert_path: pathlib.Path,
        chain_paths: list[pathlib.Path]) -> list[x509.Certificate]:
    """
    Install the certificate issued for a keystore created with ``--intermediate-ca``.

    ``cert_path`` holds the keystore's own CA certificate, optionally followed
    by its issuers; ``chain_paths`` may supply further issuers up to the root.
    The certificate must match the keystore's CA key, be a CA certificate that
    is currently valid and chain to a self-signed root among the supplied
    certificates. On success ``public/ca.cert.pem`` holds the certificate
    followed by its chain up to the root, so ``load_cert()`` returns the
    keystore's own certificate while the DDS runtime, which loads the whole
    file, can build complete chains. Returns the installed chain.
    """
    from sros2.keystore import _keystore

    private_dir = _keystore.get_keystore_private_dir(keystore_path)
    public_dir = _keystore.get_keystore_public_dir(keystore_path)
    key_path = private_dir / 'ca.key.pem'
    if not key_path.is_file():
        reason = None
        if _keystore.is_external_ca_keystore(keystore_path):
            reason = ('it was created with --external-ca and has no CA key; only a keystore '
                      'created with --intermediate-ca can import a CA certificate')
        raise sros2.errors.InvalidKeystoreError(keystore_path, reason)
    if (public_dir / 'ca.cert.pem').is_file():
        raise sros2.errors.EnrollmentError(
            f"'{keystore_path}' already has a CA certificate; remove public/ca.cert.pem to "
            'replace it')

    pool: list[x509.Certificate] = []
    for path in [pathlib.Path(cert_path)] + [pathlib.Path(p) for p in chain_paths]:
        try:
            pool += _load_chain(path.read_bytes(), str(path))
        except OSError as e:
            raise sros2.errors.EnrollmentError(f"cannot read '{path}': {e}") from e
    if not pool:
        raise sros2.errors.EnrollmentError(f"'{cert_path}' contains no certificate")
    own = pool[0]

    key = _utilities.load_private_key(key_path)
    if own.public_key() != key.public_key():
        raise sros2.errors.EnrollmentError(
            "the certificate does not contain this keystore's CA key")
    if not _is_ca(own):
        raise sros2.errors.EnrollmentError('the certificate is not a CA certificate')
    try:
        usage = own.extensions.get_extension_for_class(x509.KeyUsage).value
        if not usage.key_cert_sign:
            raise sros2.errors.EnrollmentError(
                'the certificate does not permit signing certificates (keyCertSign)')
    except x509.ExtensionNotFound:
        pass
    if not _currently_valid(own):
        raise sros2.errors.EnrollmentError('the certificate is not currently valid')

    roots = [c for c in pool if _is_self_signed(c) and _is_ca(c)]
    if _is_self_signed(own):
        chain = [own]
    else:
        if not roots:
            raise sros2.errors.EnrollmentError(
                'no self-signed root found; supply the issuer chain with --chain')
        chain = [own] + verify_chain_to_anchor(own, pool, roots, 'the CA certificate')

    verify_runtime_ca_chain(chain, 'the CA certificate chain')
    (public_dir / 'ca.cert.pem').write_bytes(_chain_pem(chain))
    return chain
