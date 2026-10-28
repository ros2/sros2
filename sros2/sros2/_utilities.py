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

import datetime
import hashlib
import os
import pathlib
import platform
import shutil

from cryptography import x509
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec

from sros2 import _pkcs11
import sros2.errors

_DOMAIN_ID_ENV = 'ROS_DOMAIN_ID'
_KEYSTORE_DIR_ENV = 'ROS_SECURITY_KEYSTORE'
_HARDWARE_ENTROPY_ENV = 'SROS2_HARDWARE_ENTROPY'


def create_symlink(*, src: pathlib.Path, dst: pathlib.Path):
    if dst.exists():
        # Don't do more work than we need to
        if dst.samefile(dst.parent.joinpath(src)):
            return
        dst.unlink()
    if platform.system() == 'Windows':
        # Resolve the absolute path for the source file
        actual_src = dst.parent.joinpath(src).resolve()
        try:
            # Create a hard link. To OpenSSL, this looks like a physical file.
            os.link(actual_src, dst)
        except OSError:
            # Failsafe: If the CI environment mounts enclaves on a different volume
            # than the public keystore, hard links will fail. Fallback to copy.
            shutil.copy2(actual_src, dst)
    else:
        # Retain standard, lightweight symlink behavior for Unix/macOS
        os.symlink(src, dst)


def domain_id() -> str:
    return os.getenv(_DOMAIN_ID_ENV, '0')


def get_keystore_path_from_env() -> pathlib.Path:
    root_keystore_path = os.getenv(_KEYSTORE_DIR_ENV)
    if root_keystore_path is None:
        raise sros2.errors.InvalidKeystoreEnvironmentError(_KEYSTORE_DIR_ENV)
    return pathlib.Path(root_keystore_path)


def create_smime_signed_file(
    cert_path: pathlib.Path,
    key_path: pathlib.Path,
    unsigned_file_path: pathlib.Path,
    signed_file_path: pathlib.Path,
) -> None:
    # Load the CA cert and key from disk; the key may be a PKCS#11 reference
    cert = load_cert(cert_path)
    private_key = load_private_key(key_path)

    # Get the contents of the unsigned file, which we're about to sign
    content = unsigned_file_path.read_bytes()

    # Sign the contents, and write the result to the appropriate place
    signed_file_path.write_bytes(_sign_bytes(cert, private_key, content))


def hardware_entropy_enabled() -> bool:
    return os.environ.get(_HARDWARE_ENTROPY_ENV, '1') not in ('0', 'false', 'no', 'off')


def create_hardware_seeded_private_key(keystore_path=None):
    """
    Derive a P-256 private key from entropy fetched over PKCS#11 (C_GenerateRandom).

    This keeps the key in software but seeds it from the token's RNG, which on a
    TPM backed module is the TPM's TRNG. The token recorded in ``keystore_path``
    is used when given. Raises if no module or token is usable.
    """
    entropy = _pkcs11.hardware_random(32, keystore_path)
    curve = ec.SECP256R1()
    while True:
        key_int = int.from_bytes(entropy, 'big')
        try:
            # key_int must be between 1 and the curve order; otherwise re-hash and retry
            return ec.derive_private_key(key_int, curve)
        except ValueError:
            entropy = hashlib.sha256(entropy).digest()


def generate_private_key(keystore_path=None):
    if hardware_entropy_enabled():
        try:
            with _pkcs11.suppress_stderr():
                return create_hardware_seeded_private_key(keystore_path)
        except Exception:
            # No usable PKCS#11 token: fall back to the operating system's CSPRNG
            pass
    # DDS-Security section 9.3.1 calls for prime256v1, for which SECP256R1 is an alias
    return ec.generate_private_key(ec.SECP256R1())


def build_key_and_cert(
        subject_name, *, ca=False, ca_key=None, issuer_name='', keystore_path=None):
    if not issuer_name:
        issuer_name = subject_name

    private_key = generate_private_key(keystore_path)
    if not ca_key:
        ca_key = private_key

    cert = build_cert(
        subject_name, private_key.public_key(), ca=ca, ca_key=ca_key, issuer_name=issuer_name)

    return (cert, private_key)


def build_cert(subject_name, public_key, *, ca=False, ca_key, issuer_name='',
               not_valid_before=None, not_valid_after=None, path_length=1, key_usage=None):
    """
    Issue a certificate for ``public_key`` signed by ``ca_key`` (software or PKCS#11).

    ``path_length`` applies to CA certificates (1 for a root that may issue an
    intermediate, 0 for an intermediate that only issues enclaves). ``key_usage``
    is the :class:`x509.KeyUsage` to add; CA certificates get
    :func:`ca_key_usage` unless one is given.

    CA certificates carry a subject key identifier and an authority key
    identifier derived from the issuer key. The DDS security plugins verify
    the CA file with OpenSSL's ``X509_V_FLAG_X509_STRICT`` (RFC 5280 profile:
    key identifiers, key usage on CAs, critical basic constraints) as soon as
    it holds more than one certificate, so a CA chain must be built this way.
    Enclave certificates keep upstream's single basicConstraints extension;
    the plugins do not verify them strictly.
    """
    if not issuer_name:
        issuer_name = subject_name

    if ca:
        extension = x509.BasicConstraints(ca=True, path_length=path_length)
        if key_usage is None:
            key_usage = ca_key_usage()
    else:
        extension = x509.BasicConstraints(ca=False, path_length=None)

    utcnow = datetime.datetime.now(datetime.timezone.utc)
    if not_valid_before is None:
        not_valid_before = utcnow
    if not_valid_after is None:
        # TODO: This should not be hard-coded
        not_valid_after = utcnow + datetime.timedelta(days=3650)
    builder = x509.CertificateBuilder(
        ).issuer_name(
            issuer_name
        ).serial_number(
            x509.random_serial_number()
        ).not_valid_before(
            not_valid_before
        ).not_valid_after(
            not_valid_after
        ).public_key(
            public_key
        ).subject_name(
            subject_name
        ).add_extension(
            extension, critical=ca
        )
    if ca:
        builder = builder.add_extension(
            x509.SubjectKeyIdentifier.from_public_key(public_key), critical=False
        ).add_extension(
            x509.AuthorityKeyIdentifier.from_issuer_public_key(ca_key.public_key()),
            critical=False)
    if key_usage is not None:
        builder = builder.add_extension(key_usage, critical=True)
    return builder.sign(ca_key, hashes.SHA256())


def ca_key_usage():
    """Key usage for a CA that issues enclave certificates and signs policies (S/MIME)."""
    return x509.KeyUsage(
        digital_signature=True, content_commitment=False, key_encipherment=False,
        data_encipherment=False, key_agreement=False, key_cert_sign=True, crl_sign=True,
        encipher_only=False, decipher_only=False)


def create_csr(key, subject_name, public_key=None, *, ca=False):
    """
    Create a certificate signing request signed by ``key``.

    ``key`` may be a software key or a :class:`sros2._pkcs11.Pkcs11PrivateKey`.
    Recent versions of ``cryptography`` accept the latter directly; for older
    ones the request is assembled by hand and signed through the token. With
    ``ca=True`` the request asks for an intermediate CA certificate.
    """
    builder = x509.CertificateSigningRequestBuilder().subject_name(subject_name)
    for extension, critical in _csr_extensions(ca):
        builder = builder.add_extension(extension, critical=critical)
    try:
        return builder.sign(key, hashes.SHA256())
    except (TypeError, ValueError, NotImplementedError):
        if public_key is None:
            public_key = key.public_key()
        return _create_csr_manually(key, public_key, subject_name, ca=ca)


def _csr_extensions(ca):
    if ca:
        return [(x509.BasicConstraints(ca=True, path_length=0), True), (ca_key_usage(), True)]
    return [(x509.BasicConstraints(ca=False, path_length=None), True)]


def _create_csr_manually(key, public_key, subject_name, *, ca=False):
    from pyasn1.codec.der import decoder, encoder
    from pyasn1.type import univ
    from pyasn1_modules import rfc2986

    # Build the request structure with a throwaway software key, then swap in
    # the real public key and re-sign the CertificationRequestInfo on the token.
    temp_key = ec.generate_private_key(ec.SECP256R1())
    temp_builder = x509.CertificateSigningRequestBuilder().subject_name(subject_name)
    for extension, critical in _csr_extensions(ca):
        temp_builder = temp_builder.add_extension(extension, critical=critical)
    temp_csr = temp_builder.sign(temp_key, hashes.SHA256())

    csr_asn1, _ = decoder.decode(
        temp_csr.public_bytes(serialization.Encoding.DER),
        asn1Spec=rfc2986.CertificationRequest())
    info = csr_asn1['certificationRequestInfo']
    spki, _ = decoder.decode(
        public_key.public_bytes(
            serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo),
        asn1Spec=rfc2986.SubjectPublicKeyInfo())
    info['subjectPKInfo'] = spki

    signature = key.sign(encoder.encode(info), ec.ECDSA(hashes.SHA256()))

    csr = rfc2986.CertificationRequest()
    csr['certificationRequestInfo'] = info
    sig_alg = rfc2986.AlgorithmIdentifier()
    sig_alg['algorithm'] = univ.ObjectIdentifier((1, 2, 840, 10045, 4, 3, 2))  # ecdsa-with-SHA256
    csr['signatureAlgorithm'] = sig_alg
    csr['signature'] = univ.BitString(hexValue=signature.hex())
    return x509.load_der_x509_csr(encoder.encode(csr))


def pkcs11_uri_path(key_path: pathlib.Path) -> pathlib.Path:
    """Return the ``.p11`` side-car path for a ``.pem`` key path (``key.pem`` -> ``key.p11``)."""
    return pathlib.Path(key_path).with_suffix('.p11')


def write_pkcs11_key(key, key_path: pathlib.Path) -> None:
    """
    Record a PKCS#11 backed key on disk.

    ``key.pem`` is created empty so that tooling which only checks for the file's
    presence keeps working, and the PKCS#11 URI that the middleware loads at
    runtime is written next to it as ``key.p11``.
    """
    key_path = pathlib.Path(key_path)
    key_path.touch()
    pkcs11_uri_path(key_path).write_text(_pkcs11.build_uri(
        key.config.token_label, key.label, key.key_id or b'', key.pin_file))


def write_public_key(public_key, path: pathlib.Path) -> None:
    path.write_bytes(public_key.public_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PublicFormat.SubjectPublicKeyInfo))


def is_pkcs11_key(key_path: pathlib.Path) -> bool:
    key_path = pathlib.Path(key_path)
    return key_path.is_file() and pkcs11_uri_path(key_path.resolve()).is_file()


def find_keystore_root(path: pathlib.Path):
    """Walk up from ``path`` to the directory containing ``pkcs11.json``, if any."""
    for parent in pathlib.Path(path).resolve().parents:
        if parent.joinpath(_pkcs11.CONFIG_FILE).is_file():
            return parent
    return None


def load_private_key(key_path: pathlib.Path, *, pin_file=None):
    """
    Load a private key that is either a PEM file or a PKCS#11 reference.

    A PKCS#11 key is recognised by an accompanying ``.p11`` URI file (symlinks
    such as ``identity_ca.key.pem -> ca.key.pem`` are resolved first). The PIN
    is read from ``pin_file`` if given, otherwise from the URI's ``pin-source``
    file or the keystore's recorded PIN file.
    """
    key_path = pathlib.Path(key_path)
    content = key_path.read_bytes()

    if content.strip():
        try:
            return serialization.load_pem_private_key(content, None)
        except ValueError:
            if not content.lstrip().startswith(b'pkcs11:'):
                raise
            uri = content.decode('utf-8')
    else:
        uri_path = pkcs11_uri_path(key_path.resolve())
        if not uri_path.is_file():
            raise sros2.errors.Pkcs11Error(
                f"'{key_path}' is empty and no PKCS#11 URI was found at '{uri_path}'")
        uri = uri_path.read_text()

    keystore_path = find_keystore_root(key_path)
    return _pkcs11.Pkcs11PrivateKey.from_uri(
        uri, keystore_path=keystore_path,
        pin_file=pathlib.Path(pin_file) if pin_file is not None else None)


def write_key(
    key,
    key_path: pathlib.Path,
    *,
    encoding=serialization.Encoding.PEM,
    serialization_format=serialization.PrivateFormat.PKCS8,
    encryption_algorithm=serialization.NoEncryption()
) -> None:
    key_path.write_bytes(key.private_bytes(
        encoding=encoding,
        format=serialization_format,
        encryption_algorithm=encryption_algorithm))


def write_cert(cert, cert_path: pathlib.Path, *, encoding=serialization.Encoding.PEM) -> None:
    cert_path.write_bytes(cert.public_bytes(encoding=encoding))


def load_cert(cert_path: pathlib.Path):
    return x509.load_pem_x509_certificate(cert_path.read_bytes())


def _sign_bytes_pkcs7(cert, key, byte_string):
    from cryptography.hazmat.primitives.serialization import pkcs7

    builder = (
        pkcs7.PKCS7SignatureBuilder()
        .set_data(byte_string)
        .add_signer(cert, key, hashes.SHA256())
    )
    options = [pkcs7.PKCS7Options.Text, pkcs7.PKCS7Options.DetachedSignature]
    return builder.sign(serialization.Encoding.SMIME, options)


def _sign_bytes_ssl_binding(cert, key, byte_string):
    from cryptography.hazmat.bindings.openssl.binding import Binding as SSLBinding

    # Using two flags here to get the output required:
    #   - PKCS7_DETACHED: Use cleartext signing
    #   - PKCS7_TEXT: Set the MIME headers for text/plain
    flags = SSLBinding.lib.PKCS7_DETACHED
    flags |= SSLBinding.lib.PKCS7_TEXT

    # Convert the byte string into a buffer for SSL
    bio_in = SSLBinding.lib.BIO_new_mem_buf(byte_string, len(byte_string))
    try:
        pkcs7 = SSLBinding.lib.PKCS7_sign(
            cert._x509, key._evp_pkey, SSLBinding.ffi.NULL, bio_in, flags)
    finally:
        # Free the memory allocated for the buffer
        SSLBinding.lib.BIO_free(bio_in)

    # PKCS7_sign consumes the buffer; allocate a new one again to get it into the final document
    bio_in = SSLBinding.lib.BIO_new_mem_buf(byte_string, len(byte_string))
    try:
        # Allocate a buffer for the output document
        bio_out = SSLBinding.lib.BIO_new(SSLBinding.lib.BIO_s_mem())
        try:
            # Write the final document out to the buffer
            SSLBinding.lib.SMIME_write_PKCS7(bio_out, pkcs7, bio_in, flags)

            # Copy the output document back to python-managed memory
            result_buffer = SSLBinding.ffi.new('char**')
            buffer_length = SSLBinding.lib.BIO_get_mem_data(bio_out, result_buffer)
            output = SSLBinding.ffi.buffer(result_buffer[0], buffer_length)[:]
        finally:
            # Free the memory required for the output buffer
            SSLBinding.lib.BIO_free(bio_out)
    finally:
        # Free the memory allocated for the input buffer
        SSLBinding.lib.BIO_free(bio_in)

    return output


def _sign_bytes(cert, key, byte_string):
    try:
        return _sign_bytes_pkcs7(cert, key, byte_string)
    except ImportError:
        pass

    return _sign_bytes_ssl_binding(cert, key, byte_string)
