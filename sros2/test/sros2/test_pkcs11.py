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
Tests for PKCS#11 backed keys.

The hardware independent parts always run. The end-to-end tests need a PKCS#11
module and the PyKCS11 bindings; they use SoftHSM2 when it is installed and are
skipped otherwise. Set SROS2_TEST_PKCS11_MODULE to run them against another
module (e.g. tpm2-pkcs11 over swtpm); that module must be able to create a token
with C_InitToken or already contain an initialised token labelled
``sros2_test``.
"""

import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import zipfile

from cryptography import x509
import cryptography.exceptions
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec

import pytest

from ros2cli import cli

from sros2 import _enrollment
from sros2 import _pkcs11
from sros2 import _utilities
import sros2.errors
import sros2.keystore

PIN = '1234'
TOKEN_LABEL = 'sros2_test'


def _find_test_module():
    explicit = os.environ.get('SROS2_TEST_PKCS11_MODULE')
    if explicit:
        return explicit
    try:
        return _pkcs11.find_module('libsofthsm2.so')
    except sros2.errors.Pkcs11Error:
        return None


def _pykcs11_available() -> bool:
    try:
        import PyKCS11  # noqa: F401
    except ImportError:
        return False
    return True


TEST_MODULE = _find_test_module()

needs_token = pytest.mark.skipif(
    TEST_MODULE is None or not _pykcs11_available(),
    reason='requires PyKCS11 and a PKCS#11 module (install python3-pykcs11 and softhsm2)')


def test_uri_round_trip(tmp_path):
    pin_file = tmp_path / 'pkcs11.pin'
    uri = _pkcs11.build_uri('ros2_security', 'ks/a/talker', b'\x01\xab', pin_file)
    assert uri == (
        'pkcs11:token=ros2_security;object=ks%2Fa%2Ftalker;id=%01%ab;type=private'
        f'?pin-source=file:{pin_file.resolve()}')
    attrs = _pkcs11.parse_uri(uri)
    assert attrs['token'] == 'ros2_security'
    assert attrs['object'] == 'ks/a/talker'
    assert attrs['id'] == b'\x01\xab'
    assert attrs['type'] == 'private'
    assert attrs['pin-source'] == f'file:{pin_file.resolve()}'
    # The PIN itself never appears in a generated URI
    assert 'pin-value' not in uri
    assert '?' not in _pkcs11.build_uri('t', 'o', b'\x00')
    with pytest.raises(sros2.errors.Pkcs11Error):
        _pkcs11.parse_uri('file:///tmp/key.pem')


def test_pin_file_helpers(tmp_path, monkeypatch):
    monkeypatch.delenv(_pkcs11.PIN_FILE_ENV, raising=False)
    keystore = tmp_path / 'ks'
    keystore.mkdir()

    # Nothing exists yet: without create it is an error, with create a PIN is generated
    with pytest.raises(sros2.errors.Pkcs11Error, match='PIN file'):
        _pkcs11.resolve_pin(keystore)
    pin, path = _pkcs11.resolve_pin(keystore, create=True)
    assert path == keystore.resolve() / 'private' / 'pkcs11.pin'
    assert path.stat().st_mode & 0o777 == 0o600
    assert len(pin) == 32 and all(c in '0123456789abcdef' for c in pin)
    assert path.read_text() == pin + '\n'
    # Second call reuses it and never regenerates
    assert _pkcs11.resolve_pin(keystore, create=True) == (pin, path)
    with pytest.raises(FileExistsError):
        _pkcs11.write_pin_file(path, 'other')

    # An explicit file wins, with or without trailing newline, and must exist
    explicit = tmp_path / 'my.pin'
    explicit.write_text('s3cret')
    assert _pkcs11.resolve_pin(keystore, str(explicit)) == ('s3cret', explicit.resolve())
    monkeypatch.setenv(_pkcs11.PIN_FILE_ENV, str(explicit))
    assert _pkcs11.resolve_pin(keystore)[0] == 's3cret'
    with pytest.raises(sros2.errors.Pkcs11Error, match='not found'):
        _pkcs11.resolve_pin(keystore, str(tmp_path / 'missing.pin'), create=True)
    (tmp_path / 'empty.pin').write_text('\n')
    with pytest.raises(sros2.errors.Pkcs11Error, match='empty'):
        _pkcs11.resolve_pin(keystore, str(tmp_path / 'empty.pin'))


def test_strip_octet_string():
    point = b'\x04' + b'\x11' * 64
    assert _pkcs11._strip_octet_string(b'\x04\x41' + point) == point
    assert _pkcs11._strip_octet_string(point) == point


def test_find_module_missing():
    with pytest.raises(sros2.errors.Pkcs11Error):
        _pkcs11.find_module('libdoes_not_exist_sros2.so')


def _isolate_module_env(monkeypatch):
    monkeypatch.delenv(_pkcs11.MODULE_ENV, raising=False)
    for key in ('TPM2_PKCS11_STORE', 'TPM2_PKCS11_TCTI', 'TPM2_PKCS11_BACKEND',
                'TPM2_PKCS11_LOG_LEVEL', 'SOFTHSM2_CONF'):
        monkeypatch.delenv(key, raising=False)


def test_config_resolution(tmp_path, monkeypatch):
    _isolate_module_env(monkeypatch)
    fake_module = tmp_path / 'libtpm2_pkcs11.so'
    fake_module.write_bytes(b'')

    config = _pkcs11.Pkcs11Config.resolve(tmp_path, module=str(fake_module))
    assert config.module == str(fake_module)
    # The token is named after the keystore directory, so keystores never collide
    assert config.token_label == tmp_path.resolve().name
    assert _pkcs11.default_token_label(None) == 'ros2_security'
    assert _pkcs11.default_token_label(Path('/x/device keystore (v2)')) == 'device_keystore_v2'
    assert len(_pkcs11.default_token_label(Path('a' * 40))) == 32
    assert _pkcs11.default_token_label(Path('/tmp/###')) == 'ros2_security'
    # A label recorded earlier wins over the derived one
    _pkcs11.Pkcs11Config(str(fake_module), 'ros2_security').save(tmp_path)
    assert _pkcs11.Pkcs11Config.resolve(tmp_path).token_label == 'ros2_security'
    (tmp_path / _pkcs11.CONFIG_FILE).unlink()
    # tpm2-pkcs11 gets a keystore local store by default
    assert config.env == {'TPM2_PKCS11_STORE': '${KEYSTORE}/.tpm2_pkcs11'}
    assert config.resolved_env(tmp_path) == {
        'TPM2_PKCS11_STORE': str(tmp_path.resolve() / '.tpm2_pkcs11')}

    config.save(tmp_path)
    assert (tmp_path / _pkcs11.CONFIG_FILE).is_file()
    loaded = _pkcs11.Pkcs11Config.resolve(tmp_path, token_label='other')
    assert loaded.module == str(fake_module)
    assert loaded.token_label == 'other'
    assert loaded.env == config.env


def test_runtime_env_file(tmp_path, monkeypatch):
    # Everything a node process needs is written to <keystore>/pkcs11.env
    _isolate_module_env(monkeypatch)
    monkeypatch.setenv('TPM2_PKCS11_TCTI', 'device:/dev/tpmrm0')
    fake_module = tmp_path / 'libtpm2_pkcs11.so'
    fake_module.write_bytes(b'')
    keystore = tmp_path / 'ks'
    keystore.mkdir()

    config = _pkcs11.Pkcs11Config.resolve(keystore, module=str(fake_module))
    assert config.env['TPM2_PKCS11_TCTI'] == 'device:/dev/tpmrm0'
    env_file = config.write_env_file(keystore)
    assert env_file == keystore / _pkcs11.ENV_FILE
    expected = {
        'TPM2_PKCS11_STORE': str(keystore.resolve() / '.tpm2_pkcs11'),
        'TPM2_PKCS11_TCTI': 'device:/dev/tpmrm0',
        'PKCS11_MODULE_PATH': str(fake_module),
        'PKCS11_PROVIDER_MODULE': str(fake_module),
    }
    # Sourceable form: every line is an export so a plain `source` reaches child processes
    lines = [ln for ln in env_file.read_text().splitlines() if ln and not ln.startswith('#')]
    assert all(ln.startswith('export ') for ln in lines)
    assert dict(ln[len('export '):].split('=', 1) for ln in lines) == expected
    child = subprocess.run(
        ['sh', '-c', f'. {env_file} && env'], capture_output=True, text=True, check=True)
    exported = dict(ln.split('=', 1) for ln in child.stdout.splitlines() if '=' in ln)
    assert all(exported.get(k) == v for k, v in expected.items())
    # Parser form for systemd / docker: bare KEY=VALUE, same content
    list_file = keystore / _pkcs11.ENV_LIST_FILE
    lines = [ln for ln in list_file.read_text().splitlines() if ln and not ln.startswith('#')]
    assert dict(ln.split('=', 1) for ln in lines) == expected
    # No secret ever lands in either file
    for text in (env_file.read_text(), list_file.read_text()):
        assert 'pin' not in text.lower().replace('pkcs11.env', '')


def test_module_env_capture_for_any_module(tmp_path, monkeypatch):
    # Well known vendor variables are picked up by module name; anything else can
    # be declared with --module-env or $SROS2_PKCS11_MODULE_ENV
    _isolate_module_env(monkeypatch)
    monkeypatch.delenv(_pkcs11.MODULE_ENV_ENV, raising=False)
    luna = tmp_path / 'libCryptoki2_64.so'
    luna.write_bytes(b'')
    monkeypatch.setenv('ChrystokiConfigurationPath', '/etc/luna')
    config = _pkcs11.Pkcs11Config.resolve(tmp_path / 'ks', module=str(luna))
    assert config.env == {'ChrystokiConfigurationPath': '/etc/luna'}

    vendor = tmp_path / 'libvendor_pkcs11.so'
    vendor.write_bytes(b'')
    monkeypatch.setenv('VENDOR_CFG', '/etc/vendor.cfg')
    monkeypatch.setenv('VENDOR_LOG', 'warn')
    monkeypatch.setenv(_pkcs11.MODULE_ENV_ENV, 'VENDOR_LOG')
    config = _pkcs11.Pkcs11Config.resolve(
        tmp_path / 'ks', module=str(vendor),
        module_env={'VENDOR_CFG': None, 'VENDOR_SLOT': '3'})
    assert config.env == {
        'VENDOR_CFG': '/etc/vendor.cfg', 'VENDOR_SLOT': '3', 'VENDOR_LOG': 'warn'}
    (tmp_path / 'ks').mkdir()
    env_text = config.write_env_file(tmp_path / 'ks').read_text()
    for line in ('export VENDOR_CFG=/etc/vendor.cfg', 'export VENDOR_SLOT=3',
                 'export VENDOR_LOG=warn', f'export PKCS11_MODULE_PATH={vendor}'):
        assert line in env_text
    # a requested variable that is not exported is a clear error, not a silent omission
    with pytest.raises(sros2.errors.Pkcs11Error, match='VENDOR_MISSING'):
        _pkcs11.Pkcs11Config.resolve(
            tmp_path / 'ks', module=str(vendor), module_env={'VENDOR_MISSING': None})


def test_exported_store_is_recorded(tmp_path, monkeypatch):
    # An operator who already exports TPM2_PKCS11_STORE keeps using that store,
    # and the keystore remembers it so later commands work without the export
    _isolate_module_env(monkeypatch)
    store = tmp_path / 'my_store'
    monkeypatch.setenv('TPM2_PKCS11_STORE', str(store))
    fake_module = tmp_path / 'libtpm2_pkcs11.so'
    fake_module.write_bytes(b'')

    config = _pkcs11.Pkcs11Config.resolve(tmp_path / 'ks', module=str(fake_module))
    assert config.env == {'TPM2_PKCS11_STORE': str(store)}
    assert config.resolved_env(tmp_path / 'ks') == {'TPM2_PKCS11_STORE': str(store)}

    monkeypatch.delenv('TPM2_PKCS11_STORE')
    with config.environment(tmp_path / 'ks'):
        assert os.environ['TPM2_PKCS11_STORE'] == str(store)
        assert store.is_dir()
    assert 'TPM2_PKCS11_STORE' not in os.environ


def _verify_smime(signed_path: Path, ca_cert_path: Path) -> None:
    openssl = shutil.which('openssl')
    if openssl is None:
        pytest.skip('openssl binary not available')
    subprocess.run(
        [openssl, 'smime', '-verify', '-in', str(signed_path), '-CAfile', str(ca_cert_path),
         '-out', os.devnull],
        check=True, capture_output=True)


def _verify_cert_chain(cert: x509.Certificate, issuer: x509.Certificate) -> None:
    public_key = issuer.public_key()
    assert isinstance(public_key, ec.EllipticCurvePublicKey)
    public_key.verify(cert.signature, cert.tbs_certificate_bytes, ec.ECDSA(hashes.SHA256()))


@pytest.fixture(scope='module')
def pkcs11_env(tmp_path_factory):
    """Point SoftHSM2 at a private token directory (ignored by other modules)."""
    token_dir = tmp_path_factory.mktemp('softhsm_tokens')
    conf = token_dir / 'softhsm2.conf'
    conf.write_text(
        f'directories.tokendir = {token_dir}\nobjectstore.backend = file\nlog.level = ERROR\n')
    previous = {k: os.environ.get(k)
                for k in ('SOFTHSM2_CONF', _pkcs11.MODULE_ENV, _pkcs11.PIN_FILE_ENV)}
    os.environ['SOFTHSM2_CONF'] = str(conf)
    os.environ.pop(_pkcs11.MODULE_ENV, None)
    os.environ.pop(_pkcs11.PIN_FILE_ENV, None)
    yield
    for key, value in previous.items():
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = value


@pytest.fixture(scope='module')
def pin_file(tmp_path_factory) -> Path:
    path = tmp_path_factory.mktemp('secrets') / 'token.pin'
    path.write_text(PIN + '\n')
    return path


@pytest.fixture(scope='module')
def pkcs11_keystore(pkcs11_env, pin_file, tmp_path_factory) -> Path:
    keystore_dir = tmp_path_factory.mktemp('pkcs11_keystore')
    assert cli.main(argv=[
        'security', 'create_keystore', str(keystore_dir), '--pkcs11',
        '--pin-file', str(pin_file), '--module', TEST_MODULE, '--token-label', TOKEN_LABEL]) == 0
    # The PIN file is remembered: no --pin-file needed from now on
    assert cli.main(argv=[
        'security', 'create_enclave', str(keystore_dir), '/test/talker', '--pkcs11']) == 0
    return keystore_dir


@needs_token
def test_pkcs11_keystore_layout(pkcs11_keystore, pin_file):
    assert sros2.keystore.is_valid_keystore(pkcs11_keystore)
    config = _pkcs11.Pkcs11Config.load(pkcs11_keystore)
    assert config is not None
    assert config.module == TEST_MODULE
    assert config.token_label == TOKEN_LABEL
    assert config.pin_file == str(pin_file.resolve())
    # No PIN was generated because one was supplied
    assert not (pkcs11_keystore / 'private' / 'pkcs11.pin').exists()
    # The runtime environment file names this module and carries no secret
    env_text = (pkcs11_keystore / _pkcs11.ENV_FILE).read_text()
    assert f'export PKCS11_MODULE_PATH={TEST_MODULE}' in env_text
    assert PIN not in env_text

    ca_key = pkcs11_keystore / 'private' / 'ca.key.pem'
    assert ca_key.is_file() and ca_key.stat().st_size == 0
    uri = (pkcs11_keystore / 'private' / 'ca.key.p11').read_text()
    attrs = _pkcs11.parse_uri(uri)
    assert attrs['token'] == TOKEN_LABEL
    assert attrs['object'].endswith('/ca')
    assert attrs['pin-source'] == f'file:{pin_file.resolve()}'
    assert PIN not in uri

    # The CA key loaded through the symlinked names is the token key
    for name in ('identity_ca.key.pem', 'permissions_ca.key.pem'):
        key = _utilities.load_private_key(pkcs11_keystore / 'private' / name)
        assert isinstance(key, _pkcs11.Pkcs11PrivateKey)
        with pytest.raises(NotImplementedError):
            key.private_numbers()

    ca_cert = _utilities.load_cert(pkcs11_keystore / 'public' / 'ca.cert.pem')
    _verify_cert_chain(ca_cert, ca_cert)
    assert ca_cert.extensions.get_extension_for_class(x509.BasicConstraints).value.ca
    _verify_smime(pkcs11_keystore / 'enclaves' / 'governance.p7s',
                  pkcs11_keystore / 'public' / 'ca.cert.pem')


@needs_token
def test_pkcs11_enclave(pkcs11_keystore):
    enclave_dir = pkcs11_keystore / 'enclaves' / 'test' / 'talker'
    expected = {
        'cert.pem', 'governance.p7s', 'identity_ca.cert.pem', 'key.pem', 'key.p11',
        'permissions.p7s', 'permissions.xml', 'permissions_ca.cert.pem', 'public_key.pem',
        'req.csr'}
    assert {p.name for p in enclave_dir.iterdir()} == expected
    assert (enclave_dir / 'key.pem').stat().st_size == 0

    ca_cert = _utilities.load_cert(pkcs11_keystore / 'public' / 'ca.cert.pem')
    cert = _utilities.load_cert(enclave_dir / 'cert.pem')
    _verify_cert_chain(cert, ca_cert)
    assert cert.subject.get_attributes_for_oid(
        x509.oid.NameOID.COMMON_NAME)[0].value == '/test/talker'

    csr = x509.load_pem_x509_csr((enclave_dir / 'req.csr').read_bytes())
    assert csr.is_signature_valid
    assert csr.public_key() == cert.public_key()

    key = _utilities.load_private_key(enclave_dir / 'key.pem')
    assert isinstance(key, _pkcs11.Pkcs11PrivateKey)
    assert key.public_key() == cert.public_key()
    signature = key.sign(b'payload', ec.ECDSA(hashes.SHA256()))
    cert.public_key().verify(signature, b'payload', ec.ECDSA(hashes.SHA256()))
    with pytest.raises(cryptography.exceptions.InvalidSignature):
        cert.public_key().verify(signature, b'tampered', ec.ECDSA(hashes.SHA256()))

    _verify_smime(enclave_dir / 'permissions.p7s', pkcs11_keystore / 'public' / 'ca.cert.pem')
    assert sros2.keystore.get_enclaves(pkcs11_keystore) == {'/test/talker'}


@needs_token
def test_pkcs11_enclave_twice_and_distinct_labels(pkcs11_keystore):
    assert cli.main(argv=[
        'security', 'create_enclave', str(pkcs11_keystore), '/test/talker', '--pkcs11']) == 0
    assert cli.main(argv=[
        'security', 'create_enclave', str(pkcs11_keystore), '/other/talker', '--pkcs11']) == 0
    first = _pkcs11.parse_uri(
        (pkcs11_keystore / 'enclaves' / 'test' / 'talker' / 'key.p11').read_text())
    second = _pkcs11.parse_uri(
        (pkcs11_keystore / 'enclaves' / 'other' / 'talker' / 'key.p11').read_text())
    assert first['object'] != second['object']
    assert first['id'] != second['id']


@needs_token
def test_software_enclave_in_pkcs11_keystore(pkcs11_keystore):
    assert cli.main(argv=[
        'security', 'create_enclave', str(pkcs11_keystore), '/soft']) == 0
    enclave_dir = pkcs11_keystore / 'enclaves' / 'soft'
    key = _utilities.load_private_key(enclave_dir / 'key.pem')
    assert isinstance(key, ec.EllipticCurvePrivateKey)
    assert not isinstance(key, _pkcs11.Pkcs11PrivateKey)
    _verify_cert_chain(
        _utilities.load_cert(enclave_dir / 'cert.pem'),
        _utilities.load_cert(pkcs11_keystore / 'public' / 'ca.cert.pem'))
    _verify_smime(enclave_dir / 'permissions.p7s', pkcs11_keystore / 'public' / 'ca.cert.pem')


@needs_token
def test_generated_pin(pkcs11_env, tmp_path):
    # No PIN file given: one is generated, protected, recorded and reused
    keystore_dir = tmp_path / 'ks'
    assert cli.main(argv=[
        'security', 'create_keystore', str(keystore_dir),
        '--module', TEST_MODULE, '--token-label', TOKEN_LABEL + '_gen']) == 0
    generated = keystore_dir.resolve() / 'private' / 'pkcs11.pin'
    assert generated.is_file()
    assert generated.stat().st_mode & 0o777 == 0o600
    pin = generated.read_text().rstrip('\n')
    assert len(pin) == 32
    assert _pkcs11.Pkcs11Config.load(keystore_dir).pin_file == str(generated)

    uri = (keystore_dir / 'private' / 'ca.key.p11').read_text()
    assert pin not in uri
    assert _pkcs11.parse_uri(uri)['pin-source'] == f'file:{generated}'

    assert cli.main(argv=[
        'security', 'create_enclave', str(keystore_dir), '/node', '--pkcs11']) == 0
    assert generated.read_text().rstrip('\n') == pin
    key = _utilities.load_private_key(keystore_dir / 'enclaves' / 'node' / 'key.pem')
    key.public_key().verify(
        key.sign(b'x', ec.ECDSA(hashes.SHA256())), b'x', ec.ECDSA(hashes.SHA256()))

    # With the PIN file gone the token can no longer be used and nothing is regenerated
    generated.unlink()
    assert cli.main(argv=[
        'security', 'create_enclave', str(keystore_dir), '/other', '--pkcs11']) != 0
    assert not generated.exists()
    assert not (keystore_dir / 'enclaves' / 'other' / 'key.p11').exists()

    # Restoring the PIN through an explicit file works, is recorded, and every
    # existing key.p11 is re-pointed at the new file so the runtime still finds it
    restored = tmp_path / 'restored.pin'
    restored.write_text(pin)
    assert cli.main(argv=[
        'security', 'create_enclave', str(keystore_dir), '/other', '--pkcs11',
        '--pin-file', str(restored)]) == 0
    assert _pkcs11.Pkcs11Config.load(keystore_dir).pin_file == str(restored.resolve())
    for p11 in [keystore_dir / 'private' / 'ca.key.p11',
                keystore_dir / 'enclaves' / 'node' / 'key.p11',
                keystore_dir / 'enclaves' / 'other' / 'key.p11']:
        assert _pkcs11.parse_uri(p11.read_text())['pin-source'] == f'file:{restored.resolve()}'
    # and the keys are still usable through the plain loader
    key = _utilities.load_private_key(keystore_dir / 'enclaves' / 'node' / 'key.pem')
    key.public_key().verify(
        key.sign(b'y', ec.ECDSA(hashes.SHA256())), b'y', ec.ECDSA(hashes.SHA256()))


@needs_token
def test_existing_token_with_other_pin(pkcs11_env, pkcs11_keystore, pin_file, tmp_path):
    # A second keystore reusing the token label has no PIN for it: refuse before any
    # PIN is generated or tried (a wrong attempt counts towards a TPM's lockout) ...
    other = tmp_path / 'ks'
    assert cli.main(argv=[
        'security', 'create_keystore', str(other),
        '--module', TEST_MODULE, '--token-label', TOKEN_LABEL]) != 0
    # ... and leave no half-built keystore behind
    assert not other.exists()
    with pytest.raises(sros2.errors.Pkcs11Error, match='already exists.*No PIN was tried'):
        sros2.keystore.create_keystore(
            tmp_path / 'ks2', pkcs11=True, module=TEST_MODULE, token_label=TOKEN_LABEL)
    assert not (tmp_path / 'ks2').exists()
    # A wrong PIN that was supplied explicitly is tried and reported
    (tmp_path / 'wrong.pin').write_text('00000000\n')
    with pytest.raises(sros2.errors.Pkcs11Error, match='does not unlock'):
        sros2.keystore.create_keystore(
            tmp_path / 'ks3', pkcs11=True, module=TEST_MODULE, token_label=TOKEN_LABEL,
            pin_file=str(tmp_path / 'wrong.pin'))
    assert not (tmp_path / 'ks3').exists()

    # The same on a device keystore: trust anchors go in before the token is touched,
    # so without cleanup create_enclave would later see an unclassifiable directory
    bundle = _trust_bundle_of(pkcs11_keystore, tmp_path / 'trust.pem')
    device = tmp_path / 'device'
    with pytest.raises(sros2.errors.Pkcs11Error, match='already exists.*No PIN was tried'):
        sros2.keystore.create_keystore(
            device, external_ca=True, trust_bundle=bundle,
            pkcs11=True, module=TEST_MODULE, token_label=TOKEN_LABEL)
    assert not device.exists()
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='did not complete'):
        sros2.keystore.create_enclave(device, '/x', pkcs11=True)
    # Sharing the PIN file of the keystore that owns the token works, as does another label
    sros2.keystore.create_keystore(
        device, external_ca=True, trust_bundle=bundle, pkcs11=True, module=TEST_MODULE,
        token_label=TOKEN_LABEL, pin_file=str(pin_file))
    sros2.keystore.create_enclave(device, '/x', pkcs11=True)
    assert (device / 'enclaves' / 'x' / 'key.p11').is_file()
    sros2.keystore.create_keystore(
        tmp_path / 'device2', external_ca=True, trust_bundle=bundle, pkcs11=True,
        module=TEST_MODULE, token_label='second_token')
    assert sros2.keystore.keystore_kind(tmp_path / 'device2') == 'external_ca'


@needs_token
def test_missing_explicit_pin_file(pkcs11_env, tmp_path):
    assert cli.main(argv=[
        'security', 'create_keystore', str(tmp_path / 'ks'),
        '--pin-file', str(tmp_path / 'nope.pin'),
        '--module', TEST_MODULE, '--token-label', TOKEN_LABEL]) != 0
    assert not (tmp_path / 'ks' / 'pkcs11.json').exists() or \
        not (tmp_path / 'ks' / 'private' / 'ca.key.p11').exists()


@needs_token
def test_hardware_seeded_key(pkcs11_keystore):
    key = _utilities.create_hardware_seeded_private_key(pkcs11_keystore)
    assert isinstance(key, ec.EllipticCurvePrivateKey)
    assert key.curve.name == 'secp256r1'


def _trust_bundle_of(ca_keystore: Path, out: Path) -> Path:
    out.write_bytes((ca_keystore / 'public' / 'ca.cert.pem').read_bytes())
    return out


def _enroll(device_ks: Path, ca_ks: Path, identity: str, work: Path, *extra_create):
    """Run the full device -> CA -> device exchange and return (request, response) paths."""
    request = work / 'request.zip'
    response = work / 'response.zip'
    assert cli.main(argv=[
        'security', 'create_enclave', str(device_ks), identity, *extra_create]) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', identity,
        '--request-out', str(request)]) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(ca_ks), '--sign', str(request),
        '--response-out', str(response)]) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--import', identity,
        '--response', str(response)]) == 0
    return request, response


def _verify_enrolled(device_ks: Path, ca_ks: Path, identity: str) -> None:
    enclave_dir = device_ks / 'enclaves' / identity.strip('/')
    ca_cert = _utilities.load_cert(ca_ks / 'public' / 'ca.cert.pem')
    cert = _utilities.load_cert(enclave_dir / 'cert.pem')
    _verify_cert_chain(cert, ca_cert)
    assert cert.subject.get_attributes_for_oid(
        x509.oid.NameOID.COMMON_NAME)[0].value == identity
    csr = x509.load_pem_x509_csr((enclave_dir / 'req.csr').read_bytes())
    assert csr.public_key() == cert.public_key()
    for name in ('key.pem', 'permissions.xml', 'permissions.p7s', 'governance.p7s',
                 'identity_ca.cert.pem', 'permissions_ca.cert.pem'):
        assert (enclave_dir / name).exists(), name
    _verify_smime(enclave_dir / 'permissions.p7s', ca_ks / 'public' / 'ca.cert.pem')
    _verify_smime(enclave_dir / 'governance.p7s', ca_ks / 'public' / 'ca.cert.pem')
    assert not _enrollment.is_pending(device_ks, identity)
    assert (_enrollment.pending_dir(device_ks, identity) / 'response.json').is_file()


@needs_token
def test_enrollment_pkcs11_device_pkcs11_ca(pkcs11_env, pkcs11_keystore, pin_file, tmp_path):
    # Device: external-CA keystore with trust anchors, enclave key on the token.
    # CA machine: the PKCS#11 backed keystore. One request, one response.
    bundle = _trust_bundle_of(pkcs11_keystore, tmp_path / 'trust.pem')
    device_ks = tmp_path / 'device'
    assert cli.main(argv=[
        'security', 'create_keystore', str(device_ks), '--trust-bundle', str(bundle),
        '--pin-file', str(pin_file), '--module', TEST_MODULE, '--token-label', TOKEN_LABEL]) == 0
    assert sros2.keystore.is_external_ca_keystore(device_ks)
    assert not sros2.keystore.is_valid_keystore(device_ks)
    assert not (device_ks / 'private' / 'identity_ca.key.pem').exists()
    assert (device_ks / 'public' / 'identity_ca.cert.pem').is_file()
    # Without a CA, enrollment --prepare has nothing to package until the enclave exists
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', '/dev/node',
        '--request-out', str(tmp_path / 'early.zip')]) != 0

    request, response = _enroll(device_ks, pkcs11_keystore, '/dev/node', tmp_path, '--pkcs11')
    enclave_dir = device_ks / 'enclaves' / 'dev' / 'node'
    _verify_enrolled(device_ks, pkcs11_keystore, '/dev/node')
    assert (enclave_dir / 'key.p11').is_file()
    key = _utilities.load_private_key(enclave_dir / 'key.pem')
    assert isinstance(key, _pkcs11.Pkcs11PrivateKey)
    assert key.public_key() == _utilities.load_cert(enclave_dir / 'cert.pem').public_key()

    # Nothing secret crosses the channel
    with zipfile.ZipFile(request) as z:
        assert set(z.namelist()) == {'manifest.json', 'req.csr', 'governance.xml'}
        assert b'pkcs11:' not in b''.join(z.read(n) for n in z.namelist())
    with zipfile.ZipFile(response) as z:
        assert set(z.namelist()) == {
            'manifest.json', 'cert.pem', 'identity_ca.cert.pem', 'permissions_ca.cert.pem',
            'permissions.xml', 'permissions.p7s', 'governance.p7s'}

    # Importing again is rejected (nothing pending) and changes nothing
    before = {p.name: p.read_bytes() for p in enclave_dir.iterdir() if p.is_file()}
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--import', '/dev/node',
        '--response', str(response)]) != 0
    assert {p.name: p.read_bytes() for p in enclave_dir.iterdir() if p.is_file()} == before
    # and so is preparing again for an enrolled identity
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', '/dev/node',
        '--request-out', str(tmp_path / 'again.zip')]) != 0

    # A second enclave reuses the already signed governance
    _enroll(device_ks, pkcs11_keystore, '/dev/other', tmp_path / 'second', '--pkcs11')
    _verify_enrolled(device_ks, pkcs11_keystore, '/dev/other')
    assert sros2.keystore.get_enclaves(device_ks) == {'/dev/node', '/dev/other'}

    # --sign --pkcs11: insist on token signing; the PIN file may be named for this machine
    third = tmp_path / 'third.zip'
    assert cli.main(argv=[
        'security', 'create_enclave', str(device_ks), '/dev/third', '--pkcs11']) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', '/dev/third',
        '--request-out', str(third)]) == 0
    moved_pin = tmp_path / 'ca-machine.pin'
    moved_pin.write_bytes(pin_file.read_bytes())
    assert cli.main(argv=[
        'security', 'enrollment', str(pkcs11_keystore), '--sign', str(third), '--pkcs11',
        '--pin-file', str(moved_pin), '--response-out', str(tmp_path / 'third.resp.zip')]) == 0
    assert json.loads((pkcs11_keystore / 'pkcs11.json').read_text())['pin_file'] == str(
        moved_pin.resolve())
    assert f'pin-source=file:{moved_pin.resolve()}' in (
        pkcs11_keystore / 'private' / 'ca.key.p11').read_text()
    # a wrong PIN file is reported, and nothing is signed
    (tmp_path / 'wrong.pin').write_text('00000000\n')
    assert cli.main(argv=[
        'security', 'enrollment', str(pkcs11_keystore), '--sign', str(third), '--pkcs11',
        '--pin-file', str(tmp_path / 'wrong.pin'),
        '--response-out', str(tmp_path / 'never.zip')]) != 0
    assert not (tmp_path / 'never.zip').exists()
    # --prepare and --import never touch a token: the options are refused, not ignored
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', '/dev/third', '--pkcs11',
        '--request-out', str(tmp_path / 'x.zip')]) != 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--import', '/dev/third', '--pkcs11',
        '--response', str(tmp_path / 'third.resp.zip')]) != 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--import', '/dev/third',
        '--response', str(tmp_path / 'third.resp.zip')]) == 0
    _verify_enrolled(device_ks, pkcs11_keystore, '/dev/third')
    # restore the fixture's PIN file location for later tests
    assert cli.main(argv=[
        'security', 'create_enclave', str(pkcs11_keystore), '/restore', '--pkcs11',
        '--pin-file', str(pin_file)]) == 0


def test_enrollment_software_only_cli(tmp_path, capsys):
    """Plain SROS2 keys end to end through the verb: no --pkcs11 anywhere, no token needed."""
    ca_ks = tmp_path / 'ca'
    assert cli.main(argv=['security', 'create_keystore', str(ca_ks)]) == 0
    bundle = _trust_bundle_of(ca_ks, tmp_path / 'trust.pem')
    device_ks = tmp_path / 'device'
    assert cli.main(argv=[
        'security', 'create_keystore', str(device_ks), '--trust-bundle', str(bundle)]) == 0
    assert not (device_ks / 'pkcs11.json').exists()

    request, response = _enroll(device_ks, ca_ks, '/sw/talker', tmp_path / 'a')
    _verify_enrolled(device_ks, ca_ks, '/sw/talker')
    enclave = device_ks / 'enclaves' / 'sw' / 'talker'
    assert not (enclave / 'key.p11').exists() and not (ca_ks / 'pkcs11.json').exists()
    key = _utilities.load_private_key(enclave / 'key.pem')
    assert isinstance(key, ec.EllipticCurvePrivateKey)
    assert not isinstance(key, _pkcs11.Pkcs11PrivateKey)
    with zipfile.ZipFile(request) as z:
        assert json.loads(z.read('manifest.json'))['key_type'] == 'software'

    # --sign --pkcs11 on a software CA is refused: it cannot sign on a token
    assert cli.main(argv=[
        'security', 'create_enclave', str(device_ks), '/sw/listener']) == 0
    req = tmp_path / 'b.zip'
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--prepare', '/sw/listener',
        '--request-out', str(req)]) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(ca_ks), '--sign', str(req), '--pkcs11',
        '--response-out', str(tmp_path / 'b.resp.zip')]) != 0
    assert 'software keys' in capsys.readouterr().err
    assert not (tmp_path / 'b.resp.zip').exists()
    assert cli.main(argv=[
        'security', 'enrollment', str(ca_ks), '--sign', str(req),
        '--response-out', str(tmp_path / 'b.resp.zip')]) == 0
    assert cli.main(argv=[
        'security', 'enrollment', str(device_ks), '--import', '/sw/listener',
        '--response', str(tmp_path / 'b.resp.zip')]) == 0
    assert sros2.keystore.get_enclaves(device_ks) == {'/sw/talker', '/sw/listener'}


def test_enrollment_software_only(tmp_path):
    ca_ks = tmp_path / 'ca'
    sros2.keystore.create_keystore(ca_ks)
    bundle = _trust_bundle_of(ca_ks, tmp_path / 'trust.pem')
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(device_ks, external_ca=True, trust_bundle=bundle)
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.create_keystore(tmp_path / 'bad', external_ca=True)
    assert not (tmp_path / 'bad').exists()
    # A wrong trust bundle (the intermediate instead of the root, a non-PEM file) is
    # reported once and leaves nothing that later verbs could misread
    (tmp_path / 'junk.pem').write_text('not a certificate')
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.create_keystore(
            tmp_path / 'bad', external_ca=True, trust_bundle=tmp_path / 'junk.pem')
    assert not (tmp_path / 'bad').exists()
    existing = tmp_path / 'existing'
    existing.mkdir()
    (existing / 'notes.txt').write_text('mine')
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.create_keystore(
            existing, external_ca=True, trust_bundle=tmp_path / 'junk.pem')
    assert [p.name for p in existing.iterdir()] == ['notes.txt']
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='did not complete'):
        sros2.keystore.create_enclave(tmp_path / 'bad', '/x')

    request = tmp_path / 'r.zip'
    # The request needs an enclave; create_enclave makes it, without a certificate
    with pytest.raises(sros2.errors.EnrollmentError, match='does not exist.*create_enclave'):
        sros2.keystore.prepare_enrollment(device_ks, '/sw', request)
    sros2.keystore.create_enclave(device_ks, '/sw')
    enclave_dir = device_ks / 'enclaves' / 'sw'
    assert {p.name for p in enclave_dir.iterdir()} == {
        'key.pem', 'public_key.pem', 'req.csr', 'identity_ca.cert.pem',
        'permissions_ca.cert.pem'}
    assert not _enrollment.is_pending(device_ks, '/sw')
    sros2.keystore.prepare_enrollment(device_ks, '/sw', request)
    assert not (enclave_dir / 'cert.pem').exists()
    assert _enrollment.is_pending(device_ks, '/sw')
    # Re-creating and re-preparing reuses the key and the request ID
    key_before = (enclave_dir / 'key.pem').read_bytes()
    first = json.loads((_enrollment.pending_dir(device_ks, '/sw') / 'manifest.json').read_text())
    sros2.keystore.create_enclave(device_ks, '/sw')
    sros2.keystore.prepare_enrollment(device_ks, '/sw', request)
    assert (enclave_dir / 'key.pem').read_bytes() == key_before
    second = json.loads((_enrollment.pending_dir(device_ks, '/sw') / 'manifest.json').read_text())
    assert second['request_id'] == first['request_id']

    response = tmp_path / 's.zip'
    sros2.keystore.sign_enrollment(ca_ks, request, response)
    sros2.keystore.import_enrollment(device_ks, '/sw', response)
    _verify_enrolled(device_ks, ca_ks, '/sw')


def test_enrollment_policies_in_ca_keystore(tmp_path, test_policy_dir):
    # The CA keystore carries the approved policies; nothing is passed per command
    ca_ks = tmp_path / 'ca'
    sros2.keystore.create_keystore(ca_ks)
    policies = sros2.keystore._keystore.get_keystore_policies_dir(ca_ks)
    policies.mkdir()
    shutil.copy(test_policy_dir / 'talker_listener.policy.xml', policies / 'robots.policy.xml')
    shutil.copytree(test_policy_dir / 'common', policies / 'common')  # xi:include targets
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device_ks, external_ca=True, trust_bundle=_trust_bundle_of(ca_ks, tmp_path / 't.pem'))

    def enroll(identity):
        request, response = tmp_path / f'{identity.strip("/")}.r.zip', tmp_path / 's.zip'
        sros2.keystore.create_enclave(device_ks, identity)
        sros2.keystore.prepare_enrollment(device_ks, identity, request)
        sros2.keystore.sign_enrollment(ca_ks, request, response)
        sros2.keystore.import_enrollment(device_ks, identity, response)
        with zipfile.ZipFile(response) as z:
            manifest = json.loads(z.read('manifest.json'))
        return (device_ks / 'enclaves' / identity.strip('/') / 'permissions.xml').read_text(), \
            manifest['policy']

    # Identity defined in a policy file: grants come from it
    permissions, used = enroll('/talker_listener/talker')
    assert used == 'robots.policy.xml'
    assert 'rt/chatter' in permissions and 'CN=/talker_listener/talker' in permissions
    assert '<deny_rule>' not in permissions and 'rt/other' not in permissions
    # Identity in no policy file: default wildcard, like create_enclave
    permissions, used = enroll('/unlisted')
    assert used == 'default'
    assert 'CN=/unlisted' in permissions
    assert '<topic>rt/*</topic>' in permissions  # wildcard grant from the default policy

    # The same identity in two policy files is a configuration error, not a coin toss
    shutil.copy(policies / 'robots.policy.xml', policies / 'zz_dup.policy.xml')
    request = tmp_path / 'dup.zip'
    sros2.keystore.create_enclave(device_ks, '/talker_listener/listener')
    sros2.keystore.prepare_enrollment(device_ks, '/talker_listener/listener', request)
    with pytest.raises(sros2.errors.EnrollmentError, match='more than one policy'):
        sros2.keystore.sign_enrollment(ca_ks, request, tmp_path / 'x.zip')
    # An explicit --policy still overrides the directory for ad hoc signing
    sros2.keystore.sign_enrollment(
        ca_ks, request, tmp_path / 'ok.zip',
        policy_file=test_policy_dir / 'talker_listener.policy.xml')


def _tamper(bundle: Path, out: Path, name: str, mutate) -> Path:
    with zipfile.ZipFile(bundle) as src, zipfile.ZipFile(out, 'w') as dst:
        for item in src.namelist():
            data = src.read(item)
            dst.writestr(item, mutate(data) if item == name else data)
    return out


def _rewrite_manifest(bundle: Path, out: Path, **fields) -> Path:
    def mutate(data):
        manifest = json.loads(data)
        manifest.update(fields)
        return json.dumps(manifest).encode()
    return _tamper(bundle, out, 'manifest.json', mutate)


def test_enrollment_rejections(tmp_path):
    ca_ks = tmp_path / 'ca'
    sros2.keystore.create_keystore(ca_ks)
    other_ca = tmp_path / 'other_ca'
    sros2.keystore.create_keystore(other_ca)
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device_ks, external_ca=True, trust_bundle=_trust_bundle_of(ca_ks, tmp_path / 't.pem'))
    request, response = tmp_path / 'r.zip', tmp_path / 's.zip'
    sros2.keystore.create_enclave(device_ks, '/node')
    sros2.keystore.prepare_enrollment(device_ks, '/node', request)
    sros2.keystore.sign_enrollment(ca_ks, request, response)
    enclave_dir = device_ks / 'enclaves' / 'node'

    def rejected(resp, match):
        with pytest.raises(sros2.errors.EnrollmentError, match=match):
            sros2.keystore.import_enrollment(device_ks, '/node', resp)
        assert not (enclave_dir / 'cert.pem').exists()
        assert _enrollment.is_pending(device_ks, '/node')

    # CA side: unauthorized identity, modified CSR, governance not the CA's
    with pytest.raises(sros2.errors.EnrollmentError, match='not authorized'):
        sros2.keystore.sign_enrollment(
            ca_ks, request, tmp_path / 'x.zip', allowed_identities=['/someone_else'])

    def flip_signature_bit(pem: bytes) -> bytes:
        csr = x509.load_pem_x509_csr(pem)
        der = bytearray(csr.public_bytes(serialization.Encoding.DER))
        der[-1] ^= 0x01
        return x509.load_der_x509_csr(bytes(der)).public_bytes(serialization.Encoding.PEM)

    bad_csr = _tamper(request, tmp_path / 'bad_csr.zip', 'req.csr', flip_signature_bit)
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.sign_enrollment(ca_ks, bad_csr, tmp_path / 'x.zip')
    bad_gov = _tamper(request, tmp_path / 'bad_gov.zip', 'governance.xml',
                      lambda d: d.replace(b'<id>', b'<id>9', 1))
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.sign_enrollment(ca_ks, bad_gov, tmp_path / 'x.zip')

    # Device side: untrusted issuer (a different CA signed it)
    untrusted = tmp_path / 'untrusted.zip'
    sros2.keystore.sign_enrollment(other_ca, request, untrusted)
    rejected(untrusted, 'trust anchor')
    # stale / foreign response: request ID does not match the pending request
    rejected(_rewrite_manifest(response, tmp_path / 'stale.zip',
                               request_id='00000000-0000-0000-0000-000000000000'),
             'request ID')
    # response for another identity
    rejected(_rewrite_manifest(response, tmp_path / 'ident.zip', identity='/other'),
             'different identity')
    # modified permissions after signing: digest mismatch, and if the manifest is
    # fixed up too the S/MIME signature no longer covers the content
    widen = lambda d: d.replace(b'<allow_rule>', b'<allow_rule><!-- x -->', 1)  # noqa: E731
    tampered = _tamper(response, tmp_path / 'perm.zip', 'permissions.xml', widen)
    rejected(tampered, 'does not match its manifest')
    with zipfile.ZipFile(tampered) as z:
        fixed_inputs = json.loads(z.read('manifest.json'))['inputs']
        fixed_inputs['permissions.xml'] = _enrollment._sha256(z.read('permissions.xml'))
    rejected(_rewrite_manifest(tampered, tmp_path / 'perm2.zip', inputs=fixed_inputs),
             'not what was approved')
    # certificate swapped for one issued to a different key by the trusted CA,
    # with the manifest digests patched to match: the key binding check catches it
    other_request, other_response = tmp_path / 'r2.zip', tmp_path / 's2.zip'
    sros2.keystore.create_enclave(device_ks, '/node2')
    sros2.keystore.prepare_enrollment(device_ks, '/node2', other_request)
    sros2.keystore.sign_enrollment(ca_ks, other_request, other_response)
    with zipfile.ZipFile(other_response) as z:
        other_cert = z.read('cert.pem')
    swapped = _tamper(response, tmp_path / 'wrongkey.zip', 'cert.pem', lambda d: other_cert)
    rejected(swapped, 'does not match its manifest')
    with zipfile.ZipFile(swapped) as z:
        inputs = json.loads(z.read('manifest.json'))['inputs']
        inputs['cert.pem'] = _enrollment._sha256(other_cert)
    rejected(_rewrite_manifest(swapped, tmp_path / 'wrongkey2.zip', inputs=inputs),
             'does not contain the enclave key')
    # wrong key: the local key changed after the request was prepared
    key_backup = (enclave_dir / 'public_key.pem').read_bytes()
    (enclave_dir / 'public_key.pem').write_bytes(
        (device_ks / 'enclaves' / 'node2' / 'public_key.pem').read_bytes())
    rejected(response, 'no longer matches')
    (enclave_dir / 'public_key.pem').write_bytes(key_backup)

    # The genuine response still works after all the rejections
    sros2.keystore.import_enrollment(device_ks, '/node', response)
    _verify_enrolled(device_ks, ca_ks, '/node')


def test_trust_bundle_validation(tmp_path):
    ca_ks = tmp_path / 'ca'
    sros2.keystore.create_keystore(ca_ks)
    sros2.keystore.create_enclave(ca_ks, '/leaf')
    leaf = tmp_path / 'leaf.pem'
    leaf.write_bytes((ca_ks / 'enclaves' / 'leaf' / 'cert.pem').read_bytes())
    with pytest.raises(sros2.errors.EnrollmentError, match='not a CA'):
        sros2.keystore.create_keystore(tmp_path / 'd1', external_ca=True, trust_bundle=leaf)
    empty = tmp_path / 'empty.pem'
    empty.write_text('')
    with pytest.raises(sros2.errors.EnrollmentError):
        sros2.keystore.create_keystore(tmp_path / 'd2', external_ca=True, trust_bundle=empty)


def _fastdds_ca_file_check(ca_file: Path) -> None:
    """
    Verify a runtime CA file exactly as Fast-DDS FileProvider::load_identity_ca does.

    Every certificate of the file goes into the store and the first one is
    verified with X509_STRICT | CHECK_SS_SIGNATURE | POLICY_CHECK.
    """
    openssl = shutil.which('openssl')
    if openssl is None:
        pytest.skip('openssl binary not available')
    first = x509.load_pem_x509_certificates(ca_file.read_bytes())[0]
    first_pem = ca_file.with_suffix('.first.pem')
    first_pem.write_bytes(first.public_bytes(serialization.Encoding.PEM))
    result = subprocess.run([
        openssl, 'verify', '-x509_strict', '-check_ss_sig', '-policy_check',
        '-CAfile', str(ca_file), str(first_pem)], capture_output=True, text=True)
    assert result.returncode == 0, f'{ca_file}: {result.stderr}{result.stdout}'


def _legacy_root(tmp_path: Path, name: str):
    """Build a self-signed CA as upstream SROS2 made it: critical basicConstraints only."""
    from cryptography.hazmat.primitives.asymmetric import ec as _ec
    key = _ec.generate_private_key(_ec.SECP256R1())
    subject = x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, name)])
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = x509.CertificateBuilder().subject_name(subject).issuer_name(subject).public_key(
        key.public_key()).serial_number(x509.random_serial_number()).not_valid_before(
        now).not_valid_after(now + datetime.timedelta(days=30)).add_extension(
        x509.BasicConstraints(ca=True, path_length=1), critical=True).sign(key, hashes.SHA256())
    pem = tmp_path / f'{name}.pem'
    _utilities.write_cert(cert, pem)
    return key, subject, cert, pem


def _openssl_verify(cert: Path, *ca_files: Path, untrusted=()) -> bool:
    openssl = shutil.which('openssl')
    if openssl is None:
        pytest.skip('openssl binary not available')
    command = [openssl, 'verify']
    for ca in ca_files:
        command += ['-CAfile', str(ca)]
    for extra in untrusted:
        command += ['-untrusted', str(extra)]
    return subprocess.run(command + [str(cert)], capture_output=True).returncode == 0


def _make_intermediate(tmp_path: Path, root_ks: Path, name: str, **pkcs11_options) -> Path:
    """create_keystore --intermediate-ca, signed by an SROS2 root, then --import --ca-cert."""
    ks = tmp_path / name
    csr = tmp_path / f'{name}.csr'
    sros2.keystore.create_keystore(
        ks, intermediate_ca=True, csr_out=csr, ca_common_name=f'{name} CA', **pkcs11_options)
    assert sros2.keystore.is_pending_ca_keystore(ks)
    assert not sros2.keystore.is_valid_keystore(ks)
    assert not (ks / 'public' / 'ca.cert.pem').exists()
    request = x509.load_pem_x509_csr(csr.read_bytes())
    assert request.extensions.get_extension_for_class(x509.BasicConstraints).value.ca
    # Locally creating enclaves is impossible until the CA certificate arrives
    with pytest.raises(sros2.errors.InvalidKeystoreError):
        sros2.keystore.create_enclave(ks, '/early')

    issued = tmp_path / f'{name}.cert.pem'
    sros2.keystore.issue_ca_certificate(root_ks, csr, issued)
    chain = x509.load_pem_x509_certificates(issued.read_bytes())
    assert [c.subject.rfc4514_string() for c in chain] == [f'CN={name} CA', 'CN=sros2CA']
    assert chain[0].extensions.get_extension_for_class(
        x509.BasicConstraints).value.path_length == 0
    sros2.keystore.import_ca_certificate(ks, issued)
    assert sros2.keystore.is_valid_keystore(ks)
    assert not sros2.keystore.is_pending_ca_keystore(ks)
    # ca.cert.pem = own certificate followed by the chain to the root
    installed = x509.load_pem_x509_certificates((ks / 'public' / 'ca.cert.pem').read_bytes())
    assert installed == chain
    assert _utilities.load_cert(ks / 'public' / 'ca.cert.pem').subject == chain[0].subject
    _verify_smime(ks / 'enclaves' / 'governance.p7s', root_ks / 'public' / 'ca.cert.pem')
    return ks


def test_intermediate_ca_software(tmp_path):
    root_ks = tmp_path / 'root'
    sros2.keystore.create_keystore(root_ks)
    inter_ks = _make_intermediate(tmp_path, root_ks, 'factory')

    # Local enclaves created by the intermediate: leaf chains through it to the root,
    # and the enclave sees the full chain through the usual symlinks
    sros2.keystore.create_enclave(inter_ks, '/local')
    enclave = inter_ks / 'enclaves' / 'local'
    assert _openssl_verify(enclave / 'cert.pem', enclave / 'identity_ca.cert.pem')
    assert not _openssl_verify(enclave / 'cert.pem', root_ks / 'public' / 'ca.cert.pem')
    assert len(x509.load_pem_x509_certificates(
        (enclave / 'identity_ca.cert.pem').read_bytes())) == 2

    # Devices trust only the root and are enrolled by the intermediate
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device_ks, external_ca=True,
        trust_bundle=_trust_bundle_of(root_ks, tmp_path / 'root.pem'))
    request, response = tmp_path / 'r.zip', tmp_path / 's.zip'
    sros2.keystore.create_enclave(device_ks, '/node')
    sros2.keystore.prepare_enrollment(device_ks, '/node', request)
    sros2.keystore.sign_enrollment(inter_ks, request, response)
    with zipfile.ZipFile(response) as z:
        returned = x509.load_pem_x509_certificates(z.read('identity_ca.cert.pem'))
    assert [c.subject.rfc4514_string() for c in returned] == ['CN=factory CA', 'CN=sros2CA']
    sros2.keystore.import_enrollment(device_ks, '/node', response)

    enclave = device_ks / 'enclaves' / 'node'
    cert = _utilities.load_cert(enclave / 'cert.pem')
    assert cert.issuer.rfc4514_string() == 'CN=factory CA'
    # The device's runtime CA files now carry intermediate + root, anchors unchanged
    runtime = x509.load_pem_x509_certificates((enclave / 'identity_ca.cert.pem').read_bytes())
    assert [c.subject.rfc4514_string() for c in runtime] == ['CN=factory CA', 'CN=sros2CA']
    anchors = x509.load_pem_x509_certificates(
        (device_ks / 'public' / 'trust_anchors.pem').read_bytes())
    assert [c.subject.rfc4514_string() for c in anchors] == ['CN=sros2CA']
    assert _openssl_verify(enclave / 'cert.pem', enclave / 'identity_ca.cert.pem')
    _verify_smime(enclave / 'permissions.p7s', enclave / 'permissions_ca.cert.pem')
    _verify_smime(enclave / 'governance.p7s', enclave / 'permissions_ca.cert.pem')

    # A second intermediate under the same root enrolls another enclave; both chains coexist
    inter2 = _make_intermediate(tmp_path, root_ks, 'lab')
    request2, response2 = tmp_path / 'r2.zip', tmp_path / 's2.zip'
    sros2.keystore.create_enclave(device_ks, '/node2')
    sros2.keystore.prepare_enrollment(device_ks, '/node2', request2)
    sros2.keystore.sign_enrollment(inter2, request2, response2)
    sros2.keystore.import_enrollment(device_ks, '/node2', response2)
    runtime = x509.load_pem_x509_certificates(
        (device_ks / 'public' / 'identity_ca.cert.pem').read_bytes())
    assert [c.subject.rfc4514_string() for c in runtime] == [
        'CN=factory CA', 'CN=lab CA', 'CN=sros2CA']
    for name in ('node', 'node2'):
        assert _openssl_verify(device_ks / 'enclaves' / name / 'cert.pem',
                               device_ks / 'public' / 'identity_ca.cert.pem')

    # An intermediate the device's root never issued is rejected
    stranger_root = tmp_path / 'stranger'
    sros2.keystore.create_keystore(stranger_root)
    stranger_inter = _make_intermediate(tmp_path, stranger_root, 'stranger_inter')
    request3, response3 = tmp_path / 'r3.zip', tmp_path / 's3.zip'
    sros2.keystore.create_enclave(device_ks, '/node3')
    sros2.keystore.prepare_enrollment(device_ks, '/node3', request3)
    sros2.keystore.sign_enrollment(stranger_inter, request3, response3)
    with pytest.raises(sros2.errors.EnrollmentError, match='trust anchor'):
        sros2.keystore.import_enrollment(device_ks, '/node3', response3)
    assert not (device_ks / 'enclaves' / 'node3' / 'cert.pem').exists()


def test_intermediate_ca_from_external_pki(tmp_path):
    # The CSR is signed by a PKI that is not SROS2 at all (modelled with cryptography),
    # which returns the certificate and the root separately
    from cryptography.hazmat.primitives.asymmetric import ec as _ec
    root_key = _ec.generate_private_key(_ec.SECP256R1())
    root_name = x509.Name([x509.NameAttribute(x509.oid.NameOID.COMMON_NAME, 'Corp Root')])
    root_cert = _utilities.build_cert(root_name, root_key.public_key(), ca=True, ca_key=root_key)
    root_pem = tmp_path / 'corp_root.pem'
    _utilities.write_cert(root_cert, root_pem)

    ks = tmp_path / 'site'
    csr_path = tmp_path / 'site.csr'
    sros2.keystore.create_keystore(ks, intermediate_ca=True, csr_out=csr_path,
                                   ca_common_name='Site CA')
    csr = x509.load_pem_x509_csr(csr_path.read_bytes())
    # Copy kept in the keystore matches what was handed out
    assert (ks / 'public' / 'ca.csr').read_bytes() == csr_path.read_bytes()
    inter_cert = _utilities.build_cert(
        csr.subject, csr.public_key(), ca=True, ca_key=root_key, issuer_name=root_name,
        path_length=0, key_usage=_utilities.ca_key_usage())
    inter_pem = tmp_path / 'site.cert.pem'
    _utilities.write_cert(inter_cert, inter_pem)

    # Without the root the chain cannot be completed
    with pytest.raises(sros2.errors.EnrollmentError, match='self-signed root'):
        sros2.keystore.import_ca_certificate(ks, inter_pem)
    # A certificate for a different key is refused
    other_key = _ec.generate_private_key(_ec.SECP256R1())
    wrong = _utilities.build_cert(csr.subject, other_key.public_key(), ca=True, ca_key=root_key,
                                  issuer_name=root_name)
    wrong_pem = tmp_path / 'wrong.pem'
    _utilities.write_cert(wrong, wrong_pem)
    with pytest.raises(sros2.errors.EnrollmentError, match='CA key'):
        sros2.keystore.import_ca_certificate(ks, wrong_pem, [root_pem])
    # A non-CA certificate is refused
    leaf = _utilities.build_cert(csr.subject, csr.public_key(), ca_key=root_key,
                                 issuer_name=root_name)
    leaf_pem = tmp_path / 'leaf.pem'
    _utilities.write_cert(leaf, leaf_pem)
    with pytest.raises(sros2.errors.EnrollmentError, match='not a CA'):
        sros2.keystore.import_ca_certificate(ks, leaf_pem, [root_pem])

    sros2.keystore.import_ca_certificate(ks, inter_pem, [root_pem])
    assert sros2.keystore.is_valid_keystore(ks)
    with pytest.raises(sros2.errors.EnrollmentError, match='already has'):
        sros2.keystore.import_ca_certificate(ks, inter_pem, [root_pem])
    sros2.keystore.create_enclave(ks, '/talker')
    enclave = ks / 'enclaves' / 'talker'
    assert _openssl_verify(enclave / 'cert.pem', enclave / 'identity_ca.cert.pem')
    _verify_smime(enclave / 'permissions.p7s', enclave / 'permissions_ca.cert.pem')
    _fastdds_ca_file_check(ks / 'public' / 'ca.cert.pem')
    # CA certificates SROS2 issues carry the RFC 5280 identifiers the strict check wants;
    # enclave certificates keep upstream's single extension (they are not checked strictly)
    for c in (root_cert, inter_cert):
        c.extensions.get_extension_for_class(x509.SubjectKeyIdentifier)
        c.extensions.get_extension_for_class(x509.AuthorityKeyIdentifier)
    assert len(_utilities.load_cert(enclave / 'cert.pem').extensions) == 1

    # Devices under the corporate root enroll through the site CA
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(device_ks, external_ca=True, trust_bundle=root_pem)
    request, response = tmp_path / 'r.zip', tmp_path / 's.zip'
    sros2.keystore.create_enclave(device_ks, '/robot')
    sros2.keystore.prepare_enrollment(device_ks, '/robot', request)
    sros2.keystore.sign_enrollment(ks, request, response)
    sros2.keystore.import_enrollment(device_ks, '/robot', response)
    enclave = device_ks / 'enclaves' / 'robot'
    assert _utilities.load_cert(enclave / 'cert.pem').issuer.rfc4514_string() == 'CN=Site CA'
    assert _openssl_verify(enclave / 'cert.pem', enclave / 'identity_ca.cert.pem')
    _fastdds_ca_file_check(enclave / 'identity_ca.cert.pem')
    _fastdds_ca_file_check(enclave / 'permissions_ca.cert.pem')

    # Trust anchors must be roots: pinning the intermediate alone is refused with a reason
    with pytest.raises(sros2.errors.EnrollmentError, match='self-signed root'):
        sros2.keystore.create_keystore(tmp_path / 'd2', external_ca=True, trust_bundle=inter_pem)


def test_intermediate_ca_needs_strict_compliant_root(tmp_path):
    """A root without keyUsage/SKID works alone but cannot head a chain: refused up front."""
    root_key, root_name, root_cert, root_pem = _legacy_root(tmp_path, 'Old Root')
    # Alone it passes the runtime check (OpenSSL skips the strict profile for one cert)
    _fastdds_ca_file_check(root_pem)

    ks = tmp_path / 'site'
    csr_path = tmp_path / 'site.csr'
    sros2.keystore.create_keystore(ks, intermediate_ca=True, csr_out=csr_path,
                                   ca_common_name='Site CA')
    csr = x509.load_pem_x509_csr(csr_path.read_bytes())
    inter = _utilities.build_cert(
        csr.subject, csr.public_key(), ca=True, ca_key=root_key, issuer_name=root_name,
        path_length=0)
    inter_pem = tmp_path / 'site.cert.pem'
    _utilities.write_cert(inter, inter_pem)
    # The intermediate itself is fine; the chain fails strict verification because of the root
    with pytest.raises(sros2.errors.EnrollmentError,
                       match='rejected by the DDS runtime.*key usage.*re-created'):
        sros2.keystore.import_ca_certificate(ks, inter_pem, [root_pem])
    assert sros2.keystore.is_pending_ca_keystore(ks)
    assert not (ks / 'public' / 'ca.cert.pem').exists()

    # An intermediate lacking the identifiers is refused the same way, even under a good root
    root_ks = tmp_path / 'root_ks'
    sros2.keystore.create_keystore(root_ks)
    good_cert = _utilities.load_cert(root_ks / 'public' / 'ca.cert.pem')
    good_key = _utilities.load_private_key(root_ks / 'private' / 'ca.key.pem')
    now = datetime.datetime.now(datetime.timezone.utc)
    bare = x509.CertificateBuilder().subject_name(csr.subject).issuer_name(
        good_cert.subject).public_key(csr.public_key()).serial_number(
        x509.random_serial_number()).not_valid_before(now).not_valid_after(
        now + datetime.timedelta(days=30)).add_extension(
        x509.BasicConstraints(ca=True, path_length=0), critical=True).add_extension(
        _utilities.ca_key_usage(), critical=True).sign(good_key, hashes.SHA256())
    bare_pem = tmp_path / 'bare.pem'
    _utilities.write_cert(bare, bare_pem)
    with pytest.raises(sros2.errors.EnrollmentError,
                       match='rejected by the DDS runtime.*Authority Key Identifier'):
        sros2.keystore.import_ca_certificate(ks, bare_pem, [root_ks / 'public' / 'ca.cert.pem'])

    # A device pinning the old root is told at import time, not when the node starts
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(device_ks, external_ca=True, trust_bundle=root_pem)
    sros2.keystore.create_enclave(device_ks, '/robot')
    request, response = tmp_path / 'r.zip', tmp_path / 's.zip'
    sros2.keystore.prepare_enrollment(device_ks, '/robot', request)
    # Build the signing CA by hand under the old root, bypassing the CA certificate import
    site2 = tmp_path / 'site2'
    sros2.keystore.create_keystore(site2, intermediate_ca=True, csr_out=tmp_path / 's2.csr',
                                   ca_common_name='Site 2')
    csr2 = x509.load_pem_x509_csr((tmp_path / 's2.csr').read_bytes())
    inter2 = _utilities.build_cert(
        csr2.subject, csr2.public_key(), ca=True, ca_key=root_key, issuer_name=root_name,
        path_length=0)
    (site2 / 'public' / 'ca.cert.pem').write_bytes(_enrollment._chain_pem([inter2, root_cert]))
    for role in ('identity_ca', 'permissions_ca'):
        (site2 / 'public' / f'{role}.cert.pem').symlink_to('ca.cert.pem')
    _utilities.create_smime_signed_file(
        site2 / 'public' / 'permissions_ca.cert.pem', site2 / 'private' / 'permissions_ca.key.pem',
        site2 / 'enclaves' / 'governance.xml', site2 / 'enclaves' / 'governance.p7s')
    sros2.keystore.sign_enrollment(site2, request, response)
    before = (device_ks / 'public' / 'identity_ca.cert.pem').read_bytes()
    with pytest.raises(sros2.errors.EnrollmentError, match='rejected by the DDS runtime'):
        sros2.keystore.import_enrollment(device_ks, '/robot', response)
    assert (device_ks / 'public' / 'identity_ca.cert.pem').read_bytes() == before
    assert not (device_ks / 'enclaves' / 'robot' / 'cert.pem').exists()


@needs_token
def test_intermediate_ca_pkcs11(pkcs11_env, pin_file, tmp_path):
    # Root is a software keystore elsewhere; the intermediate's key lives on the token
    root_ks = tmp_path / 'root'
    sros2.keystore.create_keystore(root_ks)
    inter_ks = _make_intermediate(
        tmp_path, root_ks, 'hw', pkcs11=True, pin_file=str(pin_file), module=TEST_MODULE,
        token_label=TOKEN_LABEL)
    key = _utilities.load_private_key(inter_ks / 'private' / 'identity_ca.key.pem')
    assert isinstance(key, _pkcs11.Pkcs11PrivateKey)
    assert (inter_ks / 'public' / 'ca.csr').is_file()
    # The CSR was signed on the token and matches the token key
    csr = x509.load_pem_x509_csr((inter_ks / 'public' / 'ca.csr').read_bytes())
    assert csr.is_signature_valid and csr.public_key() == key.public_key()

    # Enroll a token-backed device enclave through the token-backed intermediate
    device_ks = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device_ks, external_ca=True, trust_bundle=_trust_bundle_of(root_ks, tmp_path / 'r.pem'),
        pkcs11=True, pin_file=str(pin_file), module=TEST_MODULE, token_label=TOKEN_LABEL)
    request, response = tmp_path / 'r.zip', tmp_path / 's.zip'
    sros2.keystore.create_enclave(device_ks, '/hw/node', pkcs11=True)
    sros2.keystore.prepare_enrollment(device_ks, '/hw/node', request)
    sros2.keystore.sign_enrollment(inter_ks, request, response)
    sros2.keystore.import_enrollment(device_ks, '/hw/node', response)
    enclave = device_ks / 'enclaves' / 'hw' / 'node'
    assert (enclave / 'key.p11').is_file()
    assert _openssl_verify(enclave / 'cert.pem', enclave / 'identity_ca.cert.pem')
    _verify_smime(enclave / 'permissions.p7s', enclave / 'permissions_ca.cert.pem')


def test_keystore_kind_errors(tmp_path, capsys):
    """Using a verb on the wrong kind of keystore names the kind and the verb to use instead."""
    from sros2.api import _artifact_generation

    root = tmp_path / 'root'
    sros2.keystore.create_keystore(root)
    device = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device, external_ca=True, trust_bundle=_trust_bundle_of(root, tmp_path / 'anchors.pem'))
    pending = tmp_path / 'pending'
    sros2.keystore.create_keystore(pending, intermediate_ca=True, csr_out=tmp_path / 'p.csr')
    assert sros2.keystore.keystore_kind(root) == 'ca'
    assert sros2.keystore.keystore_kind(device) == 'external_ca'
    assert sros2.keystore.keystore_kind(pending) == 'pending_ca'
    assert sros2.keystore.keystore_kind(tmp_path / 'nothing') is None

    # create_enclave works on a device keystore, but can only leave the enclave pending
    sros2.keystore.create_enclave(device, '/demo_nodes_py/talker')
    assert not (device / 'enclaves' / 'demo_nodes_py' / 'talker' / 'cert.pem').exists()
    assert (device / 'enclaves' / 'demo_nodes_py' / 'talker' / 'req.csr').is_file()
    # An intermediate without its certificate cannot create enclaves at all
    with pytest.raises(sros2.errors.InvalidKeystoreError,
                       match='--intermediate-ca.*enrollment --import --ca-cert'):
        sros2.keystore.create_enclave(pending, '/demo_nodes_py/talker')
    # Enrollment verbs on a keystore that has its own CA
    sros2.keystore.create_enclave(root, '/x')
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='own CA.*create_enclave'):
        sros2.keystore.prepare_enrollment(root, '/x', tmp_path / 'r.zip')
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='own CA.*create_enclave'):
        sros2.keystore.import_enrollment(root, '/x', tmp_path / 'r.zip')
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='waiting for its certificate'):
        sros2.keystore.prepare_enrollment(pending, '/x', tmp_path / 'r.zip')
    # A CA that cannot sign yet cannot act as enrollment CA either
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='--external-ca'):
        sros2.keystore.sign_enrollment(device, tmp_path / 'r.zip', tmp_path / 'o.zip')
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='--intermediate-ca'):
        sros2.keystore.issue_ca_certificate(pending, tmp_path / 'p.csr', tmp_path / 'o.pem')
    with pytest.raises(sros2.errors.InvalidKeystoreError,
                       match='--external-ca.*--intermediate-ca'):
        sros2.keystore.import_ca_certificate(device, root / 'public' / 'ca.cert.pem')
    # generate_artifacts must not "repair" such a keystore by creating a new one over it
    with pytest.raises(sros2.errors.InvalidKeystoreError, match='--external-ca'):
        _artifact_generation.generate_artifacts(device, ['/x'], [])
    assert sros2.keystore.keystore_kind(device) == 'external_ca'
    # listing works for every kind
    assert sros2.keystore.get_enclaves(pending) == set()

    # The CLI tells the user what to do next
    assert cli.main(argv=[
        'security', 'create_enclave', str(device), '/demo_nodes_py/listener']) == 0
    out = capsys.readouterr().out
    assert "enclave '/demo_nodes_py/listener' is pending" in out
    assert 'enrollment' in out and '--prepare' in out
    assert cli.main(argv=[
        'security', 'enrollment', str(device), '--prepare', '/missing',
        '--request-out', str(tmp_path / 'm.zip')]) != 0
    assert 'create it with create_enclave' in capsys.readouterr().err
    assert cli.main(argv=[
        'security', 'generate_artifacts', '-k', str(device), '-e', '/x']) != 0
    err = capsys.readouterr().err
    assert 'is not a valid keystore: it was created with --external-ca' in err
    assert 'create_enclave' in err and 'enrollment --prepare' in err


def test_registered_verbs():
    # PKCS#11 support is exposed as options on the existing verbs; the only new verb is
    # enrollment, whose --prepare / --sign / --import modes cover the exchange with a
    # CA on another machine and the import of an intermediate CA certificate
    from ros2cli.entry_points import get_entry_points
    verbs = set(get_entry_points('sros2.verb'))
    assert verbs == {
        'create_enclave', 'create_keystore', 'create_permission', 'generate_artifacts',
        'generate_policy', 'list_enclaves', 'enrollment'}


def test_enrollment_verb_modes(tmp_path, capsys):
    """One verb, one mode at a time, options checked against the mode."""
    root = tmp_path / 'root'
    sros2.keystore.create_keystore(root)
    site = tmp_path / 'site'
    sros2.keystore.create_keystore(site, intermediate_ca=True, csr_out=tmp_path / 'site.csr',
                                   ca_common_name='Site')
    device = tmp_path / 'device'
    sros2.keystore.create_keystore(
        device, external_ca=True, trust_bundle=_trust_bundle_of(root, tmp_path / 'anchors.pem'))

    def run(*argv):
        rc = cli.main(argv=['security', 'enrollment', *argv])
        return rc, capsys.readouterr().err

    # Mode is mandatory and exclusive
    with pytest.raises(SystemExit):
        run(str(device))
    with pytest.raises(SystemExit):
        run(str(device), '--prepare', '/x', '--sign', 'r.zip')
    # Options from another mode are refused rather than ignored
    rc, err = run(str(device), '--prepare', '/x', '--request-out', str(tmp_path / 'r.zip'),
                  '--allow', '/x')
    assert rc != 0 and '--allow does not apply to --prepare' in err
    rc, err = run(str(device), '--prepare', '/x')
    assert rc != 0 and '--prepare needs --request-out' in err
    rc, err = run(str(root), '--sign', str(tmp_path / 'site.csr'), '--ca',
                  '--response-out', str(tmp_path / 'c.pem'), '--policy', 'p.xml')
    assert rc != 0 and '--policy does not apply to --sign --ca' in err
    rc, err = run(str(device), '--import', '/x')
    assert rc != 0 and 'needs --response' in err
    rc, err = run(str(device), '--import')
    assert rc != 0 and 'enclave NAME and --response, or --ca-cert' in err
    rc, err = run(str(site), '--import', '/x', '--ca-cert', str(tmp_path / 'c.pem'))
    assert rc != 0 and 'takes no enclave NAME' in err

    # The CA chain: --sign --ca on the root, --import --ca-cert on the intermediate
    rc, _ = run(str(root), '--sign', str(tmp_path / 'site.csr'), '--ca',
                '--response-out', str(tmp_path / 'site.cert.pem'))
    assert rc == 0
    rc, _ = run(str(site), '--import', '--ca-cert', str(tmp_path / 'site.cert.pem'))
    assert rc == 0 and sros2.keystore.is_valid_keystore(site)
    # The enclave: create_enclave, then --prepare / --sign / --import
    sros2.keystore.create_enclave(device, '/robot/talker')
    _enroll(device, site, '/robot/talker', tmp_path)
    _verify_enrolled(device, site, '/robot/talker')


def test_installed_modules_from_p11kit_config(tmp_path, monkeypatch):
    fake_lib = tmp_path / 'lib' / 'libvendor_pkcs11.so'
    fake_lib.parent.mkdir()
    fake_lib.write_bytes(b'')
    config_dir = tmp_path / 'modules'
    config_dir.mkdir()
    (config_dir / 'vendor.module').write_text(f'module: {fake_lib}\ncritical: no\n')
    (config_dir / 'missing.module').write_text('module: libdoes_not_exist_sros2.so\n')
    monkeypatch.setattr(_pkcs11, '_p11kit_config_dirs', lambda: [config_dir])
    monkeypatch.delenv(_pkcs11.MODULE_ENV, raising=False)

    assert _pkcs11.installed_modules() == {'vendor': str(fake_lib)}
    # a p11-kit module name, a path and the environment variable all resolve
    assert _pkcs11.find_module('vendor') == str(fake_lib)
    assert _pkcs11.find_module(str(fake_lib)) == str(fake_lib)
    monkeypatch.setenv(_pkcs11.MODULE_ENV, 'vendor')
    assert _pkcs11.find_module() == str(fake_lib)
    with pytest.raises(sros2.errors.Pkcs11Error, match='vendor'):
        _pkcs11.find_module('other')


@needs_token
def test_auto_detection_skips_dead_module(pkcs11_env, tmp_path, monkeypatch):
    # A module that is installed but cannot initialise (no device) must be skipped
    dead = tmp_path / 'libdead_pkcs11.so'
    dead.write_bytes(b'not a shared object')
    config_dir = tmp_path / 'modules'
    config_dir.mkdir()
    (config_dir / 'dead.module').write_text(f'module: {dead}\n')
    (config_dir / 'live.module').write_text(f'module: {TEST_MODULE}\n')
    monkeypatch.setattr(_pkcs11, '_p11kit_config_dirs', lambda: [config_dir])
    monkeypatch.setattr(_pkcs11, '_DEFAULT_MODULE_NAMES', (dead.name,))
    monkeypatch.setattr(_pkcs11, '_module_search_dirs', lambda: [tmp_path])
    monkeypatch.delenv(_pkcs11.MODULE_ENV, raising=False)
    assert _pkcs11.find_module() == TEST_MODULE


@needs_token
def test_generate_artifacts_pkcs11(pkcs11_env, pin_file, tmp_path):
    keystore_dir = tmp_path / 'ks'
    assert cli.main(argv=[
        'security', 'generate_artifacts', '-k', str(keystore_dir), '-e', '/a/node', '/b/node',
        '--pkcs11', '--pin-file', str(pin_file), '--module', TEST_MODULE,
        '--token-label', TOKEN_LABEL, '--module-env', 'EXAMPLE_VENDOR_CFG=/etc/example.cfg']) == 0
    assert sros2.keystore.is_valid_keystore(keystore_dir)
    assert 'export EXAMPLE_VENDOR_CFG=/etc/example.cfg' in (
        keystore_dir / _pkcs11.ENV_FILE).read_text()
    assert (keystore_dir / 'private' / 'ca.key.p11').is_file()
    for name in ('a', 'b'):
        enclave_dir = keystore_dir / 'enclaves' / name / 'node'
        assert (enclave_dir / 'key.p11').is_file()
        key = _utilities.load_private_key(enclave_dir / 'key.pem')
        assert isinstance(key, _pkcs11.Pkcs11PrivateKey)
        _verify_cert_chain(
            _utilities.load_cert(enclave_dir / 'cert.pem'),
            _utilities.load_cert(keystore_dir / 'public' / 'ca.cert.pem'))
