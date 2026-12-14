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
Hardware-backed keys for SROS2 through the standard PKCS#11 (Cryptoki) API.

Everything in this module talks to the security device exclusively through
PKCS#11, so it works unchanged with any conforming module: tpm2-pkcs11 on a
discrete or firmware TPM 2.0, SoftHSM2, OpenSC/smart cards, HSM client
libraries, OP-TEE's PKCS#11 TA, or a vendor supplied module. Nothing here
depends on a particular vendor SDK, TPM handle layout or key blob format; the
module keeps the private key material and SROS2 only ever holds opaque object
references (token label, object label and CKA_ID).

Only two mechanisms are required from the module:

* ``CKM_EC_KEY_PAIR_GEN`` for NIST P-256 (``prime256v1``), the curve mandated
  by DDS-Security section 9.3.1
* ``CKM_ECDSA`` over a pre-computed SHA-256 digest

A keystore records the module it was created with in ``pkcs11.json`` at its
root so that later operations (creating enclaves, signing permissions) reuse
the same module and token without any extra command line arguments.

The token PIN never appears on the command line. It is read from a file
(``--pin-file``, ``$SROS2_PKCS11_PIN_FILE``, or the file recorded in
``pkcs11.json``); when a keystore adopts a token and no PIN file exists yet, a
random PIN is generated into ``<keystore>/private/pkcs11.pin`` (mode 0600).
Generated ``key.p11`` URIs reference that file with ``pin-source=file:...``
rather than embedding the PIN.
"""

import atexit
import contextlib
import json
import os
import pathlib
import re
import secrets
import shutil
import sys
import sysconfig
import tempfile
from typing import Any
import urllib.parse

from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric import utils as asym_utils

import sros2.errors

MODULE_ENV = 'SROS2_PKCS11_MODULE'
PIN_FILE_ENV = 'SROS2_PKCS11_PIN_FILE'
DEFAULT_PIN_FILE = 'pkcs11.pin'  # created under <keystore>/private/
_GENERATED_PIN_BYTES = 16  # 32 hex characters
CONFIG_FILE = 'pkcs11.json'
# Fallback token label when no keystore directory name is available
DEFAULT_TOKEN_LABEL = 'ros2_security'
# CK_TOKEN_INFO.label is 32 bytes
TOKEN_LABEL_MAX = 32


def default_token_label(keystore_path: pathlib.Path | None) -> str:
    """
    Derive the token label for a keystore from its directory name.

    Each keystore then gets its own token (and PIN) on a shared device, so a
    CA keystore and a device keystore on one machine never collide. Runs of
    characters outside ``[A-Za-z0-9._-]`` become one ``_`` and the result is
    cut to the 32 bytes PKCS#11 allows.
    """
    if keystore_path is None:
        return DEFAULT_TOKEN_LABEL
    name = pathlib.Path(keystore_path).resolve().name
    label = re.sub(r'[^A-Za-z0-9._-]+', '_', name).strip('_')[:TOKEN_LABEL_MAX]
    return label or DEFAULT_TOKEN_LABEL


KEYSTORE_PLACEHOLDER = '${KEYSTORE}'

# DER encoding of the prime256v1 / secp256r1 named curve OID (1.2.840.10045.3.1.7)
_EC_PARAMS_P256 = bytes.fromhex('06082a8648ce3d030107')
_TOKEN_LABEL_LEN = 32

# Candidate module file names, in order of preference, used when no module is
# configured. tpm2-pkcs11 first to match the historical TPM based behaviour.
# The p11-kit proxy is deliberately not probed: it aggregates every installed
# module (including ones whose device is absent) and can be selected explicitly.
_DEFAULT_MODULE_NAMES = (
    'libtpm2_pkcs11.so',
    'libtpm2_pkcs11.so.1',
    'libsofthsm2.so',
    'opensc-pkcs11.so',
)
_SKIP_REGISTERED = ('p11-kit-trust', 'p11-kit-proxy')

# Per-module defaults applied when the module is selected automatically. They
# are ordinary environment variables documented by the respective module and
# are simply ignored by any other module.
_MODULE_ENV_DEFAULTS = {
    'libtpm2_pkcs11': {'TPM2_PKCS11_STORE': KEYSTORE_PLACEHOLDER + '/.tpm2_pkcs11'},
}
# Module configuration variables that are recorded only if the operator had
# them exported while provisioning, so that the runtime can be given the same
# values (see Pkcs11Config.write_env_file). Keyed by the module's file name
# stem. These are the variables the respective modules document; a module not
# listed here, or one using different variables, can be covered with
# --module-env / $SROS2_PKCS11_MODULE_ENV without changing SROS2.
_MODULE_ENV_CAPTURE = {
    'libtpm2_pkcs11': ('TPM2_PKCS11_TCTI', 'TPM2_PKCS11_BACKEND', 'TPM2_PKCS11_LOG_LEVEL'),
    'libsofthsm2': ('SOFTHSM2_CONF',),
    'opensc-pkcs11': ('OPENSC_CONF',),
    'onepin-opensc-pkcs11': ('OPENSC_CONF',),
    'yubihsm_pkcs11': ('YUBIHSM_PKCS11_CONF',),
    'libCryptoki2_64': ('ChrystokiConfigurationPath',),   # Thales Luna
    'libCryptoki2': ('ChrystokiConfigurationPath',),
    'libcs_pkcs11_R2': ('CS_PKCS11_R2_CFG',),             # Utimaco CryptoServer
    'libcs_pkcs11_R3': ('CS_PKCS11_R3_CFG',),
    'libcknfast': ('NFAST_HOME',),                        # Entrust nShield
    'libkmsp11': ('KMS_PKCS11_CONFIG',),                  # Google Cloud KMS
    'libkryoptic_pkcs11': ('KRYOPTIC_CONF',),
    'p11-kit-client': ('P11_KIT_SERVER_ADDRESS',),
}
# Comma separated extra variable names to capture, for modules not listed above
MODULE_ENV_ENV = 'SROS2_PKCS11_MODULE_ENV'
# Shell-sourceable (export KEY=VALUE) and plain KEY=VALUE (systemd EnvironmentFile=,
# docker --env-file) renderings of the same runtime environment
ENV_FILE = 'pkcs11.env'
ENV_LIST_FILE = 'pkcs11.env.list'


def _module_search_dirs() -> list[pathlib.Path]:
    dirs = []
    multiarch = sysconfig.get_config_var('MULTIARCH')
    if multiarch:
        dirs.append(pathlib.Path('/usr/lib', multiarch, 'pkcs11'))
        dirs.append(pathlib.Path('/usr/lib', multiarch, 'softhsm'))
        dirs.append(pathlib.Path('/usr/lib', multiarch))
    dirs += [
        pathlib.Path('/usr/lib64/pkcs11'),
        pathlib.Path('/usr/lib/pkcs11'),
        pathlib.Path('/usr/lib/softhsm'),
        pathlib.Path('/usr/lib64'),
        pathlib.Path('/usr/lib'),
        pathlib.Path('/usr/local/lib/pkcs11'),
        pathlib.Path('/usr/local/lib'),
    ]
    return dirs


def _p11kit_config_dirs() -> list[pathlib.Path]:
    # Same precedence as p11-kit: user configuration, then system, then packaged defaults
    return [
        pathlib.Path(os.path.expanduser('~/.config/pkcs11/modules')),
        pathlib.Path('/etc/pkcs11/modules'),
        pathlib.Path('/usr/share/p11-kit/modules'),
    ]


def _resolve_file_name(name: str) -> str | None:
    if os.sep in name:
        return name if pathlib.Path(name).is_file() else None
    for directory in _module_search_dirs():
        path = directory / name
        if path.is_file():
            return str(path)
    return None


def installed_modules() -> dict[str, str]:
    """
    Return the PKCS#11 modules registered with p11-kit, as ``{name: path}``.

    These are the names shown by ``p11-kit list-modules`` (``softhsm2``,
    ``tpm2_pkcs11``, ``opensc-pkcs11``, ...), read from the ``*.module`` files
    so that a vendor module installed with a p11-kit configuration snippet is
    selectable by name without any SROS2 change.
    """
    modules: dict[str, str] = {}
    for directory in reversed(_p11kit_config_dirs()):
        if not directory.is_dir():
            continue
        for config in sorted(directory.glob('*.module')):
            path = None
            try:
                for line in config.read_text().splitlines():
                    key, sep, value = line.partition(':')
                    if sep and key.strip() == 'module':
                        path = _resolve_file_name(value.strip())
                        break
            except OSError:
                continue
            if path is not None:
                modules[config.stem] = path
    return modules


def find_module(name_or_path: str | None = None) -> str:
    """
    Resolve the PKCS#11 module shared object to use.

    ``name_or_path`` (or ``SROS2_PKCS11_MODULE``) may be an absolute path, a
    shared object file name looked up in the usual library directories
    (``libsofthsm2.so``), or a p11-kit module name (``softhsm2``,
    ``tpm2_pkcs11``). Without either, well known modules and then any module
    registered with p11-kit are tried in turn, and the first one that loads
    and reports a slot with a token is used; an installed module whose device
    is absent (for example tpm2-pkcs11 on a machine without a TPM) is skipped.
    """
    candidate = name_or_path or os.environ.get(MODULE_ENV)
    registered = installed_modules()
    if candidate:
        path = _resolve_file_name(candidate)
        if path is None:
            path = registered.get(candidate)
        if path is None:
            raise sros2.errors.Pkcs11Error(
                f"PKCS#11 module '{candidate}' not found; "
                f'{_describe_installed(registered)}')
        return path

    # Probing needs the bindings; fail with the install hint rather than "no module"
    _import_pykcs11()
    candidates: list[str] = []
    for name in _DEFAULT_MODULE_NAMES:
        path = _resolve_file_name(name)
        if path is not None and path not in candidates:
            candidates.append(path)
    for name, path in registered.items():
        if name not in _SKIP_REGISTERED and path not in candidates:
            candidates.append(path)
    for path in candidates:
        if _module_has_token(path):
            return path
    raise sros2.errors.Pkcs11Error(
        'no usable PKCS#11 module found; install one (e.g. libtpm2-pkcs11-1 or softhsm2), '
        f'check that its device is present, or pass --module / set {MODULE_ENV} '
        f'({_describe_installed(registered)})')


def _module_has_token(module_path: str) -> bool:
    """Load a module and check that at least one slot with a token is present."""
    config = Pkcs11Config(module_path, env=_env_defaults_for(module_path))
    try:
        with config.environment(None), suppress_stderr():
            lib = _open_lib(module_path)
            try:
                return bool(lib.getSlotList(tokenPresent=True))
            finally:
                _close_lib(lib)
    except Exception:
        return False


def _env_defaults_for(module_path: str) -> dict[str, str]:
    """
    Return the environment to record for a module when a keystore adopts it.

    A variable the user has already exported (for example an existing
    ``TPM2_PKCS11_STORE``) is recorded with its absolute value so that later
    commands on the keystore reach the same store whether or not the variable
    is exported again; otherwise the keystore-relative default is used.
    """
    stem = pathlib.Path(module_path).name.split('.')[0]
    env = {}
    for key, default in _MODULE_ENV_DEFAULTS.get(stem, {}).items():
        exported = os.environ.get(key)
        env[key] = os.path.abspath(exported) if exported else default
    for key in _MODULE_ENV_CAPTURE.get(stem, ()):
        exported = os.environ.get(key)
        if exported:
            env[key] = exported
    return env


def _requested_module_env(module_env: dict[str, str | None] | None) -> dict[str, str]:
    """
    Variables the operator asked to record, from ``--module-env`` and ``$SROS2_PKCS11_MODULE_ENV``.

    A name without a value is taken from the current environment and must be
    exported; a ``NAME=VALUE`` entry records the value as given.
    """
    requested: dict[str, str | None] = {}
    for name in filter(None, os.environ.get(MODULE_ENV_ENV, '').split(',')):
        requested[name.strip()] = None
    requested.update(module_env or {})
    result = {}
    for name, value in requested.items():
        if value is None:
            value = os.environ.get(name)
            if value is None:
                raise sros2.errors.Pkcs11Error(
                    f'--module-env {name}: variable is not exported; use {name}=VALUE '
                    'or export it first')
        result[name] = value
    return result


def _describe_installed(registered: dict[str, str]) -> str:
    names = sorted(n for n in registered if n not in _SKIP_REGISTERED)
    if not names:
        return 'no modules are registered with p11-kit'
    return 'modules registered with p11-kit: ' + ', '.join(names)


class Pkcs11Config:
    """Which PKCS#11 module and token a keystore uses."""

    def __init__(
        self,
        module: str,
        token_label: str = DEFAULT_TOKEN_LABEL,
        env: dict[str, str] | None = None,
        *,
        pin_file: str | None = None,
        auto_detected: bool = False,
    ):
        self.module = module
        self.token_label = token_label
        self.env = dict(env or {})
        # Absolute path of the file holding the user PIN, once known
        self.pin_file = pin_file
        # True when nobody chose the module and the first one found was taken
        self.auto_detected = auto_detected

    @classmethod
    def resolve(
        cls,
        keystore_path: pathlib.Path | None = None,
        *,
        module: str | None = None,
        token_label: str | None = None,
        module_env: dict[str, str | None] | None = None,
    ) -> 'Pkcs11Config':
        """
        Work out the configuration for an operation.

        Explicit arguments win, then the ``SROS2_PKCS11_MODULE`` environment
        variable, then the keystore's ``pkcs11.json``, then auto-detection.
        ``module_env`` adds module configuration variables to record on top of
        the built-in knowledge of well known modules.
        """
        saved = cls.load(keystore_path) if keystore_path is not None else None
        env_module = os.environ.get(MODULE_ENV)
        auto_detected = False
        pin_file = saved.pin_file if saved is not None else None

        if module is None and env_module is None and saved is not None:
            module_path = saved.module
            env = dict(saved.env)
        else:
            module_path = find_module(module)
            auto_detected = module is None and env_module is None
            env = {}
            if saved is not None and saved.module == module_path:
                env = dict(saved.env)
            else:
                env = _env_defaults_for(module_path)

        env.update(_requested_module_env(module_env))

        if token_label is None:
            token_label = (saved.token_label if saved is not None
                           else default_token_label(keystore_path))
        return cls(module_path, token_label, env, pin_file=pin_file,
                   auto_detected=auto_detected)

    @classmethod
    def load(cls, keystore_path: pathlib.Path) -> 'Pkcs11Config | None':
        path = pathlib.Path(keystore_path) / CONFIG_FILE
        if not path.is_file():
            return None
        with open(path, 'r') as f:
            data = json.load(f)
        return cls(data['module'], data.get('token_label', DEFAULT_TOKEN_LABEL),
                   data.get('env', {}), pin_file=data.get('pin_file'))

    def save(self, keystore_path: pathlib.Path) -> None:
        path = pathlib.Path(keystore_path) / CONFIG_FILE
        with open(path, 'w') as f:
            data = {
                'module': self.module,
                'token_label': self.token_label,
                'env': self.env,
            }
            if self.pin_file is not None:
                data['pin_file'] = self.pin_file
            json.dump(data, f, indent=2)
            f.write('\n')

    def resolved_env(self, keystore_path: pathlib.Path | None) -> dict[str, str]:
        """
        Return the module specific environment with ``${KEYSTORE}`` expanded.

        Without a keystore (probing, entropy requests) a per-process scratch
        directory is substituted so that a module which insists on a writable
        store (tpm2-pkcs11) never writes into the user's home directory.
        """
        result = {}
        for key, value in self.env.items():
            if KEYSTORE_PLACEHOLDER in value:
                root = (pathlib.Path(keystore_path).resolve() if keystore_path is not None
                        else _scratch_dir())
                value = value.replace(KEYSTORE_PLACEHOLDER, str(root))
            result[key] = value
        return result

    @contextlib.contextmanager
    def environment(self, keystore_path: pathlib.Path | None):
        """
        Temporarily export the module's environment variables.

        Variables the user already set are never overridden. Modules read these
        at ``C_Initialize`` time, so the context must enclose the module load.
        """
        added = []
        for key, value in self.resolved_env(keystore_path).items():
            if key not in os.environ:
                os.environ[key] = value
                added.append(key)
            if key.endswith('_STORE'):
                pathlib.Path(os.environ[key]).mkdir(parents=True, exist_ok=True)
        try:
            yield
        finally:
            for key in added:
                os.environ.pop(key, None)

    def runtime_env(self, keystore_path: pathlib.Path) -> dict[str, str]:
        """
        Return every environment variable a process using this keystore's keys needs.

        The middleware loads the PKCS#11 module itself (Fast-DDS through the
        OpenSSL ``pkcs11`` engine, other stacks through the OpenSSL provider),
        so the module path and the module's own configuration must be present
        in the node's environment; nothing in a PKCS#11 URI can carry them.
        """
        env = dict(self.resolved_env(keystore_path))
        env.setdefault('PKCS11_MODULE_PATH', self.module)      # libp11 engine
        env.setdefault('PKCS11_PROVIDER_MODULE', self.module)  # OpenSSL 3 pkcs11-provider
        return env

    def write_env_file(self, keystore_path: pathlib.Path) -> pathlib.Path:
        """
        Write the runtime environment in the two formats consumers need.

        ``<keystore>/pkcs11.env`` has ``export KEY=VALUE`` lines so that a plain
        ``source pkcs11.env`` makes the variables visible to child processes
        (a bare assignment would only set a shell-local variable).
        ``<keystore>/pkcs11.env.list`` has bare ``KEY=VALUE`` lines for parsers
        that reject ``export``: systemd ``EnvironmentFile=``, ``docker
        --env-file``, ``docker compose env_file``. Neither contains secrets.
        Returns the path of the sourceable file.
        """
        env = self.runtime_env(keystore_path)
        header = '# Environment for processes that use the PKCS#11 keys of this keystore.'
        path = pathlib.Path(keystore_path) / ENV_FILE
        lines = [header, '# Generated by `ros2 security`; load with: source pkcs11.env']
        lines += [f'export {key}={_shell_quote(value)}' for key, value in env.items()]
        path.write_text('\n'.join(lines) + '\n')
        list_path = pathlib.Path(keystore_path) / ENV_LIST_FILE
        lines = [header, '# Generated by `ros2 security`; for systemd EnvironmentFile= or '
                 'docker --env-file']
        lines += [f'{key}={value}' for key, value in env.items()]
        list_path.write_text('\n'.join(lines) + '\n')
        return path


def _shell_quote(value: str) -> str:
    # Values are paths and short identifiers; quote only when the shell would
    # otherwise split or expand them, keeping the common case readable
    if value and all(c.isalnum() or c in '/._-:=+,@%' for c in value):
        return value
    return "'" + value.replace("'", "'\\''") + "'"


_SCRATCH: list[str] = []


def _scratch_dir() -> pathlib.Path:
    if not _SCRATCH:
        path = tempfile.mkdtemp(prefix='sros2-pkcs11-')
        atexit.register(shutil.rmtree, path, True)
        _SCRATCH.append(path)
    return pathlib.Path(_SCRATCH[0])


def _import_pykcs11():
    try:
        import PyKCS11
        import PyKCS11.LowLevel
    except ImportError as e:
        raise sros2.errors.Pkcs11Error(
            'the PyKCS11 Python module is required for PKCS#11 backed keys; install '
            'python3-pykcs11 (apt) or PyKCS11 (pip)') from e
    return PyKCS11


def read_pin_file(path: pathlib.Path) -> str:
    """Read a PIN from a file, ignoring a trailing newline."""
    try:
        with open(path, 'r') as f:
            pin = f.read()
    except OSError as e:
        raise sros2.errors.Pkcs11Error(f"cannot read PIN file '{path}': {e}") from e
    pin = pin.rstrip('\r\n')
    if not pin:
        raise sros2.errors.Pkcs11Error(f"PIN file '{path}' is empty")
    return pin


def write_pin_file(path: pathlib.Path, pin: str) -> None:
    """Create a PIN file readable only by its owner; refuses to overwrite."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w') as f:
        f.write(pin + '\n')


def generate_pin() -> str:
    return secrets.token_hex(_GENERATED_PIN_BYTES)


def default_pin_file(keystore_path: pathlib.Path) -> pathlib.Path:
    return pathlib.Path(keystore_path).resolve() / 'private' / DEFAULT_PIN_FILE


def _pin_file_lookup(
        keystore_path: pathlib.Path | None, pin_file: str | None
) -> tuple[pathlib.Path, bool, pathlib.Path | None]:
    """Return (PIN file path, whether it was named explicitly, the recorded path if any)."""
    explicit = pin_file or os.environ.get(PIN_FILE_ENV)
    recorded = None
    if explicit:
        path = pathlib.Path(explicit).expanduser().resolve()
    else:
        if keystore_path is None:
            raise sros2.errors.Pkcs11Error(
                f'a PIN file is required; pass --pin-file or set {PIN_FILE_ENV}')
        saved = Pkcs11Config.load(keystore_path)
        if saved is not None and saved.pin_file:
            recorded = pathlib.Path(saved.pin_file)
            path = recorded
        else:
            path = default_pin_file(keystore_path)
    return path, bool(explicit), recorded


def has_pin_file(keystore_path: pathlib.Path | None, pin_file: str | None = None) -> bool:
    """Return whether :func:`resolve_pin` would find an existing PIN file (and not generate)."""
    return _pin_file_lookup(keystore_path, pin_file)[0].is_file()


def resolve_pin(
        keystore_path: pathlib.Path | None,
        pin_file: str | None = None,
        *,
        create: bool = False) -> tuple[str, pathlib.Path]:
    """
    Find the token PIN for a keystore and return it with the file it came from.

    Lookup order: ``pin_file`` argument, ``$SROS2_PKCS11_PIN_FILE``, the file
    recorded in the keystore's ``pkcs11.json``, then
    ``<keystore>/private/pkcs11.pin``. With ``create=True`` a random PIN is
    generated into that default location when the keystore has no PIN file
    yet. A missing file that was named explicitly or recorded earlier is
    always an error: the token was initialised with that PIN and a new random
    one could not unlock it.
    """
    path, explicit, recorded = _pin_file_lookup(keystore_path, pin_file)

    if path.is_file():
        return read_pin_file(path), path
    if recorded is not None:
        raise sros2.errors.Pkcs11Error(
            f"the keystore's PIN file '{path}' is missing; restore it or pass the correct "
            'PIN with --pin-file (a new random PIN would not unlock the existing token)')
    if explicit or not create:
        raise sros2.errors.Pkcs11Error(
            f"PIN file '{path}' not found; pass --pin-file or set {PIN_FILE_ENV}")

    pin = generate_pin()
    write_pin_file(path, pin)
    print(f'Generated a random token PIN in {path} (mode 0600); keep it with the keystore',
          file=sys.stderr)
    return pin, path


def _open_lib(module_path: str):
    """Load a module (C_Initialize). Pair with :func:`_close_lib`."""
    PyKCS11 = _import_pykcs11()
    lib = PyKCS11.PyKCS11Lib()
    try:
        lib.load(module_path)
    except PyKCS11.PyKCS11Error as e:
        raise sros2.errors.Pkcs11Error(
            f"failed to load PKCS#11 module '{module_path}': {e}") from e
    return lib


def _close_lib(lib) -> None:
    # C_Finalize, so the next load re-reads the module's environment
    try:
        lib.unload()
    except Exception:
        pass


def _token_label_of(lib, slot) -> str:
    return lib.getTokenInfo(slot).label.rstrip(' \x00')


def _find_slot(lib, token_label: str):
    for slot in lib.getSlotList(tokenPresent=True):
        if _token_label_of(lib, slot) == token_label:
            return slot
    return None


def _find_initialized_slot(lib):
    PyKCS11 = _import_pykcs11()
    for slot in lib.getSlotList(tokenPresent=True):
        if lib.getTokenInfo(slot).flags & PyKCS11.LowLevel.CKF_TOKEN_INITIALIZED:
            return slot
    return None


class Session:
    """An authenticated read/write session on a PKCS#11 token."""

    def __init__(self, config: Pkcs11Config, keystore_path: pathlib.Path | None,
                 pin: str | None, *, login: bool = True, any_token: bool = False):
        self._config = config
        self._keystore_path = keystore_path
        self._pin = pin
        self._login = login
        # any_token: fall back to any initialized token (used for entropy only)
        self._any_token = any_token
        self._session: Any = None
        self._lib: Any = None
        self._env: Any = None

    def __enter__(self) -> 'Session':
        self._pk = _import_pykcs11()
        self._ll = self._pk.LowLevel
        self._env = self._config.environment(self._keystore_path)
        self._env.__enter__()
        try:
            self._lib = _open_lib(self._config.module)
            slot = _find_slot(self._lib, self._config.token_label)
            if slot is None and self._any_token:
                slot = _find_initialized_slot(self._lib)
            if slot is None:
                raise sros2.errors.Pkcs11Error(
                    f"token '{self._config.token_label}' not found in module "
                    f"'{self._config.module}'")
            try:
                self._session = self._lib.openSession(
                    slot, self._ll.CKF_SERIAL_SESSION | self._ll.CKF_RW_SESSION)
                if self._login:
                    if self._pin is None:
                        raise sros2.errors.Pkcs11Error(
                            'a PIN is required to use the PKCS#11 token; '
                            f'pass --pin-file or set {PIN_FILE_ENV}')
                    self._session.login(self._pin)
            except self._pk.PyKCS11Error as e:
                raise sros2.errors.Pkcs11Error(f'PKCS#11 session setup failed: {e}') from e
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._session is not None:
            try:
                if self._login:
                    self._session.logout()
            except Exception:
                pass
            try:
                self._session.closeSession()
            except Exception:
                pass
            self._session = None
        if self._lib is not None:
            _close_lib(self._lib)
            self._lib = None
        if self._env is not None:
            self._env.__exit__(None, None, None)
            self._env = None

    def generate_ec_keypair(self, label: str, key_id: bytes) -> tuple[Any, Any]:
        """Generate a non-extractable P-256 key pair stored on the token."""
        ll = self._ll
        public_template = [
            (ll.CKA_CLASS, ll.CKO_PUBLIC_KEY),
            (ll.CKA_KEY_TYPE, ll.CKK_EC),
            (ll.CKA_TOKEN, True),
            (ll.CKA_VERIFY, True),
            (ll.CKA_EC_PARAMS, _EC_PARAMS_P256),
            (ll.CKA_LABEL, label),
            (ll.CKA_ID, key_id),
        ]
        private_template = [
            (ll.CKA_CLASS, ll.CKO_PRIVATE_KEY),
            (ll.CKA_KEY_TYPE, ll.CKK_EC),
            (ll.CKA_TOKEN, True),
            (ll.CKA_PRIVATE, True),
            (ll.CKA_SENSITIVE, True),
            (ll.CKA_EXTRACTABLE, False),
            (ll.CKA_SIGN, True),
            (ll.CKA_LABEL, label),
            (ll.CKA_ID, key_id),
        ]
        try:
            return self._session.generateKeyPair(
                public_template, private_template, mecha=self._pk.MechanismECGENERATEKEYPAIR)
        except self._pk.PyKCS11Error as e:
            raise sros2.errors.Pkcs11Error(f'EC key pair generation failed: {e}') from e

    def _find(self, object_class, label: str, key_id: bytes | None):
        ll = self._ll
        template = [(ll.CKA_CLASS, object_class), (ll.CKA_LABEL, label)]
        if key_id is not None:
            template.append((ll.CKA_ID, key_id))
        objects = self._session.findObjects(template)
        if not objects:
            raise sros2.errors.Pkcs11Error(
                f"object '{label}' not found on token '{self._config.token_label}'")
        return objects[0]

    def find_private_key(self, label: str, key_id: bytes | None = None):
        return self._find(self._ll.CKO_PRIVATE_KEY, label, key_id)

    def find_public_key(self, label: str, key_id: bytes | None = None):
        return self._find(self._ll.CKO_PUBLIC_KEY, label, key_id)

    def public_key(self, public_handle) -> ec.EllipticCurvePublicKey:
        """Read CKA_EC_POINT from a public key object and return it as a cryptography key."""
        point = bytes(self._session.getAttributeValue(public_handle, [self._ll.CKA_EC_POINT])[0])
        return ec.EllipticCurvePublicKey.from_encoded_point(
            ec.SECP256R1(), _strip_octet_string(point))

    def sign_digest(self, private_handle, digest: bytes) -> bytes:
        """Sign a SHA-256 digest with CKM_ECDSA and return the raw r||s signature."""
        mechanism = self._pk.Mechanism(self._ll.CKM_ECDSA, None)
        try:
            return bytes(self._session.sign(private_handle, digest, mechanism))
        except self._pk.PyKCS11Error as e:
            raise sros2.errors.Pkcs11Error(f'ECDSA signing failed: {e}') from e

    def random(self, num_bytes: int) -> bytes:
        return bytes(self._session.generateRandom(num_bytes))


_P256_POINT_LEN = 65


def _strip_octet_string(data: bytes) -> bytes:
    # CKA_EC_POINT is a DER OCTET STRING wrapping the uncompressed point, but a
    # few modules hand back the bare 0x04||X||Y point instead.
    if len(data) == _P256_POINT_LEN and data[0] == 0x04:
        return data
    if not data or data[0] != 0x04:
        return data
    length = data[1]
    offset = 2
    if length & 0x80:
        num = length & 0x7F
        length = int.from_bytes(data[2:2 + num], 'big')
        offset = 2 + num
    return data[offset:offset + length]


def token_exists(config: Pkcs11Config, keystore_path: pathlib.Path | None) -> bool:
    """Return whether a token with the configured label is present, without logging in."""
    with config.environment(keystore_path):
        lib = _open_lib(config.module)
        try:
            return _find_slot(lib, config.token_label) is not None
        finally:
            _close_lib(lib)


def initialize_token(config: Pkcs11Config, keystore_path: pathlib.Path | None,
                     pin: str, so_pin: str | None = None) -> bool:
    """
    Create the token if it does not exist yet, using C_InitToken / C_InitPIN.

    Returns True if the token was created, False if one with that label existed.

    The security officer PIN defaults to the user PIN, matching the behaviour of
    the original TPM-only tooling. If a token with the configured label already
    exists it is reused untouched.
    """
    PyKCS11 = _import_pykcs11()
    ll = PyKCS11.LowLevel
    if so_pin is None:
        so_pin = pin

    with config.environment(keystore_path):
        lib = _open_lib(config.module)
        try:
            if _find_slot(lib, config.token_label) is not None:
                return False

            free_slot = None
            for slot in lib.getSlotList(tokenPresent=True):
                if not (lib.getTokenInfo(slot).flags & ll.CKF_TOKEN_INITIALIZED):
                    free_slot = slot
                    break
            if free_slot is None:
                raise sros2.errors.Pkcs11Error(
                    f"no uninitialized slot available in '{config.module}' to create token "
                    f"'{config.token_label}'; initialize it with the module's own tooling")

            info = lib.getTokenInfo(free_slot)
            for name, value in (('user', pin), ('security officer', so_pin)):
                if not info.ulMinPinLen <= len(value) <= info.ulMaxPinLen:
                    raise sros2.errors.Pkcs11Error(
                        f"the {name} PIN has {len(value)} characters but '{config.module}' "
                        f'accepts {info.ulMinPinLen} to {info.ulMaxPinLen}; provide a '
                        'suitable one with --pin-file')

            # Labels are fixed 32 byte, space padded fields; some modules reject NUL padding.
            padded_label = config.token_label.ljust(_TOKEN_LABEL_LEN)
            try:
                lib.initToken(free_slot, so_pin, padded_label)
            except PyKCS11.PyKCS11Error as e:
                raise sros2.errors.Pkcs11Error(f'C_InitToken failed: {e}') from e

            # Slot numbering may change after initialization; look the token up by label again.
            slot = _find_slot(lib, config.token_label)
            if slot is None:
                raise sros2.errors.Pkcs11Error(
                    f"token '{config.token_label}' not visible after initialization")
            try:
                session = lib.openSession(slot, ll.CKF_SERIAL_SESSION | ll.CKF_RW_SESSION)
                try:
                    session.login(so_pin, ll.CKU_SO)
                    session.initPin(pin)
                    session.logout()
                finally:
                    session.closeSession()
            except PyKCS11.PyKCS11Error as e:
                raise sros2.errors.Pkcs11Error(f'C_InitPIN failed: {e}') from e
            return True
        finally:
            _close_lib(lib)


def build_uri(token_label: str, label: str, key_id: bytes,
              pin_file: pathlib.Path | None = None) -> str:
    """
    Build an RFC 7512 PKCS#11 URI referencing a private key.

    The result is what the middleware reads from ``key.p11`` at runtime. The PIN
    is never embedded; when a PIN file is known it is referenced with
    ``pin-source=file:<absolute path>``, which libp11 (OpenSSL engine) and
    pkcs11-provider resolve themselves.
    """
    uri = (f'pkcs11:token={_uri_quote(token_label)};object={_uri_quote(label)};'
           f'id={_uri_quote_bytes(key_id)};type=private')
    if pin_file is not None:
        uri += f'?pin-source=file:{pathlib.Path(pin_file).resolve()}'
    return uri


def _pin_source_path(source: str) -> str:
    return source[len('file:'):] if source.startswith('file:') else source


def rewrite_pin_source(keystore_path: pathlib.Path, pin_file: pathlib.Path) -> int:
    """
    Point every ``.p11`` URI in a keystore at a new PIN file.

    Used when the recorded PIN file moves, so that the runtime keeps finding
    the PIN. Returns the number of files rewritten.
    """
    keystore_path = pathlib.Path(keystore_path)
    candidates = list((keystore_path / 'private').glob('*.p11'))
    candidates += list((keystore_path / 'enclaves').glob('**/key.p11'))
    count = 0
    for path in candidates:
        if path.is_symlink():
            continue
        attrs = parse_uri(path.read_text())
        new_uri = build_uri(attrs.get('token', ''), attrs.get('object', ''),
                            attrs.get('id', b''), pin_file)
        if new_uri != path.read_text().strip():
            path.write_text(new_uri)
            count += 1
    return count


def parse_uri(uri: str) -> dict[str, Any]:
    uri = uri.strip()
    if not uri.startswith('pkcs11:'):
        raise sros2.errors.Pkcs11Error(f'not a PKCS#11 URI: {uri!r}')
    body = uri[len('pkcs11:'):]
    path, _, query = body.partition('?')
    result: dict[str, Any] = {}
    for part in filter(None, path.split(';')):
        key, _, value = part.partition('=')
        if key == 'id':
            result['id'] = urllib.parse.unquote_to_bytes(value)
        else:
            result[key] = urllib.parse.unquote(value)
    for part in filter(None, query.split('&')):
        key, _, value = part.partition('=')
        result[key] = urllib.parse.unquote(value)
    return result


def _uri_quote(value: str) -> str:
    return urllib.parse.quote(value, safe='')


def _uri_quote_bytes(value: bytes) -> str:
    return ''.join(f'%{b:02x}' for b in value)


class Pkcs11PrivateKey(ec.EllipticCurvePrivateKey):
    """
    A ``cryptography`` private key whose operations are performed by a PKCS#11 token.

    Instances can be passed to ``x509.CertificateBuilder.sign()``,
    ``x509.CertificateSigningRequestBuilder.sign()`` and
    ``pkcs7.PKCS7SignatureBuilder`` in place of a software key; those call back
    into :meth:`sign`, which forwards the digest to the token.
    """

    def __init__(self, config: Pkcs11Config, label: str, key_id: bytes | None = None,
                 *, pin: str | None = None, pin_file: str | pathlib.Path | None = None,
                 keystore_path: pathlib.Path | None = None,
                 public_key: ec.EllipticCurvePublicKey | None = None):
        self._config = config
        self._label = label
        self._key_id = key_id
        self._pin = pin
        self._pin_file = pathlib.Path(pin_file) if pin_file is not None else None
        self._keystore_path = keystore_path
        self._public_key = public_key

    @classmethod
    def from_uri(cls, uri: str, *, keystore_path: pathlib.Path | None = None,
                 pin: str | None = None, pin_file: pathlib.Path | None = None,
                 config: 'Pkcs11Config | None' = None) -> 'Pkcs11PrivateKey':
        """
        Open the key a ``key.p11`` URI refers to.

        The PIN comes from, in order: the ``pin`` argument, ``pin_file``, the
        keystore's recorded PIN file when ``keystore_path`` is given, the URI's
        ``pin-source`` file, or a legacy ``pin-value`` in the URI.
        """
        attrs = parse_uri(uri)
        if config is None:
            config = Pkcs11Config.resolve(keystore_path, token_label=attrs.get('token'))
        elif attrs.get('token'):
            config = Pkcs11Config(config.module, attrs['token'], config.env,
                                  pin_file=config.pin_file)
        if pin is None and pin_file is None:
            source = attrs.get('pin-source')
            if keystore_path is not None:
                try:
                    pin, pin_file = resolve_pin(keystore_path)
                except sros2.errors.Pkcs11Error:
                    if source is None and attrs.get('pin-value') is None:
                        raise
            if pin is None and pin_file is None:
                if source:
                    pin_file = pathlib.Path(_pin_source_path(source))
                elif attrs.get('pin-value') is not None:
                    pin = attrs['pin-value']
        return cls(config, attrs.get('object', ''), attrs.get('id'),
                   pin=pin, pin_file=pin_file, keystore_path=keystore_path)

    @property
    def label(self) -> str:
        return self._label

    @property
    def key_id(self) -> bytes | None:
        return self._key_id

    @property
    def config(self) -> Pkcs11Config:
        return self._config

    @property
    def pin_file(self) -> pathlib.Path | None:
        return self._pin_file

    def _resolved_pin(self) -> str | None:
        if self._pin is None and self._pin_file is not None:
            self._pin = read_pin_file(self._pin_file)
        return self._pin

    @property
    def curve(self) -> ec.EllipticCurve:
        return ec.SECP256R1()

    @property
    def key_size(self) -> int:
        return 256

    def _session(self) -> Session:
        return Session(self._config, self._keystore_path, self._resolved_pin())

    def public_key(self) -> ec.EllipticCurvePublicKey:
        if self._public_key is None:
            with self._session() as session:
                handle = session.find_public_key(self._label, self._key_id)
                self._public_key = session.public_key(handle)
        return self._public_key

    def sign(self, data: bytes, signature_algorithm) -> bytes:  # type: ignore[override]
        algorithm = signature_algorithm
        if isinstance(algorithm, ec.ECDSA):
            algorithm = algorithm.algorithm
        if isinstance(algorithm, asym_utils.Prehashed):
            digest = data
        else:
            if not isinstance(algorithm, hashes.SHA256):
                raise ValueError('only SHA-256 is supported for PKCS#11 backed keys')
            hasher = hashes.Hash(hashes.SHA256())
            hasher.update(data)
            digest = hasher.finalize()

        with self._session() as session:
            handle = session.find_private_key(self._label, self._key_id)
            raw = session.sign_digest(handle, digest)

        half = len(raw) // 2
        r = int.from_bytes(raw[:half], 'big')
        s = int.from_bytes(raw[half:], 'big')
        return asym_utils.encode_dss_signature(r, s)

    def private_numbers(self):  # type: ignore[override]
        raise NotImplementedError('PKCS#11 backed keys cannot be exported')

    def private_bytes(self, encoding, fmt, encryption_algorithm):  # type: ignore[override]
        raise NotImplementedError('PKCS#11 backed keys cannot be exported')

    def exchange(self, algorithm, peer_public_key):  # type: ignore[override]
        raise NotImplementedError('ECDH is not supported for PKCS#11 backed keys')

    def __copy__(self) -> 'Pkcs11PrivateKey':
        # The key lives on the token; copies made by cryptography refer to the same object.
        return self


def generate_key(config: Pkcs11Config, keystore_path: pathlib.Path | None, pin: str,
                 label: str, pin_file: str | pathlib.Path | None = None
                 ) -> Pkcs11PrivateKey:
    """Generate a new P-256 key on the token and return a handle object for it."""
    key_id = os.urandom(8)
    with Session(config, keystore_path, pin) as session:
        public_handle, _ = session.generate_ec_keypair(label, key_id)
        public_key = session.public_key(public_handle)
    return Pkcs11PrivateKey(config, label, key_id, pin=pin, pin_file=pin_file,
                            keystore_path=keystore_path, public_key=public_key)


def hardware_random(num_bytes: int, keystore_path: pathlib.Path | None = None) -> bytes:
    """
    Fetch random bytes from the configured PKCS#11 token via C_GenerateRandom.

    Uses the keystore's recorded module/token when it has one, otherwise the
    environment or auto-detected module with the default token label. Raises
    :class:`sros2.errors.Pkcs11Error` if no module or token is available.
    """
    config = Pkcs11Config.load(keystore_path) if keystore_path is not None else None
    if config is None or os.environ.get(MODULE_ENV):
        # Resolve without the keystore so no module defaults touch its directory
        config = Pkcs11Config.resolve(None)
        keystore_path = None
    with Session(config, keystore_path, None, login=False, any_token=True) as session:
        return session.random(num_bytes)


@contextlib.contextmanager
def suppress_stderr():
    """
    Hide diagnostics printed by PKCS#11 modules while probing for optional hardware.

    Native modules write to file descriptors 1 and 2 directly (PyKCS11 reports
    dlopen failures on stdout), so the descriptors themselves are redirected
    rather than ``sys.stderr``, which a test runner may have replaced.
    """
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.flush()
        except Exception:
            pass
    saved = {}
    try:
        for fd in (1, 2):
            saved[fd] = os.dup(fd)
    except OSError:
        for fd, copy in saved.items():
            os.close(copy)
        yield
        return
    devnull = os.open(os.devnull, os.O_WRONLY)
    try:
        for fd in saved:
            os.dup2(devnull, fd)
        yield
    finally:
        for stream in (sys.stdout, sys.stderr):
            try:
                stream.flush()
            except Exception:
                pass
        _flush_c_stdio()
        for fd, copy in saved.items():
            os.dup2(copy, fd)
            os.close(copy)
        os.close(devnull)


def _flush_c_stdio() -> None:
    # Native modules print through C stdio, which may hold the text in a buffer
    # until exit; flush it while the descriptor still points at /dev/null.
    try:
        import ctypes
        ctypes.CDLL(None).fflush(None)
    except Exception:
        pass
