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

"""Command line options shared by the verbs that can generate keys on a PKCS#11 token."""

from typing import Any

from argcomplete.completers import FilesCompleter

from sros2 import _pkcs11


def add_pkcs11_arguments(parser, *, title: str = 'PKCS#11 options',
                         description: str | None = None) -> None:
    if description is None:
        description = (
            'Generate private keys on a PKCS#11 token (TPM 2.0 via tpm2-pkcs11, SoftHSM2, '
            'smart card, HSM, ...) instead of writing them to key.pem files. The keys never '
            'leave the device; key.p11 holds the PKCS#11 URI the middleware loads at runtime, '
            'referencing the PIN file with pin-source.')
    group = parser.add_argument_group(title, description)
    group.add_argument(
        '--pkcs11', action='store_true',
        help='use a PKCS#11 token for the private key(s)')
    pin_arg = group.add_argument(
        '--pin-file', type=str, default=None, metavar='FILE',
        help='file containing the user PIN of the token (the PIN itself is never passed '
             f'on the command line). Default: ${_pkcs11.PIN_FILE_ENV}, then the file '
             'recorded in the keystore, then <keystore>/private/pkcs11.pin, which is '
             'created with a random PIN (mode 0600) if it does not exist. Implies --pkcs11.')
    pin_arg.completer = FilesCompleter()
    group.add_argument(
        '--module', type=str, default=None, metavar='MODULE',
        help='PKCS#11 module to use: a path, a shared object file name '
             '(libsofthsm2.so) or a p11-kit module name (softhsm2, tpm2_pkcs11, '
             f'opensc-pkcs11; see `p11-kit list-modules`). Default: ${_pkcs11.MODULE_ENV}, '
             'then the module recorded in the keystore, then auto-detection. '
             'Implies --pkcs11.')
    group.add_argument(
        '--module-env', action='append', default=None, metavar='VAR[=VALUE]',
        help='module configuration variable to record for the runtime (repeatable), e.g. '
             'the variable that names the configuration file of a vendor module. Without '
             '=VALUE the variable must be exported and its current value is taken. '
             'Variables of well known modules (TPM2_PKCS11_STORE, TPM2_PKCS11_TCTI, '
             'SOFTHSM2_CONF, OPENSC_CONF, YUBIHSM_PKCS11_CONF, ChrystokiConfigurationPath, '
             'CS_PKCS11_R2_CFG, KMS_PKCS11_CONFIG, ...) are recorded automatically when '
             f'exported; ${_pkcs11.MODULE_ENV_ENV} may list further names. Implies --pkcs11.')
    group.add_argument(
        '--token-label', type=str, default=None, metavar='LABEL',
        help='label of the token to use, created with C_InitToken if it does not exist '
             '(default: the keystore directory name, so each keystore gets its own '
             'token; recorded in pkcs11.json). Implies --pkcs11.')


def pkcs11_kwargs(args) -> dict[str, Any]:
    """Translate parsed PKCS#11 options into keyword arguments for the keystore API."""
    module_env: dict[str, str | None] = {}
    for entry in args.module_env or []:
        name, sep, value = entry.partition('=')
        module_env[name.strip()] = value if sep else None
    return {
        'pkcs11': bool(args.pkcs11 or args.module is not None or args.token_label is not None
                       or args.pin_file is not None or module_env),
        'pin_file': args.pin_file,
        'module': args.module,
        'token_label': args.token_label,
        'module_env': module_env,
    }
