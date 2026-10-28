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


import pathlib
import sys

from argcomplete.completers import DirectoriesCompleter
from argcomplete.completers import FilesCompleter

import sros2.errors
import sros2.keystore
from sros2.verb import VerbExtension
from sros2.verb._pkcs11_options import add_pkcs11_arguments, pkcs11_kwargs


class EnrollmentVerb(VerbExtension):
    """Enroll enclaves (and intermediate CAs) with a CA on another machine."""

    def add_arguments(self, parser, cli_name) -> None:
        arg = parser.add_argument(
            'ROOT', type=pathlib.Path,
            help='root path of the keystore: the device keystore (created with --trust-bundle) '
                 'for --prepare and --import, the CA keystore for --sign, or the keystore '
                 'created with --intermediate-ca for --import --ca-cert')
        arg.completer = DirectoriesCompleter()

        mode = parser.add_mutually_exclusive_group(required=True)
        mode.add_argument(
            '--prepare', metavar='NAME',
            help='on the device: export the enrollment request of enclave NAME (created '
                 'beforehand with create_enclave) to --request-out')
        arg = mode.add_argument(
            '--sign', type=pathlib.Path, metavar='FILE',
            help='on the CA machine: sign a request bundle written by --prepare, or with --ca '
                 'the CA certificate request written by create_keystore --intermediate-ca, '
                 'into --response-out')
        arg.completer = FilesCompleter(allowednames=('zip', 'csr', 'pem'), directories=False)
        mode.add_argument(
            '--import', dest='import_', nargs='?', const='', metavar='NAME',
            help='on the device: verify the --response for enclave NAME and activate it; '
                 'without NAME and with --ca-cert, install the CA certificate issued for this '
                 'intermediate CA keystore')

        prepare = parser.add_argument_group('--prepare options')
        arg = prepare.add_argument(
            '--request-out', type=pathlib.Path, metavar='ZIP',
            help='where to write the request bundle (CSR, governance.xml and manifest) to '
                 'transfer to the CA machine')
        arg.completer = FilesCompleter(allowednames=('zip',), directories=False)

        sign = parser.add_argument_group('--sign options')
        arg = sign.add_argument(
            '--response-out', type=pathlib.Path, metavar='FILE',
            help='where to write the response: the bundle (certificate, CA certificates, '
                 'signed permissions and governance, manifest) for the device, or with --ca '
                 'the PEM file with the new CA certificate and its chain')
        arg.completer = FilesCompleter(allowednames=('zip', 'pem'), directories=False)
        sign.add_argument(
            '--ca', action='store_true',
            help='FILE is a CA certificate request: issue an intermediate CA certificate '
                 '(CA:TRUE, pathlen:0) signed by this identity CA instead of an enclave '
                 'certificate')
        arg = sign.add_argument(
            '--policy', type=pathlib.Path, default=None, metavar='XML',
            help='SROS2 policy file to derive the permissions from, overriding the policies '
                 'kept in ROOT/policies/*.policy.xml (default: the policy there that defines '
                 'the enclave, else allow everything as create_enclave does)')
        arg.completer = FilesCompleter(allowednames=('xml',), directories=False)
        sign.add_argument(
            '--allow', nargs='+', default=None, metavar='NAME',
            help='enclave names this CA may enroll; a request for any other identity is '
                 'rejected (default: no restriction)')
        add_pkcs11_arguments(
            parser,
            title='PKCS#11 options (--sign only)',
            description='Sign with the CA keys on a PKCS#11 token. A CA keystore created with '
                        '--pkcs11 is found through its pkcs11.json without these; --pkcs11 '
                        'insists on token signing (a software CA is refused) and --pin-file, '
                        "--module and --module-env tell this machine where the token's PIN "
                        'and module are. Nothing is generated when signing; --prepare and '
                        '--import never touch a token and refuse these options.')

        imp = parser.add_argument_group('--import options')
        arg = imp.add_argument(
            '--response', type=pathlib.Path, metavar='ZIP',
            help='response bundle written by --sign on the CA machine for enclave NAME')
        arg.completer = FilesCompleter(allowednames=('zip',), directories=False)
        arg = imp.add_argument(
            '--ca-cert', type=pathlib.Path, metavar='PEM',
            help='the CA certificate issued for this keystore, optionally followed by its '
                 'issuer chain (as written by --sign --ca)')
        arg.completer = FilesCompleter(allowednames=('pem', 'crt'), directories=False)
        arg = imp.add_argument(
            '--chain', type=pathlib.Path, nargs='*', default=[], metavar='PEM',
            help='further issuer certificates up to the self-signed root, if not already '
                 'included in --ca-cert')
        arg.completer = FilesCompleter(allowednames=('pem', 'crt'), directories=False)

    def main(self, *, args) -> int:
        try:
            pkcs11 = pkcs11_kwargs(args)
            _require(pkcs11.pop('token_label') is None,
                     "--token-label does not apply to enrollment: the CA key's URI names its "
                     'token and nothing is created here')
            if args.prepare is not None:
                _require(args.request_out is not None, '--prepare needs --request-out')
                _forbid(args, 'prepare', 'response_out', 'ca', 'policy', 'allow', 'response',
                        'ca_cert', 'chain')
                _require(not pkcs11['pkcs11'],
                         'PKCS#11 options apply to --sign only; --prepare packages the enclave '
                         'made by create_enclave [--pkcs11] and creates nothing')
                sros2.keystore.prepare_enrollment(args.ROOT, args.prepare, args.request_out)
            elif args.sign is not None:
                _require(args.response_out is not None, '--sign needs --response-out')
                _forbid(args, 'sign', 'request_out', 'response', 'ca_cert', 'chain')
                if args.ca:
                    _forbid(args, 'sign --ca', 'policy', 'allow')
                    sros2.keystore.issue_ca_certificate(
                        args.ROOT, args.sign, args.response_out, **pkcs11)
                else:
                    sros2.keystore.sign_enrollment(
                        args.ROOT, args.sign, args.response_out,
                        policy_file=args.policy, allowed_identities=args.allow, **pkcs11)
            else:
                _forbid(args, 'import', 'request_out', 'response_out', 'ca', 'policy', 'allow')
                _require(not pkcs11['pkcs11'],
                         'PKCS#11 options apply to --sign only; --import verifies and installs '
                         'files and touches no token')
                if args.ca_cert is not None:
                    _require(args.import_ == '',
                             "--import --ca-cert installs this keystore's own CA certificate "
                             'and takes no enclave NAME')
                    _require(args.response is None, '--ca-cert and --response are exclusive')
                    sros2.keystore.import_ca_certificate(args.ROOT, args.ca_cert, args.chain)
                else:
                    _require(args.import_ != '',
                             '--import needs an enclave NAME and --response, or --ca-cert')
                    _require(args.response is not None, '--import NAME needs --response')
                    _forbid(args, 'import NAME', 'chain')
                    sros2.keystore.import_enrollment(args.ROOT, args.import_, args.response)
        except sros2.errors.SROS2Error as e:
            print(f'Unable to complete enrollment step: {e}', file=sys.stderr)
            return 1
        return 0


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise sros2.errors.SROS2Error(message)


def _forbid(args, mode: str, *names: str) -> None:
    """Reject options that belong to another mode so a typo cannot be silently ignored."""
    for name in names:
        value = getattr(args, name)
        if value not in (None, False, []):
            option = '--' + name.replace('_', '-')
            raise sros2.errors.SROS2Error(f'{option} does not apply to --{mode}')
