# Copyright 2016-2017 Open Source Robotics Foundation, Inc.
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


class CreateKeystoreVerb(VerbExtension):
    """Create keystore."""

    def add_arguments(self, parser, cli_name) -> None:
        arg = parser.add_argument('ROOT', type=pathlib.Path, help='root path of keystore')
        arg.completer = DirectoriesCompleter()
        add_pkcs11_arguments(parser)
        group = parser.add_argument_group(
            'external CA options',
            'Create a keystore for a device whose enclaves are certified by a CA on another '
            'machine (see the enrollment verb: --prepare / --sign / --import).')
        group.add_argument(
            '--external-ca', action='store_true',
            help='do not create CA keys or a self-signed CA certificate; install the trusted '
                 'CA certificates from --trust-bundle instead. With --pkcs11 the token is '
                 'prepared for enclave key generation.')
        bundle_arg = group.add_argument(
            '--trust-bundle', type=pathlib.Path, default=None, metavar='PEM',
            help='PEM file with the CA certificate(s) enrollment responses must chain to: one '
                 'certificate for both CA roles, or the identity CA followed by the '
                 'permissions CA. Obtain it through an authenticated channel. Implies '
                 '--external-ca.')
        bundle_arg.completer = FilesCompleter(allowednames=('pem', 'crt'), directories=False)
        group = parser.add_argument_group(
            'intermediate CA options',
            'Create a CA keystore whose own certificate is issued by another CA (an SROS2 '
            'root keystore via enrollment --sign --ca, or any external PKI). The keystore '
            'is completed with enrollment --import --ca-cert.')
        group.add_argument(
            '--intermediate-ca', action='store_true',
            help='create the CA key but no self-signed certificate; write a CA certificate '
                 'request to --csr-out instead')
        csr_arg = group.add_argument(
            '--csr-out', type=pathlib.Path, default=None, metavar='CSR',
            help='where to write the CA certificate request (PEM). Implies --intermediate-ca.')
        csr_arg.completer = FilesCompleter(allowednames=('csr', 'pem'), directories=False)
        parser.add_argument(
            '--ca-common-name', type=str, default='sros2CA', metavar='NAME',
            help='common name of the CA certificate or request (default: sros2CA)')

    def main(self, *, args) -> int:
        try:
            sros2.keystore.create_keystore(
                args.ROOT, external_ca=args.external_ca or args.trust_bundle is not None,
                trust_bundle=args.trust_bundle,
                intermediate_ca=args.intermediate_ca or args.csr_out is not None,
                csr_out=args.csr_out, ca_common_name=args.ca_common_name,
                **pkcs11_kwargs(args))
        except sros2.errors.SROS2Error as e:
            print(f'Unable to create keystore: {e}', file=sys.stderr)
            return 1
        return 0
