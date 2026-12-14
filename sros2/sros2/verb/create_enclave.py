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

import sros2.keystore
from sros2.verb import VerbExtension
from sros2.verb._pkcs11_options import add_pkcs11_arguments, pkcs11_kwargs


class CreateEnclaveVerb(VerbExtension):
    """Create enclave."""

    def add_arguments(self, parser, cli_name) -> None:
        arg = parser.add_argument('ROOT', type=pathlib.Path, help='root path of keystore')
        arg.completer = DirectoriesCompleter()
        parser.add_argument('NAME', help='enclave name')
        add_pkcs11_arguments(parser)

    def main(self, *, args) -> int:
        try:
            sros2.keystore.create_enclave(args.ROOT, args.NAME, **pkcs11_kwargs(args))
        except sros2.errors.SROS2Error as e:
            print(f'Unable to create enclave: {e}', file=sys.stderr)
            return 1
        if sros2.keystore.keystore_kind(args.ROOT) == 'external_ca':
            print(f"enclave '{args.NAME}' is pending: this keystore has no CA. Run "
                  f'enrollment {args.ROOT} --prepare {args.NAME} --request-out REQUEST.zip, '
                  'enrollment --sign on the CA machine and enrollment --import here.')
        return 0
