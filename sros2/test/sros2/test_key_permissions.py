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

import os
from pathlib import Path
import stat
import sys

from cryptography.hazmat.primitives.asymmetric import ec

import pytest

from ros2cli import cli

from sros2 import _utilities

pytestmark = pytest.mark.skipif(
    sys.platform == 'win32', reason='POSIX file modes are not used on Windows')


def _mode(path: Path) -> int:
    return stat.S_IMODE(path.stat().st_mode)


@pytest.fixture(params=[0o022, 0o002, 0o000])
def umask(request):
    old = os.umask(request.param)
    yield request.param
    os.umask(old)


def test_keystore_and_enclave_keys_are_private(tmp_path, umask):
    keystore = tmp_path / 'keystore'
    assert cli.main(argv=['security', 'create_keystore', str(keystore)]) == 0
    assert cli.main(argv=['security', 'create_enclave', str(keystore), '/test/node']) == 0

    assert _mode(keystore / 'private') == 0o700
    # identity_ca.key.pem and permissions_ca.key.pem are links to ca.key.pem
    for key in ('ca.key.pem', 'identity_ca.key.pem', 'permissions_ca.key.pem'):
        assert _mode(keystore / 'private' / key) == 0o600, key
    assert _mode(keystore / 'enclaves' / 'test' / 'node' / 'key.pem') == 0o600


def test_write_key_replaces_mode_of_existing_file(tmp_path):
    key_path = tmp_path / 'key.pem'
    key_path.write_bytes(b'old')
    key_path.chmod(0o644)

    _utilities.write_key(ec.generate_private_key(ec.SECP256R1()), key_path)

    assert _mode(key_path) == 0o600
    assert key_path.read_bytes().startswith(b'-----BEGIN PRIVATE KEY-----')
