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

"""The verbs report usage errors on stderr with return code 1, without a traceback."""

import pathlib

import pytest

from ros2cli import cli

from sros2 import _utilities
import sros2.keystore


@pytest.fixture(scope='module')
def keystore_dir(tmp_path_factory) -> pathlib.Path:
    keystore_dir = tmp_path_factory.mktemp('keystore')
    sros2.keystore.create_keystore(keystore_dir)
    sros2.keystore.create_enclave(keystore_dir, '/talker_listener/talker')
    return keystore_dir


def _run(capsys, *argv):
    capsys.readouterr()
    rc = cli.main(argv=['security', *argv])
    out, err = capsys.readouterr()
    return rc, out, err


def test_create_permission_missing_policy(capsys, keystore_dir, tmp_path):
    rc, out, err = _run(
        capsys, 'create_permission', str(keystore_dir), '/talker_listener/talker',
        str(tmp_path / 'nope.xml'))
    assert rc == 1
    assert out == ''
    assert err.startswith('Unable to create permission: policy file ')
    assert 'nope.xml' in err and 'does not exist' in err


def test_create_permission_invalid_policy(capsys, keystore_dir, test_policy_dir):
    rc, _, err = _run(
        capsys, 'create_permission', str(keystore_dir), '/talker_listener/talker',
        str(test_policy_dir / 'invalid_policy_missing_topics_tag.xml'))
    assert rc == 1
    assert err.startswith('Unable to create permission: invalid policy file ')


def test_create_permission_malformed_policy(capsys, keystore_dir, tmp_path):
    policy = tmp_path / 'malformed.xml'
    policy.write_text('<policy version="0.2.0"><enclaves>')
    rc, _, err = _run(
        capsys, 'create_permission', str(keystore_dir), '/talker_listener/talker', str(policy))
    assert rc == 1
    assert err.startswith('Unable to create permission: invalid policy file ')


def test_create_permission_enclave_not_in_policy(capsys, keystore_dir, test_policy_dir):
    rc, _, err = _run(
        capsys, 'create_permission', str(keystore_dir), '/not/in/policy',
        str(test_policy_dir / 'sample.policy.xml'))
    assert rc == 1
    assert 'unable to find enclave "/not/in/policy" in the policy' in err


def test_create_permission_enclave_not_created(capsys, keystore_dir, test_policy_dir):
    # /talker_listener/listener is in the policy but has no enclave in the keystore
    rc, _, err = _run(
        capsys, 'create_permission', str(keystore_dir), '/talker_listener/listener',
        str(test_policy_dir / 'sample.policy.xml'))
    assert rc == 1
    assert "enclave '/talker_listener/listener' doesn't exist in keystore" in err
    assert 'create_enclave' in err


def test_generate_artifacts_missing_policy(capsys, keystore_dir, tmp_path):
    rc, out, err = _run(
        capsys, 'generate_artifacts', '-k', str(keystore_dir), '-p', str(tmp_path / 'nope.xml'))
    assert rc == 1
    assert err.startswith('Unable to generate artifacts: policy file ')


def test_generate_artifacts_no_keystore(capsys, monkeypatch):
    monkeypatch.delenv(_utilities._KEYSTORE_DIR_ENV, raising=False)
    rc, _, err = _run(capsys, 'generate_artifacts', '-e', '/a')
    assert rc == 1
    assert err.strip() == (
        "Unable to generate artifacts: 'ROS_SECURITY_KEYSTORE' is not set, "
        'give the keystore with -k or set it')


def test_create_enclave_invalid_name(capsys, keystore_dir):
    rc, out, err = _run(capsys, 'create_enclave', str(keystore_dir), 'relative/name')
    assert rc == 1
    assert out == ''
    assert err.strip() == (
        "Unable to create enclave: 'relative/name' is not a valid enclave name: "
        "the name must be absolute, it must lead with a '/'")
