# Copyright 2018-2019 Open Source Robotics Foundation, Inc.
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

from importlib import resources
import pathlib

from lxml import etree

import sros2.errors

POLICY_VERSION = '0.2.0'


def _get_path(template: str, name: str):
    return resources.files(template).joinpath(name)


def get_policy_default(name: str) -> pathlib.Path:
    return _get_path('sros2.policy.defaults', name)


def get_policy_schema(name: str) -> pathlib.Path:
    return _get_path('sros2.policy.schemas', name)


def get_policy_template(name: str) -> pathlib.Path:
    return _get_path('sros2.policy.templates', name)


def get_transport_default(transport: str, name: str) -> pathlib.Path:
    module = 'sros2.policy.defaults.' + transport
    return _get_path(module, name)


def get_transport_schema(transport: str, name: str) -> pathlib.Path:
    module = 'sros2.policy.schemas.' + transport
    return _get_path(module, name)


def get_transport_template(transport: str, name: str) -> pathlib.Path:
    module = 'sros2.policy.templates.' + transport
    return _get_path(module, name)


def load_policy(policy_file_path: pathlib.Path) -> etree.ElementTree:
    if not policy_file_path.is_file():
        raise sros2.errors.PolicyNotFoundError(policy_file_path)
    try:
        policy = etree.parse(str(policy_file_path))
        policy.xinclude()
        policy_xsd_path = get_policy_schema('policy.xsd')
        policy_xsd = etree.XMLSchema(etree.parse(str(policy_xsd_path)))
        policy_xsd.assertValid(policy)
    except (etree.XMLSyntaxError, etree.XIncludeError, etree.DocumentInvalid) as e:
        raise sros2.errors.InvalidPolicyError(policy_file_path, e) from e
    return policy


def dump_policy(policy, stream) -> None:
    policy_xsl_path = get_policy_template('policy.xsl')
    policy_xsl = etree.XSLT(etree.parse(str(policy_xsl_path)))
    policy = policy_xsl(policy)
    try:
        policy_xsd_path = get_policy_schema('policy.xsd')
        policy_xsd = etree.XMLSchema(etree.parse(str(policy_xsd_path)))
        policy_xsd.assertValid(policy)
    except etree.DocumentInvalid as e:
        raise RuntimeError(str(e)) from e
    stream.write(etree.tostring(policy, pretty_print=True).decode())
