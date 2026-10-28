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
import os
import pathlib

from lxml import etree

from rclpy.utilities import get_rmw_implementation_identifier

from sros2 import _utilities
from sros2.api import _policy
import sros2.errors
from sros2.policy import get_transport_schema, get_transport_template

from . import _keystore


_RMW_WITH_ROS_GRAPH_INFO_TOPIC = (
    'rmw_connextdds',
    'rmw_cyclonedds_cpp',
    'rmw_fastrtps_cpp',
)


def create_permission(
        keystore_path: pathlib.Path,
        identity: str,
        policy_file_path: pathlib.Path) -> None:
    policy_element = _policy.get_policy(identity, policy_file_path)
    create_permissions_from_policy_element(keystore_path, identity, policy_element)


def create_permissions_from_policy_element(
        keystore_path: pathlib.Path,
        identity: str,
        policy_element: etree.Element) -> None:
    relative_path = os.path.normpath(identity.lstrip('/'))
    key_dir = _keystore.get_keystore_enclaves_dir(keystore_path).joinpath(relative_path)
    permissions_path = key_dir.joinpath('permissions.xml')
    create_permission_file(permissions_path, _utilities.domain_id(), policy_element)

    signed_permissions_path = key_dir.joinpath('permissions.p7s')
    keystore_permissions_ca_cert_path = _keystore.get_keystore_public_dir(
        keystore_path).joinpath('permissions_ca.cert.pem')
    keystore_permissions_ca_key_path = _keystore.get_keystore_private_dir(
        keystore_path).joinpath('permissions_ca.key.pem')
    _utilities.create_smime_signed_file(
        keystore_permissions_ca_cert_path,
        keystore_permissions_ca_key_path,
        permissions_path,
        signed_permissions_path
    )


def create_permission_file(
        path: pathlib.Path,
        domain_id: str,
        policy_element: etree.Element,
        *,
        not_valid_before: datetime.datetime | None = None,
        not_valid_after: datetime.datetime | None = None) -> None:
    """
    Create a permissions.xml file for an enclave.

    The validity period is taken from the enclave's ``cert.pem`` unless both
    ``not_valid_before`` and ``not_valid_after`` are given, which allows the
    file to be produced before a certificate has been issued by an external CA.
    """
    permissions_xsl_path = get_transport_template('dds', 'permissions.xsl')
    permissions_xsl = etree.XSLT(etree.parse(str(permissions_xsl_path)))
    permissions_xsd_path = get_transport_schema('dds', 'permissions.xsd')
    permissions_xsd = etree.XMLSchema(etree.parse(str(permissions_xsd_path)))

    kwargs = {}

    if not_valid_before is not None and not_valid_after is not None:
        kwargs['not_valid_before'] = etree.XSLT.strparam(not_valid_before.isoformat())
        kwargs['not_valid_after'] = etree.XSLT.strparam(not_valid_after.isoformat())
    else:
        cert_path = path.parent.joinpath('cert.pem')
        cert_content = _utilities.load_cert(cert_path)
        # TODO use `not_valid_before_utc` unconditionally once cryptography 42 is available
        # on all target platforms
        if hasattr(cert_content, 'not_valid_before_utc'):
            kwargs['not_valid_before'] = etree.XSLT.strparam(
                cert_content.not_valid_before_utc.isoformat()
            )
        else:
            kwargs['not_valid_before'] = etree.XSLT.strparam(
                cert_content.not_valid_before.replace(tzinfo=datetime.timezone.utc).isoformat()
            )
        # TODO use `not_valid_after_utc` unconditionally once cryptography 42 is available
        # on all target platforms
        if hasattr(cert_content, 'not_valid_after_utc'):
            kwargs['not_valid_after'] = etree.XSLT.strparam(
                cert_content.not_valid_after_utc.isoformat()
            )
        else:
            kwargs['not_valid_after'] = etree.XSLT.strparam(
                cert_content.not_valid_after.replace(tzinfo=datetime.timezone.utc).isoformat()
            )

    if get_rmw_implementation_identifier() in _RMW_WITH_ROS_GRAPH_INFO_TOPIC:
        kwargs['allow_ros_discovery_topic'] = etree.XSLT.strparam('1')
    permissions_xml = permissions_xsl(policy_element, **kwargs)

    domain_id_elements = permissions_xml.findall('permissions/grant/*/domains/id')
    for domain_id_element in domain_id_elements:
        domain_id_element.text = domain_id

    try:
        permissions_xsd.assertValid(permissions_xml)
    except etree.DocumentInvalid as e:
        raise sros2.errors.InvalidPermissionsXMLError(e) from e

    path.write_bytes(etree.tostring(permissions_xml, pretty_print=True))
