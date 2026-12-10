import RobotRaconteur as RR
import RobotRaconteurCompanion as RRC
from RobotRaconteur.RobotRaconteurPythonUtil import PackMessageElement
from RobotRaconteurCompanion.Util.AttributesUtil import AttributesUtil
from RobotRaconteurCompanion.Util.InfoFileLoader import InfoFileLoader

_TOP_LEVEL_TAGS = """
device:
  name: test_device
user_description: A test device
tags:
  - tag1
  - name: tag2
    uuid: 6e9e2c5e-4a8e-4f0b-9a3f-1c2d3e4f5a6b
"""

_EXTENDED_TAGS = """
device:
  name: test_device
user_description: A test device
extended:
  tags:
    - tag1
    - name: tag2
      uuid: 6e9e2c5e-4a8e-4f0b-9a3f-1c2d3e4f5a6b
"""


def _load_and_check(info_text):
    node = RR.RobotRaconteurNode()
    node.Init()
    try:
        RRC.RegisterStdRobDefServiceTypes(node)
        device_info, fd = InfoFileLoader(node).LoadInfoFileFromString(
            info_text, "com.robotraconteur.device.DeviceInfo", "device")
        with fd:
            pass

        # extended is varvalue{string}: the tags are one VarValue, so the structure can be packed (sent to a client
        # reading a device_info property)
        tags = device_info.extended["tags"]
        assert isinstance(tags, RR.VarValue)
        assert tags.datatype == "varvalue{list}"
        assert [t.data.name for t in tags.data] == ["tag1", "tag2"]
        PackMessageElement(device_info, "com.robotraconteur.device.DeviceInfo", node=node)

        attributes = AttributesUtil(node).GetDefaultServiceAttributesFromDeviceInfo(device_info)
        assert attributes["tags"].data == "tag1,tag2|6e9e2c5e-4a8e-4f0b-9a3f-1c2d3e4f5a6b"
    finally:
        node.Shutdown()


def test_device_info_top_level_tags():
    _load_and_check(_TOP_LEVEL_TAGS)


def test_device_info_extended_tags():
    _load_and_check(_EXTENDED_TAGS)


def test_attributes_util_plain_tags_list():
    """AttributesUtil still takes a plain list of tags in extended, as from before the VarValue"""
    node = RR.RobotRaconteurNode()
    node.Init()
    try:
        RRC.RegisterStdRobDefServiceTypes(node)
        identifier_type = node.GetStructureType("com.robotraconteur.identifier.Identifier")
        device_info = node.GetStructureType("com.robotraconteur.device.DeviceInfo")()
        tag = identifier_type()
        tag.name = "tag1"
        device_info.extended = {"tags": [RR.VarValue(tag, "com.robotraconteur.identifier.Identifier")]}
        attributes = AttributesUtil(node).GetDefaultServiceAttributesFromDeviceInfo(device_info)
        assert attributes["tags"].data == "tag1"
    finally:
        node.Shutdown()
