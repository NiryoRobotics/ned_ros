#!/usr/bin/env python

# Libs
import rospy
from niryo_robot_utils import sentry_init

from niryo_robot_system_api_client import system_api_client

# msg
from niryo_robot_msgs.msg import SoftwareVersion, CommandStatus
from niryo_robot_system_api_client.msg import Setting as SettingMsg
from niryo_robot_database.msg import Setting as DbSettingMsg
# srv
from niryo_robot_system_api_client.srv import (SetSettings,
                                               SetSettingsRequest,
                                               SetSettingsResponse,
                                               GetSettings,
                                               GetSettingsRequest,
                                               GetSettingsResponse)

RETRY_PERIOD = 1.0  # s
NO_CONNECTION = -1  # status code of system_api_client when the API does not answer
NOT_FOUND = 404
CONFLICT = 409


def _get_setting_callback(req: GetSettingsRequest) -> GetSettingsResponse:
    resp = system_api_client.get_setting(req.name)
    if not resp.success:
        return GetSettingsResponse(status=CommandStatus.SYSTEM_API_CLIENT_REQUEST_FAILED, value=resp.detail)
    return GetSettingsResponse(status=CommandStatus.SUCCESS, type=resp.data['type'], value=resp.data[req.name])


def _set_setting_callback(req: SetSettingsRequest) -> SetSettingsResponse:
    resp = system_api_client.set_setting(req.name, req.value)
    status = CommandStatus.SUCCESS if resp.success else CommandStatus.SYSTEM_API_CLIENT_REQUEST_FAILED
    return SetSettingsResponse(status=status, message=resp.detail)


def _request_until(request, retry_if):
    """
    Sends the request again every RETRY_PERIOD seconds while retry_if(response) is true
    :return: the last response, or None if ROS shuts down first
    """
    while not rospy.is_shutdown():
        resp = request()
        if not retry_if(resp):
            return resp
        rospy.logwarn(f"System API Node - Request failed ({resp.status_code}: {resp.detail}), sent again")
        rospy.sleep(RETRY_PERIOD)
    return None


def _declare_aliases():
    # aliases for retro compatibility
    rospy.Service('/niryo_robot_database/settings/get', GetSettings, _get_setting_callback)
    rospy.Service('/niryo_robot_database/settings/set', SetSettings, _set_setting_callback)

    pub = rospy.Publisher('/niryo_robot_database/setting_update', DbSettingMsg, queue_size=5)
    rospy.Subscriber('~setting_update', SettingMsg, lambda x: pub.publish(x), queue_size=5)


class SystemApiNode:

    def __init__(self):
        rospy.logdebug("System API Node - Entering in Init")

        self.__sw_version_subscriber = rospy.Subscriber('/niryo_robot_hardware_interface/software_version',
                                                        SoftwareVersion,
                                                        self.__sw_callback,
                                                        queue_size=1)

        # proxys for CPP nodes
        rospy.Service('~settings/get', GetSettings, _get_setting_callback)
        rospy.Service('~settings/set', SetSettings, _set_setting_callback)

        _declare_aliases()

        # Set a bool to mentioned this node is initialized
        rospy.set_param('~initialized', True)

        rospy.logdebug("System API Node - Node Started")

    def __sw_callback(self, msg):
        self.__sw_version_subscriber.unregister()

        motors_names = ['motor_1', 'motor_2', 'motor_3', 'motor_4', 'motor_5', 'motor_6', 'end_effector']
        for (motor_name, motor_version, model_number) in zip(motors_names,
                                                             msg.stepper_firmware_versions,
                                                             msg.model_numbers):
            for (name, version) in ((motor_name, motor_version), (motor_name + "_mn", str(model_number))):
                if _request_until(lambda: system_api_client.set_version(name, version),
                                  lambda resp: not resp.success) is None:
                    return

        # the API flashes the out-of-date boards found in the database and restarts ROS if needed
        resp = _request_until(system_api_client.firmware_update,
                              lambda resp: resp.status_code in (CONFLICT, NO_CONNECTION))
        if resp is None:
            return
        if resp.status_code == NOT_FOUND:
            rospy.logwarn("System API Node - The system API has no firmware update endpoint, "
                          "the boards are updated at the next boot")
        elif not resp.success:
            rospy.logerr(f"System API Node - Firmware update failed: {resp.detail}")
        else:
            rospy.loginfo(f"System API Node - Firmware update: {resp.detail}")


if __name__ == "__main__":
    sentry_init()

    rospy.init_node('niryo_robot_system_api_client', anonymous=False, log_level=rospy.INFO)
    try:
        node = SystemApiNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
