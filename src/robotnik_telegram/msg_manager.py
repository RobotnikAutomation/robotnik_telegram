#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""msg_manager.py script, which runs the ROS component for sending messages and files via Telegram"""

import os
import time
from typing import List, Dict
import re
import requests

from rcomponent.rcomponent import RComponent, State     # pylint: disable=import-error, no-name-in-module
import rospy
from std_msgs.msg import UInt32
from .outbox import Outbox
from robotnik_alarms_msgs.srv import SendAlarms, SendAlarmsResponse, SendAlarmsRequest


class MSGManager(RComponent):
    """MSGManager Class"""

    def __init__(self):

        self.default_recipients = '1234567891'
        self.default_token = '1234567891:AAHqLv9VZTA-8dYdGcxLPYVPWTs_eJeOyS4'
        self.send_telegram_msg_service = None
        self.outbox = None
        self.last_cleanup = 0

        RComponent.__init__(self)

        self.logger = self.initialize_logger()

    def ros_read_params(self) -> None:
        """Reads the parameters received and sets the corresponding attributes"""

        RComponent.ros_read_params(self)

        #Parametros que hacen falta para mandar mensaje de telegram
        self.default_recipients= rospy.get_param('telegram/default_recipients', self.default_recipients)
        self.default_token = rospy.get_param('telegram/token', self.default_token)
        self.outbox_path = rospy.get_param('telegram/outbox_path', '~/.ros/robotnik_telegram/outbox.sqlite3')
        self.queue_max_len = rospy.get_param('telegram/queue_max_len', 1000)
        self.batch_size = rospy.get_param('telegram/batch_size', 10)
        self.batch_interval = rospy.get_param('telegram/batch_interval', 60.0)
        self.time_between_messages = rospy.get_param('telegram/time_between_messages', 5.0)
        self.retry_interval = rospy.get_param('telegram/retry_interval', 60.0)
        self.timeout = rospy.get_param('telegram/timeout', 10.0)

    def ros_setup(self) -> int:
        """Creates and inits ROS components"""

        RComponent.ros_setup(self)

        if (not isinstance(self.queue_max_len, int) or self.queue_max_len < 1 or
                not isinstance(self.batch_size, int) or self.batch_size < 1 or
                any(not isinstance(v, (int, float)) or v < 0 for v in
                    (self.batch_interval, self.time_between_messages, self.retry_interval)) or
                not isinstance(self.timeout, (int, float)) or self.timeout <= 0):
            raise ValueError('Invalid Telegram outbox configuration')
        self.outbox = Outbox(self.outbox_path, self.queue_max_len, self.batch_size,
                             self.batch_interval, self.time_between_messages, self.retry_interval)
        self.queue_size_pub = rospy.Publisher('~queue_size', UInt32, queue_size=10)
        # Service
        self.send_telegram_msg_service = rospy.Service(name='robotnik_telegram/send_telegram',
                                                       service_class=SendAlarms,
                                                       handler=self.send_telegram_msg)

        return 0

    def init_state(self) -> None:
        """Actions performed in init state"""

        # Availability and credentials are checked on each attempt; startup
        # must not depend on network connectivity.
        return RComponent.init_state(self)

    def ready_state(self) -> None:
        """Actions performed in ready state"""

        now = time.time()
        if now - self.last_cleanup >= 3600:
            self.outbox.cleanup(now)
            self.last_cleanup = now
        operation = self.outbox.next(now)
        if operation:
            try:
                success, error, retry_after = self.send_operation(operation)
            except Exception as exc:
                success, error, retry_after = False, type(exc).__name__, 0
            self.outbox.record(operation[0], success, error, retry_after)
            if not success:
                rospy.logwarn('Telegram operation %s failed; retry scheduled: %s', operation[0], error)
        return RComponent.ready_state(self)

    def emergency_state(self) -> None:
        """Actions performed in emergency state"""
        dummy = 0

    def shutdown(self) -> int:
        """Shutdowns device

        Return:
            0 : if it's performed successfully
            -1: if there's any problem or the component is running
        """

        result = RComponent.shutdown(self)
        if result == 0 and self.outbox:
            self.outbox.close()
            self.outbox = None
        return result

    def all_state(self):
        if self.outbox:
            self.queue_size_pub.publish(UInt32(data=self.outbox.count()))
        return RComponent.all_state(self)

    def switch_to_state(self, new_state: State) -> None:
        """Performs the change of state"""

        return RComponent.switch_to_state(self, new_state)


    def check_recipients(self, recipients: List[str]) -> bool:
        """Checks whether the recipients received are valid or not"""

        valid = True
        regex = r'^-?[0-9]+$'

        for recipient in recipients:

            if not re.search(regex, recipient):
                rospy.logerr(f"{recipient} is an invalid recipient")
                valid = False

        return valid

    def send_telegram_msg(self, req: SendAlarmsRequest) -> SendAlarmsResponse:
        """Persist the request and file contents before acknowledging it."""
        response = SendAlarmsResponse()
        response.ret.success = False
        response.ret.code = -1
        if self._state != State.READY_STATE:
            response.ret.message = 'Node is not ready'
            return response
        telegram = self.build_telegram(req)
        if telegram and isinstance(telegram.get('To'), str):
            telegram['To'] = [telegram['To']]
        if not telegram or not telegram['To'] or not self.check_recipients(telegram['To']):
            response.ret.message = 'Invalid or empty recipients'
            return response
        if not req.status.message:
            response.ret.message = 'Telegram message is empty'
            return response
        try:
            files = []
            for path in req.files_to_upload:
                with open(path, 'rb') as stream:
                    content = stream.read()
                extension = os.path.splitext(path)[1].lower()
                if extension in ('.png', '.jpg', '.jpeg'):
                    limit = 9_900_000
                elif extension in ('.mkv', '.mp4', '.avi'):
                    limit = 49_900_000
                else:
                    limit = None
                if limit is not None and len(content) > limit:
                    response.ret.message = 'Telegram attachment exceeds upload size limit: %s' % os.path.basename(path)
                    return response
                files.append((os.path.basename(path), content))
            job = self.outbox.enqueue(telegram['To'], req.status.message, files)
            if job is None:
                response.ret.code = -3
                response.ret.message = 'Telegram queue is full'
                return response
        except Exception as exc:
            response.ret.message = 'Cannot persist Telegram request: %s' % exc
            return response
        response.ret.success = True
        response.ret.code = 0
        response.ret.message = 'Telegram request saved for delivery'
        return response

    def send_operation(self, operation):
        """Send one operation; never expose the bot token in error logs."""
        _, recipient, kind, name, content = operation
        base = 'https://api.telegram.org/bot' + self.default_token + '/'
        try:
            if kind == 'text':
                response = requests.post(base + 'sendMessage', data={'chat_id': recipient, 'text': content.decode('utf-8')}, timeout=self.timeout)
            else:
                extension = os.path.splitext(name)[1].lower()
                method, field = ('sendVideo', 'video') if extension in ('.mkv', '.mp4', '.avi') else (('sendPhoto', 'photo') if extension in ('.png', '.jpg', '.jpeg') else ('sendDocument', 'document'))
                response = requests.post(base + method, data={'chat_id': recipient}, files={field: (name, content)}, timeout=self.timeout)
            result = response.json()
            if response.ok and result.get('ok'):
                return True, '', 0
            retry_after = result.get('parameters', {}).get('retry_after', 0)
            if not isinstance(retry_after, (int, float)) or retry_after < 0:
                retry_after = 0
            return False, 'Telegram API error %s' % result.get('error_code', response.status_code), retry_after
        except (requests.RequestException, ValueError) as exc:
            return False, type(exc).__name__, 0

    def build_telegram(self, telegram_data: SendAlarmsRequest) -> Dict[str, List[str]]:
        """Extracts the recipients"""

        telegram = {"To": " "}

        if len(telegram_data.recipients) == 0:
            telegram['To'] = self.default_recipients

        else:
            if self.check_recipients(telegram_data.recipients):
                telegram['To'] = telegram_data.recipients
            else:
                telegram = {}

        return telegram
