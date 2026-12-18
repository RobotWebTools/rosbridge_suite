#!/usr/bin/env python
"""A client which stops reading must not block other clients for long.

rosbridge waits in OutgoingValve.relay() while a client's write buffer is
full. A latched message is delivered while the subscriber manager's lock is
held, so without a limit on that wait a connected client which never reads
blocks every later subscription of every client.
"""
import json
import socket
import time
import unittest

import rospy
import rostest
from std_msgs.msg import String

from raw_websocket import OP_TEXT, RawWebSocket

BIG_TOPIC = '/big_latched'
SMALL_TOPIC = '/small_latched'
# Far more than the kernel socket buffers of both ends can hold, so the
# server's write buffer stays full while the client does not read.
BIG_SIZE = 32 * 1024 * 1024
SMALL_STRING = 'hello'
SETTLE_TIME = 2.0  # seconds
# well above the send_timeout in test_stalled_client.test
RECEIVE_TIMEOUT = 10.0  # seconds


def subscribe(ws, topic, sid):
    ws.send_json({'op': 'subscribe', 'id': sid, 'topic': topic, 'type': 'std_msgs/String'})


def receive_publish(ws, topic):
    """Return the data of the next message on topic, skipping other topics."""
    while True:
        opcode, payload = ws.recv_frame()
        if opcode != OP_TEXT:
            continue
        msg = json.loads(payload)
        if msg.get('op') == 'publish' and msg.get('topic') == topic:
            return msg['msg']['data']


class TestStalledClient(unittest.TestCase):
    def test_stalled_client(self):
        port = rospy.get_param('/rosbridge_websocket/actual_port')
        big_pub = rospy.Publisher(BIG_TOPIC, String, queue_size=1, latch=True)
        small_pub = rospy.Publisher(SMALL_TOPIC, String, queue_size=1, latch=True)
        big_pub.publish(String('B' * BIG_SIZE))
        small_pub.publish(String(SMALL_STRING))

        # The first subscription fills the write buffer of a client which does
        # not read. The second one of the same client finds the topic's
        # subscriber established, so its latched message is delivered within
        # the subscriber manager's lock and has to wait for the full buffer.
        stalled = RawWebSocket(port, rcvbuf=4096)
        subscribe(stalled, BIG_TOPIC, 'first')
        time.sleep(SETTLE_TIME)
        subscribe(stalled, BIG_TOPIC, 'second')
        time.sleep(SETTLE_TIME)

        other = RawWebSocket(port)
        other.sock.settimeout(RECEIVE_TIMEOUT)
        subscribe(other, SMALL_TOPIC, 'small')
        try:
            data = receive_publish(other, SMALL_TOPIC)
        except socket.timeout:
            self.fail('no message within %.0f s: rosbridge is blocked by the stalled client'
                      % RECEIVE_TIMEOUT)
        self.assertEqual(SMALL_STRING, data)

        # Once it reads again, the stalled client gets new messages again.
        stalled.sock.settimeout(RECEIVE_TIMEOUT)
        self.assertEqual(BIG_SIZE, len(receive_publish(stalled, BIG_TOPIC)))
        subscribe(stalled, SMALL_TOPIC, 'small')
        try:
            data = receive_publish(stalled, SMALL_TOPIC)
        except socket.timeout:
            self.fail('the formerly stalled client gets no messages anymore')
        self.assertEqual(SMALL_STRING, data)


PKG = 'rosbridge_server'
NAME = 'test_stalled_client'

if __name__ == '__main__':
    rospy.init_node(NAME)

    while not rospy.is_shutdown() and not rospy.has_param('/rosbridge_websocket/actual_port'):
        rospy.sleep(1.0)

    rostest.rosrun(PKG, NAME, TestStalledClient)
