#!/usr/bin/env python
"""A client closing while rosbridge waits to write to it must not block others.

rosbridge waits in OutgoingValve.relay() while a client's write buffer is
full. autobahn unregisters the producer before it drops the connection, so
Twisted never calls stopProducing() on it: unless rosbridge itself opens the
valve on close, that wait never ends. A latched message is delivered while the
subscriber manager's lock is held, so the stuck thread blocks every later
subscription of every client.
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
RECEIVE_TIMEOUT = 10.0  # seconds


def subscribe(ws, topic, sid):
    ws.send_json({'op': 'subscribe', 'id': sid, 'topic': topic, 'type': 'std_msgs/String'})


class TestCloseWhilePaused(unittest.TestCase):
    def test_close_while_paused(self):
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
        stalled.close()
        time.sleep(SETTLE_TIME)
        stalled.sock.close()
        time.sleep(SETTLE_TIME)

        other = RawWebSocket(port)
        other.sock.settimeout(RECEIVE_TIMEOUT)
        subscribe(other, SMALL_TOPIC, 'small')
        try:
            opcode, payload = other.recv_frame()
        except socket.timeout:
            self.fail('no message within %.0f s: rosbridge is blocked by the closed client'
                      % RECEIVE_TIMEOUT)
        self.assertEqual(OP_TEXT, opcode)
        msg = json.loads(payload)
        self.assertEqual('publish', msg['op'])
        self.assertEqual(SMALL_TOPIC, msg['topic'])
        self.assertEqual(SMALL_STRING, msg['msg']['data'])


PKG = 'rosbridge_server'
NAME = 'test_close_while_paused'

if __name__ == '__main__':
    rospy.init_node(NAME)

    while not rospy.is_shutdown() and not rospy.has_param('/rosbridge_websocket/actual_port'):
        rospy.sleep(1.0)

    rostest.rosrun(PKG, NAME, TestCloseWhilePaused)
