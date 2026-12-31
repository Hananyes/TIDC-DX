#!/usr/bin/env python3
"""Web demo ECOFLEET: http://localhost:8080"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from interface_ide.msg import TransportTask
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class Dashboard(Node):

    def __init__(self):
        super().__init__('web_dashboard')
        share = get_package_share_directory('ecofleet')
        with open(os.path.join(share, 'config', 'stations.yaml')) as f:
            self.stations = yaml.safe_load(f)['stations']
        with open(os.path.join(share, 'web', 'index.html'), 'rb') as f:
            self.page = f.read()
        self.port = self.declare_parameter('port', 8080).value
        self.host = self.declare_parameter('host', '127.0.0.1').value

        self.status = None
        self.status_time = 0.0
        self.robot = None

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(TransportTask, '/fleet/task_request', 10)
        self.strategy_pub = self.create_publisher(
            String, '/fleet/set_strategy', 10)
        self.create_subscription(String, '/fleet/status', self.on_status, 10)
        self.create_timer(0.3, self.update_position)

    def on_status(self, msg):
        self.status = json.loads(msg.data)
        self.status_time = time.monotonic()

    def update_position(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            self.robot = None
            return
        now = self.get_clock().now().nanoseconds
        if (now - Time.from_msg(t.header.stamp).nanoseconds) / 1e9 > 2.0:
            self.robot = None
            return
        q = t.transform.rotation
        yaw = 2.0 * math.atan2(q.z, q.w)
        p = t.transform.translation
        self.robot = {'x': p.x, 'y': p.y, 'yaw': yaw}

    def data(self):
        alive = time.monotonic() - self.status_time < 3.0
        return {'stations': self.stations, 'robot': self.robot,
                'status': self.status if alive else None}

    def set_strategy(self, body):
        strategy = body['strategy']
        data = self.data()['status']
        if strategy not in ('ecofleet', 'baseline'):
            raise ValueError('mode tidak dikenal')
        if data is None:
            raise ValueError('fleet manager belum jalan')
        if data['task'] or data['queue'] or data['returning']:
            raise ValueError('tunggu sampai robot selesai dan antrean kosong')
        self.strategy_pub.publish(String(data=strategy))

    def add_task(self, body):
        pickup, dropoff = body['pickup'], body['dropoff']
        priority = int(body.get('priority', 0))
        if (pickup not in self.stations or dropoff not in self.stations
                or pickup == dropoff or not 0 <= priority <= 2):
            raise ValueError('tugas tidak valid')
        if self.pub.get_subscription_count() == 0:
            raise ValueError('fleet manager belum jalan')
        self.pub.publish(TransportTask(
            pickup=pickup, dropoff=dropoff, priority=priority))


def make_handler(node):

    class Handler(BaseHTTPRequestHandler):

        def reply(self, code, content, kind='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)

        def do_GET(self):
            if self.path == '/':
                self.reply(200, node.page, 'text/html; charset=utf-8')
            elif self.path == '/api/state':
                self.reply(200, json.dumps(node.data()).encode())
            else:
                self.reply(404, b'{}')

        def do_POST(self):
            # wajib JSON, supaya situs lain tidak bisa kirim tugas diam-diam
            actions = {'/api/task': node.add_task,
                       '/api/strategy': node.set_strategy}
            if (self.path not in actions
                    or self.headers.get('Content-Type') != 'application/json'):
                self.reply(404, b'{}')
                return
            try:
                length = min(int(self.headers.get('Content-Length', 0)), 1000)
                actions[self.path](json.loads(self.rfile.read(length)))
            except (ValueError, KeyError, TypeError) as error:
                self.reply(400, json.dumps({'error': str(error)}).encode())
                return
            self.reply(200, b'{}')

        def log_message(self, *args):
            pass

    return Handler


def main():
    rclpy.init()
    node = Dashboard()
    # default hanya komputer ini; 0.0.0.0 = siapa pun di jaringan yang sama
    server = ThreadingHTTPServer((node.host, node.port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'Dashboard: http://localhost:{node.port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
