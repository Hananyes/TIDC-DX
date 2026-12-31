#!/usr/bin/env python3
import csv
import json
import math
import os
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from interface_ide.msg import TransportTask
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from optimizer import Task, select_task, travel_distance

ARRIVAL_TOLERANCE = 0.3   # m, cek ulang posisi setelah Nav2 bilang sukses
MAX_ATTEMPTS = 2


class FleetManager(Node):

    def __init__(self):
        super().__init__('fleet_manager')

        default = os.path.join(
            get_package_share_directory('ecofleet'), 'config', 'stations.yaml')
        path = self.declare_parameter('stations_file', default).value
        self.strategy = self.declare_parameter('strategy', 'ecofleet').value
        if self.strategy not in ('ecofleet', 'baseline'):
            raise ValueError('strategy harus ecofleet atau baseline')
        self.log_file = os.path.expanduser(self.declare_parameter(
            'log_file', '~/ecofleet_log.csv').value)

        with open(path) as f:
            self.cfg = yaml.safe_load(f)
        self.stations = self.cfg['stations']

        self.queue = []
        self.next_id = 1
        self.task = None
        self.state = 'IDLE'       # IDLE, TO_PICKUP, TO_DROPOFF, TO_STANDBY
        self.busy = False
        self.need_standby = False
        self.resetting = False    # ke standby setelah ganti mode, tidak dihitung
        self.done = 0
        self.failed = 0
        self.dist = {'empty': 0.0, 'loaded': 0.0}
        self.last_xy = None
        self.task_start = 0.0
        self.task_dist = dict(self.dist)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_subscription(
            TransportTask, '/fleet/task_request', self.on_request, 10)
        self.create_subscription(
            String, '/fleet/set_strategy', self.on_strategy, 10)
        self.create_subscription(
            Odometry, '/odometry/filtered', self.on_odom, 20)
        self.status_pub = self.create_publisher(String, '/fleet/status', 10)
        self.create_timer(1.0, self.tick)

        self.get_logger().info(f'ECOFLEET siap, strategi: {self.strategy}')

    def on_request(self, msg):
        unknown = [s for s in (msg.pickup, msg.dropoff) if s not in self.stations]
        if unknown or msg.pickup == msg.dropoff:
            self.get_logger().warning(f'Tugas ditolak: {msg.pickup} -> {msg.dropoff}')
            return
        task = Task(self.next_id, msg.pickup, msg.dropoff, msg.priority, self.now())
        self.next_id += 1
        self.queue.append(task)
        self.get_logger().info(
            f'Tugas #{task.id} masuk: {task.pickup} -> {task.dropoff}')

    def on_strategy(self, msg):
        if msg.data not in ('ecofleet', 'baseline') or msg.data == self.strategy:
            return
        if self.task or self.queue or self.busy:
            self.get_logger().warning('Ganti mode ditolak: robot masih bekerja')
            return
        self.strategy = msg.data
        self.done = self.failed = 0
        self.dist = {'empty': 0.0, 'loaded': 0.0}
        # mulai dari standby supaya perbandingannya adil
        self.need_standby = self.resetting = True
        self.get_logger().info(f'Strategi diganti: {self.strategy}')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is not None:
            step = math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
            if self.state != 'IDLE' and not self.resetting:
                self.dist['loaded' if self.state == 'TO_DROPOFF' else 'empty'] += step
        self.last_xy = (p.x, p.y)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def position(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        # TF basi dianggap tidak ada
        age = self.now() - Time.from_msg(t.header.stamp).nanoseconds / 1e9
        if age > 2.0:
            return None
        return (t.transform.translation.x, t.transform.translation.y)

    def distance(self, a, b):
        return travel_distance(
            a, b, self.cfg['connector_x'], self.cfg['connector_center_x'])

    def tick(self):
        self.publish_status()
        if self.busy or not self.nav.server_is_ready():
            return
        position = self.position()
        if position is None:
            return

        if self.task is None:
            # hanya baseline yang pulang ke standby setelah mengantar
            if self.need_standby:
                self.state = 'TO_STANDBY'
                self.go_to('standby')
                return
            self.task = select_task(
                self.queue, position, self.stations, self.now(),
                self.strategy, self.distance)
            if self.task is None:
                return
            self.queue.remove(self.task)
            self.task_start = self.now()
            self.task_dist = dict(self.dist)
            self.state = 'TO_PICKUP'

        target = self.task.pickup if self.state == 'TO_PICKUP' else self.task.dropoff
        self.go_to(target)

    def go_to(self, station):
        x, y = self.stations[station]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0

        self.busy = True
        self.get_logger().info(f'{self.state}: menuju {station}')
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f: self.on_accepted(f, station))

    def on_accepted(self, future, station):
        handle = future.result()
        if not handle.accepted:
            self.finish_leg(False)
            return
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(f, station))

    def on_result(self, future, station):
        ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
        if ok:
            position = self.position()
            ok = (position is not None and math.dist(
                position, self.stations[station]) <= ARRIVAL_TOLERANCE)
            if not ok:
                self.get_logger().error(
                    f'Nav2 bilang sukses tapi robot tidak di {station}')
        self.finish_leg(ok)

    def finish_leg(self, ok):
        self.busy = False

        if self.state == 'TO_STANDBY':
            self.need_standby = self.resetting = False
            self.state = 'IDLE'
            return

        if not ok:
            self.task.attempts += 1
            if self.task.attempts < MAX_ATTEMPTS:
                self.get_logger().warning(f'Tugas #{self.task.id} dicoba lagi')
                return
            self.close_task('GAGAL')
        elif self.state == 'TO_PICKUP':
            self.task.attempts = 0
            self.state = 'TO_DROPOFF'
        else:
            self.close_task('SELESAI')

    def close_task(self, result):
        task = self.task
        empty = self.dist['empty'] - self.task_dist['empty']
        loaded = self.dist['loaded'] - self.task_dist['loaded']
        energy = (empty * self.cfg['energy_wh_per_m_empty']
                  + loaded * self.cfg['energy_wh_per_m_loaded'])

        if result == 'SELESAI':
            self.done += 1
        else:
            self.failed += 1
        self.write_log([
            time.strftime('%Y-%m-%d %H:%M:%S'), self.strategy, task.id,
            task.pickup, task.dropoff, task.priority, result,
            round(self.task_start - task.created, 1),
            round(self.now() - self.task_start, 1),
            round(empty, 2), round(loaded, 2), round(energy, 4)])
        self.get_logger().info(
            f'Tugas #{task.id} {result}: kosong {empty:.1f} m, muatan {loaded:.1f} m')

        self.task = None
        self.state = 'IDLE'
        self.need_standby = self.strategy == 'baseline'

    def write_log(self, row):
        new = not os.path.exists(self.log_file)
        with open(self.log_file, 'a', newline='') as f:
            writer = csv.writer(f)
            if new:
                writer.writerow([
                    'waktu', 'strategi', 'id', 'pickup', 'dropoff', 'prioritas',
                    'hasil', 'tunggu_s', 'durasi_s', 'jarak_kosong_m',
                    'jarak_muatan_m', 'estimasi_wh'])
            writer.writerow(row)

    def describe(self, task):
        return {'id': task.id, 'pickup': task.pickup,
                'dropoff': task.dropoff, 'priority': task.priority}

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'strategy': self.strategy,
            'returning': self.need_standby,
            'resetting': self.resetting,
            'state': self.state,
            'task': self.describe(self.task) if self.task else None,
            'queue': [self.describe(t) for t in self.queue],
            'done': self.done,
            'failed': self.failed,
            'empty_m': round(self.dist['empty'], 2),
            'loaded_m': round(self.dist['loaded'], 2),
        })))


def main():
    rclpy.init()
    node = FleetManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
