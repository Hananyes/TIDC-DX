#!/usr/bin/env python3
"""Kirim skenario yang sama ke ecofleet/baseline, lalu bandingkan hasilnya."""
import json
import os
import time

import rclpy
from interface_ide.msg import TransportTask
from rclpy.node import Node
from std_msgs.msg import String

# Skenario contoh: pickup berikutnya ada di dekat drop-off sebelumnya,
# jadi memang menguntungkan task chaining.
TASKS = [
    ('gudang_a', 'assembly_b'),
    ('assembly_b', 'gudang_c'),
]
RESULT_FILE = os.path.expanduser('~/ecofleet_hasil.json')


def main():
    rclpy.init()
    node = Node('ecofleet_demo')
    status = {}
    node.create_subscription(
        String, '/fleet/status',
        lambda m: status.update(json.loads(m.data)), 10)
    pub = node.create_publisher(TransportTask, '/fleet/task_request', 10)

    def spin(seconds=0.2):
        rclpy.spin_once(node, timeout_sec=seconds)

    print('Menunggu fleet manager...', flush=True)
    while not status or pub.get_subscription_count() == 0:
        spin()
    if status['done'] or status['failed'] or status['queue'] or status['task']:
        raise SystemExit('Fleet manager sudah dipakai. Restart semua launch dulu.')

    strategy = status['strategy']
    for pickup, dropoff in TASKS:
        pub.publish(TransportTask(pickup=pickup, dropoff=dropoff))
        spin()
    print(f'{len(TASKS)} tugas terkirim, strategi: {strategy}', flush=True)

    start = time.monotonic()
    while (status['done'] + status['failed'] < len(TASKS)
           or status['returning'] or status['state'] != 'IDLE'):
        spin()

    result = {
        'selesai': status['done'],
        'gagal': status['failed'],
        'kosong_m': status['empty_m'],
        'muatan_m': status['loaded_m'],
        'waktu_s': round(time.monotonic() - start),
    }
    results = {}
    if os.path.exists(RESULT_FILE):
        with open(RESULT_FILE) as f:
            results = json.load(f)
    results[strategy] = result
    with open(RESULT_FILE, 'w') as f:
        json.dump(results, f, indent=2)

    for name, r in results.items():
        print(f'{name:9s} {r}')
    both = [results.get(n) for n in ('baseline', 'ecofleet')]
    if all(both) and not any(r['gagal'] for r in both) and both[0]['kosong_m']:
        saved = 100 * (1 - both[1]['kosong_m'] / both[0]['kosong_m'])
        print(f'Perjalanan kosong ecofleet berkurang {saved:.0f}% dari baseline')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
