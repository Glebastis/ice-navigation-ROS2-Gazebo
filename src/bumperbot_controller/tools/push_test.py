#!/usr/bin/env python3
"""Прямой тест физики: подать Twist в /cmd_vel_raw и измерить, сдвинулся ли робот.

Публикует команду напрямую в Gazebo (в обход контроллеров) и сравнивает позу
модели до и после. Отвечает на вопрос «физика вообще двигает робота?».

    python3 tools/push_test.py                        # +0.2 м/с, 5 с
    python3 tools/push_test.py --linear -0.2          # назад
    python3 tools/push_test.py --linear 0 --angular 1.0
    python3 tools/push_test.py --duration 8 --topic /cmd_vel_raw

Длительность отсчитывается по ROS-часам (use_sim_time:=true => часы симуляции).
"""
import argparse
import math
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default='bumperbot')
    parser.add_argument('--linear', type=float, default=0.2)
    parser.add_argument('--angular', type=float, default=0.0)
    parser.add_argument('--duration', type=float, default=5.0)
    parser.add_argument('--rate', type=float, default=20.0)
    parser.add_argument('--settle', type=float, default=1.0,
                        help='пауза с нулевой командой перед стартом, с')
    parser.add_argument('--topic', default='/cmd_vel_raw')
    parser.add_argument('--model-topic', default='/gazebo/model_states')
    args = parser.parse_args()

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('push_test')
    state = {}

    node.create_subscription(
        ModelStates, args.model_topic,
        lambda msg: state.__setitem__('models', msg), 10)
    pub = node.create_publisher(Twist, args.topic, 10)

    def pose():
        msg = state.get('models')
        if msg is None or args.model not in msg.name:
            return None
        return msg.pose[msg.name.index(args.model)]

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)

    def wait_pose(timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if pose() is not None:
                return True
        return False

    if not wait_pose():
        print('нет данных в %s — Gazebo запущена? робот заспавнен?'
              % args.model_topic)
        node.destroy_node()
        rclpy.try_shutdown()
        return

    print('команда: linear=%+.2f м/с angular=%+.2f рад/с, %.1f с (sim), топик %s'
          % (args.linear, args.angular, args.duration, args.topic))

    zero = Twist()
    end = time.monotonic() + args.settle + 1.0
    while time.monotonic() < end and rclpy.ok():
        pub.publish(zero)
        rclpy.spin_once(node, timeout_sec=1.0 / args.rate)

    start = pose()
    x0, y0 = start.position.x, start.position.y
    yaw0 = yaw_from_quaternion(start.orientation)
    print('старт:  x=%.4f y=%.4f yaw=%+.1f°' % (x0, y0, math.degrees(yaw0)))

    cmd = Twist()
    cmd.linear.x = args.linear
    cmd.angular.z = args.angular

    wall_guard = time.monotonic() + args.duration * 10.0 + 10.0
    t0 = node.get_clock().now()
    while rclpy.ok():
        pub.publish(cmd)
        rclpy.spin_once(node, timeout_sec=1.0 / args.rate)
        elapsed = (node.get_clock().now() - t0).nanoseconds * 1e-9
        if elapsed >= args.duration or time.monotonic() > wall_guard:
            break

    for _ in range(10):
        pub.publish(zero)
        rclpy.spin_once(node, timeout_sec=0.02)
    spin(1.0)

    finish = pose()
    x1, y1 = finish.position.x, finish.position.y
    yaw1 = yaw_from_quaternion(finish.orientation)
    dist = math.hypot(x1 - x0, y1 - y0)
    dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))

    print('финиш:  x=%.4f y=%.4f yaw=%+.1f°' % (x1, y1, math.degrees(yaw1)))
    print('смещение: %.4f м (dx=%+.4f, dy=%+.4f), поворот %+.1f°'
          % (dist, x1 - x0, y1 - y0, math.degrees(dyaw)))

    expected_path = abs(args.linear) * args.duration
    expected_yaw = abs(args.angular) * args.duration
    if expected_path > 1e-6:
        print('ожидалось пройти %.3f м, пройдено %.3f м (%.0f %%)'
              % (expected_path, dist, 100.0 * dist / expected_path))
    if expected_yaw > 1e-6:
        print('ожидалось повернуть %.1f°, повёрнуто %.1f°'
              % (math.degrees(expected_yaw), math.degrees(abs(dyaw))))

    if expected_path > 1e-6 and expected_yaw < 1e-6:
        if dist > max(0.02, 0.25 * expected_path):
            print('ВЕРДИКТ: физика работает — робот едет по команде.')
        else:
            print('ВЕРДИКТ: робота НЕ сдвинуло. Колёса крутятся, тяги нет '
                  '(fdir1/контакт) или робот упёрся.')
    elif expected_yaw > 1e-6 and expected_path < 1e-6:
        if abs(dyaw) > max(0.05, 0.25 * expected_yaw):
            print('ВЕРДИКТ: поворот на месте работает.')
        else:
            print('ВЕРДИКТ: робот НЕ поворачивается (трение/упор).')
    else:
        print('ВЕРДИКТ: едет=%.3f м, поворачивает=%.1f°'
              % (dist, math.degrees(abs(dyaw))))

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
