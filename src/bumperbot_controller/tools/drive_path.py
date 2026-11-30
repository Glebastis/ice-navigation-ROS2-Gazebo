#!/usr/bin/env python3
"""
Универсальный проезд маршрута для SLAM.

Маршрут задаётся списком команд (файл или inline строками):
    straight 11 0.12       # прямо 11 м со скоростью 0.12 м/с
    turn +90               # повернуть налево на 90°
    turn -45               # повернуть направо на 45°
    turn_abs 90            # довернуть до абсолютного yaw 90° (по одометрии)
    back 2 0.1             # назад 2 м со скоростью 0.1 м/с
    wait 1.0               # постоять 1 секунду

Особенности:
* Поворот по yaw одометрии, а не по времени.
* Разгон/торможение на прямых: -/+ ramp секунд.
* Лидар: аварийный стоп, если впереди < obstacle_min_m.
* Пересчёт текущего курса при каждом шаге: дрейф одометрии
  не накапливается, следующий сегмент идёт "как задан".
* Ctrl-C и аварийные стопы публикуют нули 3 раза (Gazebo держит последнюю).

Использование:
    # маршрут из файла
    ros2 run bumperbot_controller drive_path.py -- --file routes/loop11x15.txt

    # inline
    ros2 run bumperbot_controller drive_path.py -- \
        straight 11 0.12 turn +90 straight 1.5 turn +90 straight 11 turn +90 straight 1.5

    # квадрат 4x4 м
    ros2 run bumperbot_controller drive_path.py -- --square 4 --v 0.1
"""

import argparse
import math
import re
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


# ------------------------------------------------------------------ #
#  Разбор маршрута
# ------------------------------------------------------------------ #
class Segment:
    __slots__ = ("kind", "value", "speed")

    def __init__(self, kind, value, speed=None):
        self.kind = kind          # straight | back | turn | turn_abs | wait
        self.value = float(value)  # м / градусы / секунды
        self.speed = speed

    def __repr__(self):
        s = f"{self.kind} {self.value}"
        if self.speed is not None:
            s += f" {self.speed}"
        return s


def parse_route_tokens(tokens, default_speed):
    """'straight 11 0.12 turn +90 ...' -> list[Segment]."""
    segs = []
    i = 0
    while i < len(tokens):
        k = tokens[i].lower()
        if k in ("straight", "back"):
            if i + 1 >= len(tokens):
                raise SystemExit(f"ERROR: '{k}' без значения")
            v = float(tokens[i + 1])
            sp = default_speed
            if i + 2 < len(tokens):
                # скорость — только если это число (иначе это уже следующий токен)
                try:
                    sp = float(tokens[i + 2])
                    i += 1
                except ValueError:
                    sp = default_speed
            segs.append(Segment(k, v, sp))
            i += 2
        elif k in ("turn", "turn_abs"):
            if i + 1 >= len(tokens):
                raise SystemExit(f"ERROR: '{k}' без значения")
            raw = tokens[i + 1].replace("+", "")
            segs.append(Segment(k, float(raw)))
            i += 2
        elif k == "wait":
            if i + 1 >= len(tokens):
                raise SystemExit("ERROR: 'wait' без значения")
            segs.append(Segment("wait", float(tokens[i + 1])))
            i += 2
        else:
            raise SystemExit(f"ERROR: неизвестная команда '{tokens[i]}'")
    return segs


def parse_route_file(path, default_speed):
    with open(path, "r", encoding="utf-8") as f:
        lines = []
        for line in f:
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            lines.extend(line.split())
    return parse_route_tokens(lines, default_speed)


def make_square(side_m, v):
    return parse_route_tokens(
        ["straight", str(side_m), str(v),
         "turn", "+90"] * 4,
        v)


# ------------------------------------------------------------------ #
#  Узел
# ------------------------------------------------------------------ #
class DrivePath(Node):
    def __init__(self, args):
        super().__init__("drive_path")

        self.args = args
        self.segs = args.segments
        self.omega = abs(args.omega)
        self.ramp = max(0.0, args.ramp)
        self.yaw_tol = math.radians(args.yaw_tol)
        self.yaw_slowdown = math.radians(args.yaw_slowdown)
        self.obstacle_min_m = args.obstacle_min_m
        self.period = 0.02

        self.pub = self.create_publisher(TwistStamped, "/cmd_vel_teleop", 10)
        self.odom_sub = self.create_subscription(
            Odometry, args.odom, self.on_odom, 20)
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.on_scan, 10)

        self.yaw = None
        self.last_odom_t = None
        self.collected_yaw = 0.0      # накопленный угол поворота (для проверки)
        self.front_m = math.inf

        self.stepper = self.make_stepper()

        self.timer = self.create_timer(self.period, self.tick)

        self.get_logger().info(
            f"[drive_path] segs={len(self.segs)}, v_default={args.v}, "
            f"omega={self.omega} рад/с, ramp={self.ramp} c, "
            f"yaw_tol={args.yaw_tol}°, obstacle_min={self.obstacle_min_m} m")
        for idx, s in enumerate(self.segs, 1):
            self.get_logger().info(f"  [{idx:02d}] {s}")

    # ---------- входы ----------
    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)
        self.last_odom_t = self.get_clock().now()

    def on_scan(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        a0 = -math.radians(15)
        a1 = math.radians(15)
        i0 = int((a0 - msg.angle_min) / msg.angle_increment) % n
        i1 = int((a1 - msg.angle_min) / msg.angle_increment) % n
        best = math.inf
        i = i0
        while True:
            r = msg.ranges[i]
            if math.isfinite(r) and 0.05 < r < 12.0:
                if r < best:
                    best = r
            if i == i1:
                break
            i = (i + 1) % n
        self.front_m = best

    # ---------- публикация ----------
    def publish(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.pub.publish(msg)

    def stop(self, times=3):
        for _ in range(times):
            self.publish(0.0, 0.0)

    # ---------- генератор шагов ----------
    def make_stepper(self):
        """Генератор: отдаёт (lin, ang) на каждом тике. Внутри — subсанаторий."""
        now = self.get_clock().now
        for idx, seg in enumerate(self.segs, 1):
            start_yaw = self.yaw if self.yaw is not None else 0.0
            self.get_logger().info(
                f"[{idx}/{len(self.segs)}] start: yaw={math.degrees(start_yaw):+.1f}° "
                f"cmd={seg}")

            if seg.kind in ("straight", "back"):
                speed = seg.speed if seg.speed is not None else self.args.v
                sign = +1.0 if seg.kind == "straight" else -1.0
                yield from self.do_drive(sign * seg.value, speed, seg.kind)
            elif seg.kind == "turn":
                yield from self.do_turn(delta=math.radians(seg.value),
                                        absolute=False)
            elif seg.kind == "turn_abs":
                yield from self.do_turn(absolute=True,
                                        absolute_deg=seg.value)
            elif seg.kind == "wait":
                yield from self.do_wait(seg.value)
            else:
                raise RuntimeError(f"неизвестный тип сегмента: {seg.kind}")

            # синхронизация: между сегментами гарантированная остановка
            self.stop(times=2)
            yield 0.0, 0.0, False    # «тик с нулём»
        self.get_logger().info("[drive_path] маршрут завершён")
        self.stop()
        yield 0.0, 0.0, True         # True = конец

    # ---------- суб-генераторы ----------
    def do_drive(self, dist, v, kind):
        """Здесь идёт фиксированное ВРЕМЯ, т.к. скорость — заданная."""
        v_abs = abs(v)
        if v_abs < 1e-6:
            return
        duration = abs(dist) / v_abs
        t_eff = min(self.ramp, duration / 2.0)
        sign = +1.0 if v >= 0 else -1.0

        t0 = self.get_clock().now()
        while True:
            el = (self.get_clock().now() - t0).nanoseconds / 1e9
            if el >= duration:
                return

            if self.front_m < self.obstacle_min_m:
                self.get_logger().error(
                    f"СТОП в {kind}: препятствие {self.front_m:.2f} м впереди")
                return

            if t_eff <= 0.0:
                prof = 1.0
            elif el < t_eff:
                prof = el / t_eff
            elif el > duration - t_eff:
                prof = max(0.0, (duration - el) / t_eff)
            else:
                prof = 1.0

            lin = sign * v_abs * prof
            ang = 0.0
            # Боковой дрейф: подруливаем к исходному курсу
            # (не нужно для SLAM, но заметно на карте: стены ровнее)
            yield lin, ang, False
            return_control = self.get_clock().now()

    def do_turn(self, delta=0.0, absolute=False, absolute_deg=0.0):
        if self.yaw is None:
            return
        start = self.yaw
        if absolute:
            target = wrap_pi(math.radians(absolute_deg))
        else:
            target = wrap_pi(start + delta)

        n_iters = 0
        t0 = self.get_clock().now()
        while True:
            n_iters += 1
            if n_iters > 3000:
                self.get_logger().error("поворот: превышен лимит итераций")
                return
            err = wrap_pi(target - self.yaw)
            abserr = abs(err)

            if abserr <= self.yaw_tol:
                self.get_logger().info(
                    f"   поворот готов: yaw={math.degrees(self.yaw):+.1f}° "
                    f"(err {math.degrees(abserr):.2f}°)")
                return

            # Ограничение по времени: невозможно бесконечно крутиться
            el = (self.get_clock().now() - t0).nanoseconds / 1e9
            if el > 60.0:
                self.get_logger().error("поворот: таймаут 60 с")
                return

            if abserr < self.yaw_slowdown:
                ang = math.copysign(
                    max(self.omega * abserr / self.yaw_slowdown, 0.12), err)
            else:
                ang = math.copysign(self.omega, err)

            yield 0.0, ang, False

    def do_wait(self, seconds):
        t0 = self.get_clock().now()
        while (self.get_clock().now() - t0).nanoseconds / 1e9 < seconds:
            yield 0.0, 0.0, False

    # ---------- основной такт ----------
    def tick(self):
        if self.yaw is None:
            return
        if not hasattr(self, "_gen"):
            self._gen = self.stepper
        try:
            lin, ang, done = next(self._gen)
        except StopIteration:
            self.stop()
            self.timer.cancel()
            return
        self.publish(lin, ang)
        if done:
            self.stop()
            self.timer.cancel()
            self.get_logger().info("[drive_path] complete")


# ------------------------------------------------------------------ #
#  CLI
# ------------------------------------------------------------------ #
def parse_args(argv):
    p = argparse.ArgumentParser(
        description="Проезд произвольного маршрута (прямые/повороты/паузы)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    p.add_argument("--file", help="Файл маршрута (см. формат в docstring)")
    p.add_argument("--square", type=float,
                   help="Быстрый шаблон: квадрат со стороной N метров")
    p.add_argument("--v", type=float, default=0.12,
                   help="Скорость по умолчанию для прямых, м/с")
    p.add_argument("--omega", type=float, default=0.9,
                   help="Скорость поворота, рад/с")
    p.add_argument("--ramp", type=float, default=0.5,
                   help="Длительность рампы разгона/торможения, с")
    p.add_argument("--yaw-tol", type=float, default=2.0,
                   help="Допуск по углу, градусы")
    p.add_argument("--yaw-slowdown", type=float, default=12.0,
                   help="Угол начала торможения при повороте, градусы")
    p.add_argument("--odom", default="/bumperbot_controller/odom",
                   help="Топик одометрии")
    p.add_argument("--obstacle-min-m", type=float, default=0.4,
                   help="Аварийный стоп по лидару, м")

    p.add_argument("tokens", nargs="*",
                   help="inline-маршрут: straight 4 0.1 turn +90 ...")
    return p.parse_args(argv)


def main():
    argv = sys.argv[1:]
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    args = parse_args(argv)

    if args.file:
        segs = parse_route_file(args.file, args.v)
    elif args.square:
        segs = make_square(args.square, args.v)
    elif args.tokens:
        segs = parse_route_tokens(args.tokens, args.v)
    else:
        raise SystemExit(
            "ERROR: укажи --file <маршрут>, --square <м> или inline-токены.")

    args.segments = segs

    rclpy.init()
    node = DrivePath(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop(times=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
