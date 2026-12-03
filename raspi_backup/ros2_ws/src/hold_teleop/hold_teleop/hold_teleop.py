#!/usr/bin/env python3
"""SSH teleop: bounded taps, persistent terminal mode, monotonic deadline."""
import os
import select
import signal
import sys
import termios
import time
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class TapState:
    def __init__(self, linear=0.40, angular=5.0, duration=0.25):
        self.linear, self.angular, self.duration = linear, angular, duration
        self.command = (0.0, 0.0)
        self.deadline = 0.0
    def key(self, key, now):
        if key in (' ', 'x', 'X', '\x1b'):
            self.command, self.deadline = (0.0, 0.0), 0.0
        elif key.lower() in ('w', 's', 'a', 'd') and now >= self.deadline:
            self.command = {'w':(self.linear,0.0),'s':(-self.linear,0.0),
                            'a':(0.0,self.angular),'d':(0.0,-self.angular)}[key.lower()]
            self.deadline = now + self.duration
    def value(self, now):
        return self.command if now < self.deadline else (0.0, 0.0)

def main(args=None):
    if not sys.stdin.isatty():
        raise SystemExit('Interactive SSH terminal required; do not use nohup or a pipe.')
    rclpy.init(args=args)
    node = Node('hold_teleop')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    state = TapState()
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    def send(v):
        msg=Twist(); msg.linear.x,msg.angular.z=v; pub.publish(msg)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    try:
        deadline=time.monotonic()+8
        while rclpy.ok() and pub.get_subscription_count()==0 and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.1)
        if pub.get_subscription_count()==0:
            raise RuntimeError('No command subscriber: start bridge first')
        if node.count_publishers('/cmd_vel')>1:
            raise RuntimeError('Another cmd_vel publisher exists; stop other teleop/Nav2 first')
        tty.setcbreak(fd)
        print('READY: tap W forward / S reverse / A left / D right. Each tap 0.25 sec. SPACE or X stop; Q/Ctrl+C exit. Do not hold keys.',flush=True)
        while rclpy.ok():
            if node.count_publishers('/cmd_vel')>1:
                raise RuntimeError('Another command publisher appeared; teleop stopped')
            ready,_,_=select.select([fd],[],[],0.05)
            if ready:
                data=os.read(fd,128)
                if not data: break
                if b'\x03' in data or b'q' in data or b'Q' in data: break
                # Stop wins over any queued movement; escape sequences never become commands.
                if any(k in data for k in (b' ',b'x',b'X',b'\x1b')):
                    state.key(' ',time.monotonic())
                else:
                    keys=[chr(k) for k in data if chr(k).lower() in 'wasd']
                    if keys: state.key(keys[-1],time.monotonic())
            send(state.value(time.monotonic()))
            rclpy.spin_once(node,timeout_sec=0)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                for _ in range(5): send((0.0,0.0)); time.sleep(0.05)
        finally:
            termios.tcsetattr(fd,termios.TCSADRAIN,saved)
            node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
        print('Teleop exited; zero velocity sent.',flush=True)

if __name__=='__main__': main()
