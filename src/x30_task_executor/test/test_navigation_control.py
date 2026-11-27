#!/usr/bin/env python3
"""A failed map startup must terminate the navigation process it just spawned."""
import json
import os
import subprocess
import threading
import time

os.environ['ROS_DOMAIN_ID']='97'
os.environ['ROS_LOCALHOST_ONLY']='1'
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from x30_task_executor.navigation_control import NavigationControl


class FailedNavigation(NavigationControl):
    def start(self, event):
        self.current=event
        self.process=subprocess.Popen(['sleep','60'],start_new_session=True)
        self.child_pid=self.process.pid
        raise RuntimeError('injected map-loading failure')


def main():
    rclpy.init()
    control=FailedNavigation()
    peer=Node('navigation_failure_test')
    pub=peer.create_publisher(String,'/dog/localization_status',10)
    pool=MultiThreadedExecutor(num_threads=3)
    pool.add_node(control);pool.add_node(peer)
    thread=threading.Thread(target=pool.spin,daemon=True);thread.start()
    try:
        deadline=time.monotonic()+5
        while pub.get_subscription_count()==0 and time.monotonic()<deadline:time.sleep(.02)
        pub.publish(String(data=json.dumps(dict(state='RUNNING',map_id='test',session_id='failure',navigation_required=True))))
        deadline=time.monotonic()+5
        while control.state!='ERROR' and time.monotonic()<deadline:time.sleep(.02)
        assert control.state=='ERROR' and control.process is None
        try:os.kill(control.child_pid,0)
        except ProcessLookupError:pass
        else:raise AssertionError('orphaned navigation process after failed map load')
        print('PASS failed map load stops owned navigation and publishes ERROR',flush=True)
    finally:
        control.stop();pool.shutdown(timeout_sec=2);thread.join(timeout=2)
        control.destroy_node();peer.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
