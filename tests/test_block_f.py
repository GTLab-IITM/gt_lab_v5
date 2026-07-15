#!/usr/bin/env python3
"""Block F verification: cmd_vel published, limits, watchdog."""
import os, sys, time, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, Vector3Stamped

RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

def load_cfg():
    with open(os.path.expanduser("~/gt_lab_v3_1/config/experiment.yaml")) as f:
        return yaml.safe_load(f)

class T(Node):
    def __init__(self, N, v_max, w_max, wd):
        super().__init__("test_f"); self.N=N; self.v_max=v_max; self.w_max=w_max; self.wd=wd
        self.cmd={f"tb3_{i}":[] for i in range(1,N+1)}; self.pub_u={}
        for i in range(1,N+1):
            ns=f"tb3_{i}"
            self.create_subscription(Twist, f"/{ns}/cmd_vel",
                lambda m,n=ns: self.cmd[n].append(m), RE)
            self.pub_u[ns]=self.create_publisher(Vector3Stamped, f"/{ns}/u", RE)
        time.sleep(1)
    def run(self):
        print("="*60); print(" BLOCK F VERIFICATION"); print("="*60)
        ok_all=True
        for i in range(1,self.N+1):
            ns=f"tb3_{i}"; print(f"\n  {ns}:")
            self.cmd[ns].clear()
            for _ in range(30):
                m=Vector3Stamped(); m.header.stamp=self.get_clock().now().to_msg()
                m.vector.x=0.1; self.pub_u[ns].publish(m)
                rclpy.spin_once(self,timeout_sec=0.0); time.sleep(0.033)
            time.sleep(0.5)
            for _ in range(10): rclpy.spin_once(self,timeout_sec=0.05)
            n=len(self.cmd[ns]); ok=n>3; ok_all&=ok
            print(f"    {'[PASS]' if ok else '[FAIL]'} cmd_vel: {n} msgs")
            if self.cmd[ns]:
                bad=any(abs(m.linear.x)>self.v_max+0.01 or
                        abs(m.angular.z)>self.w_max+0.01 for m in self.cmd[ns])
                ok=not bad; ok_all&=ok
                print(f"    {'[PASS]' if ok else '[FAIL]'} limits ok")
            self.cmd[ns].clear()
            deadline=time.time()+self.wd+0.5
            while time.time()<deadline: rclpy.spin_once(self,timeout_sec=0.05)
            if self.cmd[ns]:
                last=self.cmd[ns][-1]
                ok=abs(last.linear.x)<0.01; ok_all&=ok
                print(f"    {'[PASS]' if ok else '[FAIL]'} watchdog: v={last.linear.x:.3f}")
            else:
                print(f"    [PASS] watchdog: no output after timeout")
        print(f"\n{'='*60}")
        print(f"  BLOCK F: {'ALL PASS' if ok_all else 'SOME FAIL'}")
        print("="*60); return 0 if ok_all else 1

def main():
    cfg=load_cfg(); N=len(cfg["robots"]); rclpy.init()
    node=T(N, cfg["feedback_linearization"]["v_max"],
           cfg["feedback_linearization"]["w_max"],
           cfg["safety"]["watchdog_timeout"])
    try: rc=node.run()
    finally: node.destroy_node(); rclpy.shutdown()
    sys.exit(rc)

if __name__=="__main__": main()
