#!/usr/bin/env python3
"""Block C verification: EKF publishing, accuracy, smoothness."""
import math, os, statistics, sys, time, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry

BE = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

def load_cfg():
    with open(os.path.expanduser("~/gt_lab_v5/config/experiment.yaml")) as f:
        return yaml.safe_load(f)

class T(Node):
    def __init__(self, N):
        super().__init__("test_c"); self.N=N
        self.gt={}
        self.ekf={f"tb3_{i}":{"data":[],"prev":None,"jumps":[],"times":[]}
                  for i in range(1,N+1)}
        for i in range(1,N+1):
            ns=f"tb3_{i}"
            self.create_subscription(Odometry, f"/{ns}/ground_truth",
                lambda m,n=ns: self._gt(n,m), BE)
            self.create_subscription(Odometry, f"/{ns}/odometry/mixed",
                lambda m,n=ns: self._ekf(n,m), RE)
    def _gt(self,ns,m): self.gt[ns]=(m.pose.pose.position.x,m.pose.pose.position.y)
    def _ekf(self,ns,m):
        self.ekf[ns]["times"].append(time.time())
        x=m.pose.pose.position.x; y=m.pose.pose.position.y
        if ns in self.gt:
            self.ekf[ns]["data"].append(math.sqrt(
                (x-self.gt[ns][0])**2+(y-self.gt[ns][1])**2))
        prev=self.ekf[ns]["prev"]
        if prev: self.ekf[ns]["jumps"].append(
            math.sqrt((x-prev[0])**2+(y-prev[1])**2))
        self.ekf[ns]["prev"]=(x,y)
    def report(self):
        print("="*60); print(" BLOCK C VERIFICATION"); print("="*60)
        ok_all=True
        for i in range(1,self.N+1):
            ns=f"tb3_{i}"; d=self.ekf[ns]; print(f"\n  {ns}:")
            if not d["times"]: print("    [FAIL] no messages"); ok_all=False; continue
            ok=len(d["times"])>20; ok_all&=ok
            print(f"    {'[PASS]' if ok else '[FAIL]'} msgs: {len(d['times'])}")
            if d["data"]:
                me=statistics.mean(d["data"])*100; ok=me<2.0; ok_all&=ok
                print(f"    {'[PASS]' if ok else '[FAIL]'} mean err: {me:.2f} cm")
            if d["jumps"]:
                mj=max(d["jumps"])*100; ok=mj<5.0; ok_all&=ok
                print(f"    {'[PASS]' if ok else '[FAIL]'} max jump: {mj:.2f} cm")
        print(f"\n{'='*60}")
        print(f"  BLOCK C: {'ALL PASS' if ok_all else 'SOME FAIL'}")
        print("="*60); return 0 if ok_all else 1

def main():
    cfg=load_cfg(); N=len(cfg["robots"])
    rclpy.init(); node=T(N)
    deadline=time.time()+12
    while time.time()<deadline: rclpy.spin_once(node, timeout_sec=0.1)
    rc=node.report(); node.destroy_node(); rclpy.shutdown(); sys.exit(rc)

if __name__=="__main__": main()
