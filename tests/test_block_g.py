#!/usr/bin/env python3
"""Block G verification: safety_status publishing."""
import json, os, sys, time, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

RE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

def load_cfg():
    with open(os.path.expanduser("~/gt_lab_v5/config/experiment.yaml")) as f:
        return yaml.safe_load(f)

class T(Node):
    def __init__(self): super().__init__("test_g"); self.msgs=[]
    def start(self):
        self.create_subscription(String, "/gt_lab/safety_status",
            lambda m: self.msgs.append(m.data), RE)

def main():
    cfg=load_cfg(); N=len(cfg["robots"]); rclpy.init(); node=T(); node.start()
    deadline=time.time()+5
    while time.time()<deadline: rclpy.spin_once(node, timeout_sec=0.1)
    print("="*60); print(" BLOCK G VERIFICATION"); print("="*60); rc=0
    if not node.msgs: print("  [FAIL] no safety_status"); rc=1
    else:
        ok=len(node.msgs)>10; print(f"  {'[PASS]' if ok else '[FAIL]'} msgs: {len(node.msgs)}")
        if not ok: rc=1
        try:
            d=json.loads(node.msgs[-1])
            for i in range(1,N+1):
                ns=f"tb3_{i}"
                if ns in d: print(f"  {ns}: {d[ns]}")
                else: print(f"  [FAIL] {ns} missing"); rc=1
        except: print("  [FAIL] invalid JSON"); rc=1
    print("="*60); node.destroy_node(); rclpy.shutdown(); sys.exit(rc)

if __name__=="__main__": main()
