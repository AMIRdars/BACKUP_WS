"""Measure verified Humble add/remove overhead with complete callback delivery."""
import json
import os
from pathlib import Path
import statistics
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String


def run(persistent, suffix):
    node = rclpy.create_node('executor_benchmark_' + suffix)
    executor = SingleThreadedExecutor(context=node.context) if persistent else None
    received = [0]
    def receive(msg):
        value = json.loads(msg.data)
        assert value['sequence'] >= 0 and len(value['values']) == 20
        received[0] += 1
    subscriptions = [node.create_subscription(String, '/executor_bench/channel_' + str(i), receive, 1000) for i in range(24)]
    publishers = [node.create_publisher(String, '/executor_bench/channel_' + str(i), 1000) for i in range(24)]
    if executor is not None: executor.add_node(node)
    def spin(timeout=0.):
        if executor is None: rclpy.spin_once(node, timeout_sec=timeout)
        else: executor.spin_once(timeout_sec=timeout)
    deadline = time.monotonic() + 10
    while any(p.get_subscription_count() != 1 for p in publishers):
        spin(.001)
        assert time.monotonic() < deadline
    start = time.process_time()
    for _ in range(3000): spin()
    idle_cpu = time.process_time()-start
    start = time.process_time()
    for batch in range(200):
        for publisher in publishers:
            publisher.publish(String(data=json.dumps({'sequence':batch,'values':list(range(20))})))
        deadline = time.monotonic() + 5
        while received[0] < (batch+1)*len(publishers):
            spin(.001)
            assert time.monotonic() < deadline
    work_cpu = time.process_time()-start
    # Discovery and outstanding ready callbacks must remain valid when the
    # recorder adds a service client/subscription or removes review inputs.
    for subscription in subscriptions: node.destroy_subscription(subscription)
    for _ in range(20): spin()
    if executor is not None: executor.shutdown()
    node.destroy_node()
    return dict(idle_cpu_s=idle_cpu, callback_cpu_s=work_cpu, delivered=received[0])


def main():
    available=os.sched_getaffinity(0)
    if available.intersection({18,19}):os.sched_setaffinity(0,available.intersection({18,19}))
    rclpy.init()
    values={'global_add_remove':[], 'persistent':[]}
    try:
        for index in range(4):
            for persistent in ([False, True] if index%2==0 else [True, False]):
                values['persistent' if persistent else 'global_add_remove'].append(run(persistent,str(index)+str(int(persistent))))
    finally:rclpy.shutdown()
    result={k:{'trials':v,'median_idle_cpu_s':statistics.median(x['idle_cpu_s'] for x in v),
        'median_callback_cpu_s':statistics.median(x['callback_cpu_s'] for x in v)} for k,v in values.items()}
    result['idle_cpu_reduction']=1-result['persistent']['median_idle_cpu_s']/result['global_add_remove']['median_idle_cpu_s']
    result['callback_cpu_reduction']=1-result['persistent']['median_callback_cpu_s']/result['global_add_remove']['median_callback_cpu_s']
    (Path(__file__).parent/'executor_benchmark.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
