"""One ROS node per executor process; each task still rechecks live vehicle state."""
import os
from secrets import token_hex
from diagnostics.trace import event,span

_shared=None

def acquire(label):
    global _shared
    persistent=os.environ.get('UAV_PERSISTENT_ROS')=='1'
    if persistent and _shared is not None:
        event('ros.client.reused',node=_shared[1].get_name())
        return _shared
    with span('ros.import'):
        import rclpy
    with span('ros.node.init'):
        rclpy.init(args=[])
        node=rclpy.create_node('m400_'+label+'_client_'+token_hex(4))
    result=(rclpy,node)
    if persistent:_shared=result
    return result

def release(ros,node):
    if _shared is not None and _shared[1] is node:return
    node.destroy_node()
    ros.try_shutdown()
