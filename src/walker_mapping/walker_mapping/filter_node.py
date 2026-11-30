"""Independent subscriber/filter/publisher; never configures a sensor."""
import json
import pathlib
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from .lidar_filter import filter_cloud,validate_config

ROOT=pathlib.Path('/mnt/walker-slam')
class FilterNode(Node):
    def __init__(self,config=None,namespace='/walker_slam',input_topic='/livox/lidar'):
        settings=config if config is not None else yaml.safe_load((ROOT/'config/lidar_filter.yaml').read_text())
        if not isinstance(settings,dict) or set(settings)!= {'mode','min_range'}:
            raise ValueError('filter config requires only mode and min_range')
        self.mode=settings['mode'];self.min_range=float(settings['min_range'])
        validate_config(self.mode,self.min_range)
        super().__init__('walker_lidar_filter',namespace=namespace,enable_rosout=False)
        self.publisher=self.create_publisher(PointCloud2,'lidar_filtered',1)
        self.diagnostic=self.create_publisher(String,'filter_diagnostics',1)
        self.subscription=self.create_subscription(PointCloud2,input_topic,self.receive,
            QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.input_scans=0;self.output_scans=0;self.invalid_scans=0;self.empty_scans=0
        self.totals={k:0 for k in ('input_points','kept_points','invalid_points','rear_points','near_points')}
        self.last={};self.last_stamp=None;self.processing_ms=0.;self.last_error_log=-1e30
        self.timer=self.create_timer(2.,self.report)
    def receive(self,message):
        self.input_scans+=1;start=time.monotonic()
        try:
            output,stats=filter_cloud(message,self.mode,self.min_range)
        except ValueError as exc:
            self.invalid_scans+=1
            if start-self.last_error_log>=5:
                self.get_logger().error('Rejected filter input: '+str(exc));self.last_error_log=start
            return
        self.publisher.publish(output);self.output_scans+=1
        if output.width==0:self.empty_scans+=1
        self.last=stats
        for key in self.totals:self.totals[key]+=stats[key]
        self.last_stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        self.processing_ms=(time.monotonic()-start)*1000
    def report(self):
        result=dict(mode=self.mode,min_range=self.min_range,input_scans=self.input_scans,
                    output_scans=self.output_scans,invalid_scans=self.invalid_scans,empty_scans=self.empty_scans,
                    last=self.last,totals=self.totals,processing_ms=round(self.processing_ms,3),
                    input_age_s=None if self.last_stamp is None else (time.time_ns()-self.last_stamp)/1e9)
        message=String();message.data=json.dumps(result);self.diagnostic.publish(message)

def main():
    rclpy.init();node=FilterNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
