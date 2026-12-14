"""Optional read-only ROS 2 monitoring transport."""
import json
import logging


class Bridge:
    def __init__(self, settings, robots):
        import rclpy
        from geometry_msgs.msg import Pose2D
        from std_msgs.msg import String
        self.api, self.pose_msg, self.json_msg = rclpy,Pose2D,String
        self.api.init()
        self.node = self.api.create_node("smores_sim")
        namespace = settings["namespace"].rstrip("/")
        self.namespace = namespace
        self.pose, self.robot_status = {}, {}
        self.add_robots(robots)
        self.fleet = {t:self.node.create_publisher(String,f"{namespace}/fleet/{t}",10)
                      for t in ("status","topology","assembly_state","paths")}
        self.interval = 1/settings["publish_hz"]
        self.last = -self.interval

    def add_robots(self, robots):
        for i in robots.keys() - self.pose.keys():
            self.pose[i] = self.node.create_publisher(self.pose_msg,f"{self.namespace}/robot_{i}/pose",10)
            self.robot_status[i] = self.node.create_publisher(self.json_msg,f"{self.namespace}/robot_{i}/status",10)

    def publish(self, engine):
        time = engine.data.time
        if 0 <= time-self.last < self.interval:
            return
        self.last = time
        def send(publisher,data):
            publisher.publish(self.json_msg(data=json.dumps(data)))
        try:
            self.add_robots(engine.robots)
            for i,robot in engine.robots.items():
                x,y = robot.xy
                self.pose[i].publish(self.pose_msg(x=float(x),y=float(y),theta=robot.yaw))
                send(self.robot_status[i],{"state":engine.state(i).value})
            send(self.fleet["status"],{"offline":sorted(engine.failed),"time":time})
            send(self.fleet["topology"],[e.ports for e in sorted(engine.completed,key=lambda edge:edge.mover)])
            send(self.fleet["assembly_state"],{"stage":engine.stage,"goal":engine.goal,"connected":len(engine.completed)})
            send(self.fleet["paths"],{i:[point.tolist() for point in task.path] for i,task in engine.tasks.items()})
        except Exception as error:
            logging.getLogger("smores").warning("ROS 2 publishing stopped: %s",error)
            self.last = float("inf")
            self.publish = lambda engine: None

    def close(self):
        try:
            self.node.destroy_node()
            if self.api.ok():
                self.api.shutdown()
        except Exception:
            logging.getLogger("smores").debug("ROS 2 shutdown failed",exc_info=True)
