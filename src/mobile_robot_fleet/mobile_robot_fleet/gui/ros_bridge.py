"""
ROS ile arayüz arasındaki köprü.

rclpy düğümü ayrı bir iş paracığında dönüyor; gelen veriler Qt sinyalleriyle
arayüz iş parçacığına aktarılıyor (Qt widget'larına sadece ana iş parçacığından
dokunulabilir). Servis çağrıları asenkron, sonuç yine sinyalle geliyor.

Yalçın OLGAÇ
"""

import threading

import rclpy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from mobile_robot_interfaces.msg import FleetStatus
from geometry_msgs.msg import Twist
from mobile_robot_interfaces.srv import (AddRobot, AddTask, CancelTask, EditPlan, MappingCommand,
                                         RobotCommand,
                                         RemoveRobot, SendRobot, SetManual)
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from PyQt5.QtCore import QObject, pyqtSignal
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class RosBridge(QObject):
    status = pyqtSignal(object)              # FleetStatus
    live_map = pyqtSignal(str, object)       # robot, OccupancyGrid
    slam_pose = pyqtSignal(str, object)      # robot, PoseWithCovarianceStamped
    result = pyqtSignal(bool, str)           # servis sonucu (başarı, mesaj)
    plan = pyqtSignal(str)                   # yol planı (YAML)
    people = pyqtSignal(object, object)      # işçiler, engeller: [(x, y), ...]

    def __init__(self):
        super().__init__()
        rclpy.init()
        self.node = Node('fleet_gui')
        self.node.create_subscription(FleetStatus, '/fleet/status',
                                      lambda m: self.status.emit(m), 10)
        self.clients = {
            'add_task': self.node.create_client(AddTask, '/fleet/add_task'),
            'cancel_task': self.node.create_client(CancelTask, '/fleet/cancel_task'),
            'add_robot': self.node.create_client(AddRobot, '/fleet/add_robot'),
            'remove_robot': self.node.create_client(RemoveRobot, '/fleet/remove_robot'),
            'send_robot': self.node.create_client(SendRobot, '/fleet/send_robot'),
            'mapping': self.node.create_client(MappingCommand, '/fleet/mapping'),
            'set_manual': self.node.create_client(SetManual, '/fleet/set_manual'),
            'edit_plan': self.node.create_client(EditPlan, '/fleet/edit_plan'),
            'robot_command': self.node.create_client(RobotCommand, '/fleet/robot_command'),
        }
        self.people_xy, self.obstacles_xy = [], []
        self.scans = {}                  # robot -> son LaserScan
        self.scan_subs = {}
        self.detections = {}             # robot -> {tür: [(x, y, boyut)]}
        self.node.create_subscription(PoseArray, '/sim/people', self.on_people, 5)
        self.node.create_subscription(PoseArray, '/sim/obstacles', self.on_obstacles, 5)
        self.manual_pubs = {}
        self.map_subs = {}
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def call(self, name, request):
        """Servisi asenkron çağır, sonucu result sinyaliyle bildir."""
        client = self.clients[name]
        if not client.service_is_ready():
            self.result.emit(False, 'filo yöneticisine ulaşılamıyor')
            return
        future = client.call_async(request)
        future.add_done_callback(
            lambda f: self.result.emit(bool(f.result().ok), f.result().message)
            if f.result() is not None else self.result.emit(False, 'servis cevap vermedi'))

    def robot_command(self, robot, command, data=''):
        self.call('robot_command', RobotCommand.Request(robot=robot, command=command, data=data))

    def edit_plan(self, command, data=''):
        """Yol planı komutu; cevaptaki güncel plan plan sinyaliyle geliyor."""
        client = self.clients['edit_plan']
        if not client.service_is_ready():
            self.result.emit(False, 'filo yöneticisine ulaşılamıyor')
            return
        future = client.call_async(EditPlan.Request(command=command, data=data))

        def done(f):
            r = f.result()
            if r is None:
                self.result.emit(False, 'servis cevap vermedi')
                return
            if command != 'get':
                self.result.emit(bool(r.ok), r.message)
            if r.plan_yaml:
                self.plan.emit(r.plan_yaml)
        future.add_done_callback(done)

    def watch_scans(self, names):
        """Filodaki her robotun lidarını dinle (algı katmanı için)."""
        for n in names:
            if n not in self.scan_subs:
                subs = [self.node.create_subscription(
                    LaserScan, f'/{n}/scan', lambda m, r=n: self.scans.__setitem__(r, m),
                    qos_profile_sensor_data)]
                for kind, topic in (('insan', 'people'), ('olası_insan', 'maybe'), ('engel', 'objects')):
                    subs.append(self.node.create_subscription(
                        PoseArray, f'/{n}/perception/{topic}',
                        lambda m, r=n, k=kind: self.detections.setdefault(r, {}).__setitem__(
                            k, [(p.position.x, p.position.y, p.position.z) for p in m.poses]), 5))
                self.scan_subs[n] = subs
        for gone in set(self.scan_subs) - set(names):
            for sub in self.scan_subs.pop(gone):
                self.node.destroy_subscription(sub)
            self.scans.pop(gone, None)
            self.detections.pop(gone, None)

    def on_people(self, msg):
        self.people_xy = [(p.position.x, p.position.y) for p in msg.poses]
        self.people.emit(self.people_xy, self.obstacles_xy)

    def on_obstacles(self, msg):
        self.obstacles_xy = [(p.position.x, p.position.y) for p in msg.poses]

    def add_task(self, pickup, dropoff, priority):
        self.call('add_task', AddTask.Request(pickup=pickup, dropoff=dropoff, priority=priority))

    def cancel_task(self, task_id):
        self.call('cancel_task', CancelTask.Request(task_id=task_id))

    def add_robot(self, name='', spawn_node=''):
        self.call('add_robot', AddRobot.Request(name=name, spawn_node=spawn_node))

    def remove_robot(self, name):
        self.call('remove_robot', RemoveRobot.Request(name=name))

    def send_robot(self, robot, node, action):
        self.call('send_robot', SendRobot.Request(robot=robot, node=node, action=action))

    def send_robot_to_point(self, robot, x, y, yaw=float('nan')):
        self.call('send_robot', SendRobot.Request(robot=robot, node='', x=x, y=y, yaw=yaw,
                                                  action=4))

    def set_manual(self, robot, enable):
        self.call('set_manual', SetManual.Request(robot=robot, enable=enable))

    def manual_cmd(self, robot, v, w):
        """Joystick komutu. Robot 0.5 s komut alamazsa kendiliğinden duruyor."""
        pub = self.manual_pubs.get(robot)
        if pub is None:
            pub = self.manual_pubs[robot] = self.node.create_publisher(
                Twist, f'/{robot}/fleet/manual_cmd', 10)
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        pub.publish(t)

    def mapping(self, command, robot, map_name=''):
        self.call('mapping', MappingCommand.Request(command=command, robot=robot, map_name=map_name))
        if command == 'start':
            self.watch_mapping(robot)

    def watch_mapping(self, robot):
        """Haritalama yapan robotun canlı haritasını ve SLAM pozunu dinle."""
        if robot in self.map_subs:
            return
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_subs[robot] = (
            self.node.create_subscription(OccupancyGrid, f'/{robot}/map',
                                          lambda m: self.live_map.emit(robot, m), qos),
            self.node.create_subscription(PoseWithCovarianceStamped, f'/{robot}/slam_pose',
                                          lambda m: self.slam_pose.emit(robot, m), 5))

    def shutdown(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()
