import rclpy 
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped

class ForceController(Node):
    def __init__(self, params=None):
        super().__init__('force_controller')
        self.subscription = self.create_subscription(
            WrenchStamped,
            '/force_torque_sensor_broadcaster/wrench',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.vals = {'force_x': 0.0, 'force_y': 0.0, 'force_z': 0.0,
                     'torque_x': 0.0, 'torque_y': 0.0, 'torque_z': 0.0}

    def listener_callback(self, msg):
        '''callback assigning variables of force and torque values to forcecontrollers dictionary
        this does take forces as negatives so take into account for calulations and path planning'''
        self.vals['force_x'] = msg.wrench.force.x
        self.vals['force_y'] = msg.wrench.force.y
        self.vals['force_z'] = msg.wrench.force.z
        self.vals['torque_x'] = msg.wrench.torque.x
        self.vals['torque_y'] = msg.wrench.torque.y
        self.vals['torque_z'] = msg.wrench.torque.z

    def val_filter(self, threshold=0.1):
        '''an attempt at filtering but need to add averaging '''
        for key in self.vals:
            if abs(self.vals[key]) < threshold:
                self.vals[key] = 0.0
             
    def get_force_torque_values(self):
        '''dict getter'''
        return self.vals

rclpy.init(args = None)
node = ForceController()
try:
    #need to have this whil loop other wise the code just stays in rclyp.spin_once
    while rclpy.ok():

        # Process incoming ROS messages
        rclpy.spin_once(node, timeout_sec=0.2)
        #decent threshold for filtering out noise but still keeping the actual forces and torques
        #only in z domain though but currently only give a shit about z anyway
        node.val_filter(threshold=0.2)
        # Access the class dictionary
        force_values = node.get_force_torque_values()

        print(
            f"Force: X={force_values['force_x']:.2f}, "
            f"Y={force_values['force_y']:.2f}, "
            f"Z={force_values['force_z']:.2f} N"
        )
except KeyboardInterrupt:
    pass
finally:
    rclpy.shutdown()