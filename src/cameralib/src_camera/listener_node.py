#Taken straight from realsense-ros-ros2-master file that is already in workspace but this is all that should be needed for project
#allows for easier changing and as well for me to make a new cleaner workspace for the project without having to copy all of realsense-ros-ros2-master into it.
#took out IMUcallback as that is not necassery for the project but it is hevaily notes if wanting to make robust for in indusrty use it should be used for determing camera tilts

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy import qos
from sensor_msgs.msg import Image as msg_Image
import numpy as np
import ctypes
import struct
import tf2_ros
from sensor_msgs.msg import PointCloud2 as msg_PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from sensor_msgs.msg import Imu as msg_Imu

#will just leave as is and only remove whats not needed
def pc2_to_xyzrgb(point):
    '''function to convert a point from a PointCloud2 message to x, y, z, r, g, b values'''
    point = list(point)
    # Thanks to Panos for his code used in this function.
    x, y, z = point[:3]
    rgb = point[3]

    # cast float32 to int so that bitwise operations are possible
    s = struct.pack('>f', rgb)
    i = struct.unpack('>l', s)[0]
    # you can get back the float value by the inverse operations
    #basically making 32 bit pack of the float and then unpacking it to an int so that we can do bitwise operations on it
    pack = ctypes.c_uint32(i).value
    r = (pack & 0x00FF0000) >> 16
    g = (pack & 0x0000FF00) >> 8
    b = (pack & 0x000000FF)
    return x, y, z, r, g, b

def image_msg_to_numpy(data):
    '''function to convert a ROS Image message to a numpy array'''
    fmtString = data.encoding
    if fmtString in ['mono8', '8UC1', 'bgr8', 'rgb8', 'bgra8', 'rgba8']:
        img = np.frombuffer(data.data, np.uint8)
    elif fmtString in ['mono16', '16UC1', '16SC1']:
        img = np.frombuffer(data.data, np.uint16)
    elif fmtString == '32FC1':
        img = np.frombuffer(data.data, np.float32)
    else:
        print('image format not supported:' + fmtString)
        return None

    depth = data.step / (data.width * img.dtype.itemsize)
    if depth > 1:
        img = img.reshape(data.height, data.width, int(depth))
    else:
        img = img.reshape(data.height, data.width)
    return img

#i need this to ihnerent node so it will actually make itself into a node and be able to use the rclpy.spin() function to keep it running and listening for messages on the topics that are being listened to. this will allow for the camera to be used in a more robust way and allow for the data to be collected and used in a more efficient way.
class Camerainteraction(Node):
    def __init__(self, params=None):
        super().__init__('lyrical_camera_listener')
        print('Camerainteraction node started')
        #apparently this allows for more functionality
        if params is None:
            params = {}
        self.result = None

        self.break_timeout = False
        self.timeout = params.get('timeout_secs', -1)
        self.time = params.get('time', None)
        self.node_name = params.get('node_name', 'rs2_listener')
        self.listener = None
        self.prev_msg_time = 0
        self.fout = None
        print ('connect to ROS with name: %s' % self.node_name)

        #very specific for what is being accessed as these are the ros topics sent by camera
        self.themes = {
            'depthStream': {
                'topic': '/camera/camera/depth/image_rect_raw',
                'callback': self.imageCallback,
                'msg_type': msg_Image
            },

            'colorStream': {
                'topic': '/camera/camera/color/image_raw',
                'callback': self.imageCallback,
                'msg_type': msg_Image
            },

            'pointscloud': {
                'topic': '/camera/camera/depth/color/points',
                'callback': self.pointscloudCallback,
                'msg_type': msg_PointCloud2
            },

            'alignedDepthInfra1': {
                'topic': '/camera/camera/aligned_depth_to_infra1/image_raw',
                'callback': self.imageCallback,
                'msg_type': msg_Image
            },

            'alignedDepthColor': {
                'topic': '/camera/camera/aligned_depth_to_color/image_raw',
                'callback': self.imageCallback,
                'msg_type': msg_Image
            },
        }
        #had to do this with dicts because imagecallback func was acting up during run time
        #need to integrate into functions some how to clean up code
        self.func_data = {}

        # creates dictionary to store data into during run time instead of doing a new one every imagecallback call which is what i was doing
        for theme_name in self.themes:
            self.func_data[theme_name] = {
                'avg': [],
                'ok_percent': [],
                'num_channels': [],
                'shape': [],
                'reported_size': []
            }

        # Set up ROS2 topic subscriptions for each camera data stream, enabling this node to receive and process messages from the camera.
        #instead of constantly calling the create_subscription function in the imagecallback function, which was causing issues with the node not being able to keep up with the data being published by the camera, this will allow for the node to be able to keep up with the data being published by the camera and not miss any messages. this will also allow for the node to be able to process the data being published by the camera in a more efficient way.
        self.camera_subscriptions = {}

        for theme_name, theme in self.themes.items():

            callback = theme['callback'](theme_name)
            pointcloud_callback = theme['callback'](theme_name) if theme_name == 'pointscloud' else None
            self.camera_subscriptions[theme_name] = self.create_subscription(
                theme['msg_type'],
                theme['topic'],
                callback,
                qos.qos_profile_sensor_data
            )

            self.get_logger().info(
                f"Subscribed to {theme_name}: {theme['topic']}"
            )
          
    def imageCallback(self, theme_name): #made into one code as depth and colour stream can be accessed via the same function and then just check the theme name to see which one is being used.
        '''gatheres both color and depth stream data and puts it into a dictionary for later use. can be accessed 
        in the main function by calling the wait_for_messages function and passing in the theme name as a list.'''
        def _imageColorCallback(data):
            self.prev_time = time.time()
            self.func_data[theme_name].setdefault('avg', [])
            self.func_data[theme_name].setdefault('ok_percent', [])
            self.func_data[theme_name].setdefault('num_channels', [])
            self.func_data[theme_name].setdefault('shape', [])
            self.func_data[theme_name].setdefault('reported_size', [])
            pyimg = image_msg_to_numpy(data)
            channels = pyimg.shape[2] if len(pyimg.shape) > 2 else 1
            ok_number = (pyimg != 0).sum()
            #added in image collecter and time collecters to current dictionary for later use in the main function. this will allow for the image to be accessed and used in the main function as well as the time it was collected.
            self.func_data[theme_name]['latest_image'] = pyimg
            self.func_data[theme_name]['latest_image_time'] = data.header.stamp.sec + 1e-9 * data.header.stamp.nanosec

            self.func_data[theme_name]['avg'].append(pyimg.sum() / ok_number)
            self.func_data[theme_name]['ok_percent'].append(float(ok_number) / (pyimg.shape[0] * pyimg.shape[1]) / channels)
            self.func_data[theme_name]['num_channels'].append(channels)
            self.func_data[theme_name]['shape'].append(pyimg.shape)
            self.func_data[theme_name]['reported_size'].append((data.width, data.height, data.step))
        return _imageColorCallback


    def pointscloudCallback(self, theme_name):
        '''gathers the 3d point collection of what the camera sees. basically just 
        creates a 3d map of what it sees'''
        def _pointscloudCallback(data):
            self.prev_time = time.time()
            print ('Got pointcloud: %d, %d' % (data.width, data.height))
            self.func_data[theme_name].setdefault('frame_counter', 0)
            self.func_data[theme_name].setdefault('avg', [])
            self.func_data[theme_name].setdefault('size', [])
            self.func_data[theme_name].setdefault('width', [])
            self.func_data[theme_name].setdefault('height', [])
            # until parsing pointcloud is done in real time, I'll use only the first frame.
            self.func_data[theme_name]['frame_counter'] += 1

            if self.func_data[theme_name]['frame_counter'] == 1:
                # Known issue - 1st pointcloud published has invalid texture. Skip 1st frame.
                return

            try:
                points = np.array([pc2_to_xyzrgb(pp) for pp in pc2.read_points(data, skip_nans=True, field_names=("x", "y", "z", "rgb")) if pp[0] > 0])
            except Exception as e:
                print(e)
                return
            self.func_data[theme_name]['latest_pointcloud'] = points
            self.func_data[theme_name]['avg'].append(points.mean(0)) #possibly useless
            self.func_data[theme_name]['size'].append(len(points))
            self.func_data[theme_name]['width'].append(data.width)
            self.func_data[theme_name]['height'].append(data.height)
        return _pointscloudCallback

    def wait_for_message(self, params, msg_type=msg_Image):#use when first setting up initilisation of the camera and want to wait for a message to be published on a topic before continuing with the rest of the code. this is useful for making sure that the camera is publishing data before trying to use it.
        topic = params['topic']
        print ('connect to ROS with name: %s' % self.node_name)
        rclpy.init()
        node = Node(self.node_name)

        node.get_logger().info('Subscribing on topic: %s' % topic)
        sub = node.create_subscription(msg_type, topic, self.callback, qos.qos_profile_sensor_data)

        self.prev_time = time.time()
        break_timeout = False
        while not any([(not rclpy.ok()), break_timeout, self.result]):
            rclpy.spin_once(node)
            if self.timeout > 0 and time.time() - self.prev_time > self.timeout:
                break_timeout = True
                node.destroy_subscription(sub)

        return self.result

    def callback(self, data):#possibly useless as wait for message only uses this and its giving timestamp of the message and not the actual data. so this function is not really doing anything useful right now.
        msg_time = data.header.stamp.sec + 1e-9 * data.header.stamp.nanosec

        if (self.prev_msg_time > msg_time):
            print('Out of order: %.9f > %.9f' % (self.prev_msg_time, msg_time))
        if type(data) == msg_Imu:
            col_w = 20
            accel = data.linear_acceleration
            gyro = data.angular_velocity
            line = ('\n{:<%d.6f}{:<%d.4f}{:<%d.4f}{:<%d.4f}{:<%d.4f}{:<%d.4f}{:<%d.4f}' % (col_w, col_w, col_w, col_w, col_w, col_w, col_w)).format(msg_time, accel.x, accel.y, accel.z, gyro.x, gyro.y, gyro.z)
            sys.stdout.write(line)
            if self.fout:
                self.fout.write(line)

        self.prev_msg_time = msg_time
        self.prev_msg_data = data

        self.prev_time = time.time()
        if ((not self.time) or (data.header.stamp.sec == self.time['secs'] and data.header.stamp.nanosec == self.time['nsecs'])):
            self.result = data
    # just so i can actually access this dict because my numpty brain forgot this was needed for about 4 hours
    def get_latest_image(self, theme_name):
        return self.func_data.get(
            theme_name, {}
        ).get('latest_image')

def main():
    # Launch the node directly when no topic argument is supplied.
    if len(sys.argv) < 2:
        rclpy.init()
        msg_retriever = Camerainteraction()
        try:
            rclpy.spin(msg_retriever)
        except KeyboardInterrupt:
            pass
        finally:
            msg_retriever.destroy_node()
            rclpy.shutdown()
        return

    #command line interface
    if '--help' in sys.argv or '/?' in sys.argv:
        print ('USAGE:')
        print ('------')
        print ('rs2_listener.py <topic | theme> [Options]')
        print ('example: rs2_listener.py /camera/color/image_raw --time 1532423022.044515610 --timeout 3')
        print ('example: rs2_listener.py pointscloud')
        print ('')
        print ('Application subscribes on <topic>, wait for the first message matching [Options].')
        print ('When found, prints the timestamp.')
        print
        print ('[Options:]')
        print ('-s <sequential number>')
        print ('--time <secs.nsecs>')
        print ('--timeout <secs>')
        print ('--filename <filename> : write output to file')
        exit(-1)

    # wanted_topic = '/device_0/sensor_0/Depth_0/image/data'
    # wanted_seq = 58250

    wanted_topic = sys.argv[1]
    msg_params = {}
    if 'points' in wanted_topic:
        msg_type = msg_PointCloud2
    elif ('imu' in wanted_topic) or ('gyro' in wanted_topic) or ('accel' in wanted_topic):
        msg_type = msg_Imu
    elif 'theora' in wanted_topic:
        try:
            msg_type = msg_theora
        except NameError as e:
            print ('theora_image_transport is not installed. \nType "sudo apt-get install ros-kinetic-theora-image-transport" to enable registering on messages of type theora.')
            raise
    else:
        msg_type = msg_Image

    for idx in range(2, len(sys.argv)):
        if sys.argv[idx] == '--time':
            msg_params['time'] = dict(zip(['secs', 'nsecs'], [int(part) for part in sys.argv[idx + 1].split('.')]))
        if sys.argv[idx] == '--timeout':
            msg_params['timeout_secs'] = int(sys.argv[idx + 1])
        if sys.argv[idx] == '--filename':
            msg_params['filename'] = sys.argv[idx+1]

    msg_retriever = Camerainteraction(msg_params)
    if '/' in wanted_topic:
        msg_params.setdefault('topic', wanted_topic)
        res = msg_retriever.wait_for_message(msg_params, msg_type)
        print('Got message: %s' % res.header)
    else:
        themes = [wanted_topic]
        res = msg_retriever.wait_for_messages(themes)
        print (res)


if __name__ == '__main__':
    main()

