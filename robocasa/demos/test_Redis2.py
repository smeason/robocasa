import time
import pickle
import redis
import numpy as np


class TaskCoordinator:
    def __init__(self):
        # Connect to local Redis instance
        self.r = redis.Redis(host='localhost', port=6379, db=0)
        self.pubsub = self.r.pubsub()
        
        # Subscribe to the response channel
        self.pubsub.subscribe('placement_results')
        print("Main Program: Connected to Redis. Waiting for worker...")

    def send_point_cloud(self, pcd_array, rack_name, obj_type):
        """Serializes and sends data to the worker environment"""
        data_packet = {
            'pcd': pcd_array,
            'rack': rack_name,
            'object_type': obj_type
        }
        # Serialize dictionary to bytes
        serialized_data = pickle.dumps(data_packet)
        
        print(f"Main: Sending point cloud for {obj_type}...")
        self.r.publish('point_clouds', serialized_data)

    def wait_for_placement(self, timeout=10):
        """Blocks until a result is received on the response channel"""
        start_time = time.time()
        while (time.time() - start_time) < timeout:
            message = self.pubsub.get_message(ignore_subscribe_messages=True)
            if message:
                # Deserialize the result
                result = pickle.loads(message['data'])
                return result
            time.sleep(0.01) # Small sleep to prevent high CPU usage
        
        print('Timeout')
        return None

if __name__ == "__main__":
    # source C:/Users/samso/miniconda3/Scripts/activate robocasa
    # Arguments
    # setup redis
    coordinator = TaskCoordinator()

    point_cloud = np.zeros((10, 6))
    coordinator.send_point_cloud(point_cloud, "bot", "large_plate")