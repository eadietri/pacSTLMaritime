import enum
import numpy as np
import nav_msgs.msg
import geometry_msgs.msg
import tf_transformations as tft

class VesselFootprint(enum.Enum):
    V = 0
    D = 1

    def dimensions(self):
        if self == VesselFootprint.V:
            return (1.0, 0.3)  # length, width
        else:
            return (2.78, 0.440)  # length, width

    def get_polygon(self):
        length, width = self.dimensions()
        half_length = length / 2.0
        half_width = width / 2.0
        return np.array([
            [half_length, half_width],
            [half_length, -half_width],
            [-half_length, -half_width],
            [-half_length, half_width]
        ])


class CollisionDetection:

    @staticmethod
    def check_collision(polygon1, polygon2):
        from shapely.geometry import Polygon
        poly1 = Polygon(polygon1)
        poly2 = Polygon(polygon2)
        return poly1.intersects(poly2)

    @staticmethod
    def vessel_collision(vessel1_type: VesselFootprint, vessel1_odom: nav_msgs.msg.Odometry,
                         vessel2_type: VesselFootprint, vessel2_odom: nav_msgs.msg.Odometry) -> bool:
        poly1 = CollisionDetection.transform_polygon(vessel1_type.get_polygon(), vessel1_odom.pose.pose)
        poly2 = CollisionDetection.transform_polygon(vessel2_type.get_polygon(), vessel2_odom.pose.pose)
        return CollisionDetection.check_collision(poly1, poly2)

    @staticmethod
    def transform_polygon(polygon, pose: geometry_msgs.msg.Pose):
        translation = np.array([pose.position.x, pose.position.y])
        orientation = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        rotation_matrix = tft.quaternion_matrix(orientation)[:2, :2]
        transformed_polygon = np.dot(polygon, rotation_matrix.T) + translation
        return transformed_polygon


if __name__ == "__main__":
    # Example usage
    vessel1_type = VesselFootprint.V
    vessel1_odom = nav_msgs.msg.Odometry()
    vessel1_odom.pose.pose.position.x = 0.0
    vessel1_odom.pose.pose.position.y = 0.0
    vessel1_yaw = np.deg2rad(0)  # No rotation
    vessel1_quat = tft.quaternion_from_euler(0, 0, vessel1_yaw)
    vessel1_odom.pose.pose.orientation.x = vessel1_quat[0]
    vessel1_odom.pose.pose.orientation.y = vessel1_quat[1]
    vessel1_odom.pose.pose.orientation.z = vessel1_quat[2]
    vessel1_odom.pose.pose.orientation.w = vessel1_quat[3]

    vessel2_type = VesselFootprint.D
    vessel2_odom = nav_msgs.msg.Odometry()
    vessel2_odom.pose.pose.position.x = 1.9
    vessel2_odom.pose.pose.position.y = 0.9
    vessel2_yaw = np.deg2rad(45)  # 45 degrees rotation
    vessel2_quat = tft.quaternion_from_euler(0, 0, vessel2_yaw)
    vessel2_odom.pose.pose.orientation.x = vessel2_quat[0]
    vessel2_odom.pose.pose.orientation.y = vessel2_quat[1]
    vessel2_odom.pose.pose.orientation.z = vessel2_quat[2]
    vessel2_odom.pose.pose.orientation.w = vessel2_quat[3]

    collision = CollisionDetection.vessel_collision(vessel1_type, vessel1_odom, vessel2_type, vessel2_odom)
    print(f"Collision detected: {collision}")

    import matplotlib.pyplot as plt
    poly1 = CollisionDetection.transform_polygon(vessel1_type.get_polygon(), vessel1_odom.pose.pose)
    poly2 = CollisionDetection.transform_polygon(vessel2_type.get_polygon(), vessel2_odom.pose.pose)
    plt.fill(*zip(*poly1), alpha=0.5, label='Vessel 1')
    plt.fill(*zip(*poly2), alpha=0.5, label='Vessel 2')
    plt.axis('equal')
    plt.legend()
    plt.show()