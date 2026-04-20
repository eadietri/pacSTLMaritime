import numpy as np

DT_SIM = 0.5

def step_mock_sim(waypoints, ros_dict):

    # moch step ego
    current_wp = waypoints[0]

    #normal heading vec toward wp
    heading_vec = (current_wp - np.array([ros_dict['ego']["p_x"], ros_dict['ego']["p_y"]]))/ np.linalg.norm(current_wp - np.array([ros_dict['ego']["p_x"], ros_dict['ego']["p_y"]]))
    distance_movement_ego = DT_SIM * heading_vec* np.linalg.norm(
        np.array([ros_dict['ego']["v_x"], ros_dict['ego']["v_y"]]))


    ros_dict['ego']['p_x'] += distance_movement_ego[0]
    ros_dict['ego']['p_y'] += distance_movement_ego[1]
    ros_dict['ego']['psi'] = np.arctan2(heading_vec[1], heading_vec[0])

    done = False
    delta_wp = np.linalg.norm(current_wp - np.array([ros_dict['ego']["p_x"], ros_dict['ego']["p_y"]]))

    if delta_wp < 0.1:
        if len(waypoints) == 1:
            done = True
        else:
            waypoints = waypoints[1:]


    # mock step other
    distance_movement_other = DT_SIM * np.array([np.cos(ros_dict['other']["psi"]), np.sin(ros_dict['other']["psi"])]) * np.linalg.norm(np.array([ros_dict['other']["v_x"], ros_dict['other']["v_y"] ]))

    ros_dict['other']['p_x'] += distance_movement_other[0]
    ros_dict['other']['p_y'] += distance_movement_other[1]
    ros_dict["time_stamp"] += DT_SIM


    return done, waypoints, ros_dict