import cv2
import numpy as np
import csv
import os
import itertools
import kinematic_solver

def interpolate_points(path):
    new_path = [path[0]]
    for i in range(len(path) - 1):
        start = np.array(path[i])
        end = np.array(path[i + 1])
        distance = np.linalg.norm(end - start)
        if distance >= 5:
            num_points = int(distance // 5)
            for j in range(1, num_points + 1):
                new_point = ((start * (num_points - j + 1) + end * j) / (num_points + 1)).astype(int).tolist()
                new_path.append(list(new_point))
        new_path.append(path[i + 1])
    return new_path

def interpolate_line(points, num_points):
    """
    2D noktaları içeren bir listeyi alır ve belirtilen toplam sayıda nokta olacak şekilde doğrusal interpolasyon yapar.

    Args:
        points (list of tuple): [(x1, y1), (x2, y2), ...]
        num_points (int): Hedef toplam nokta sayısı (interpolate edilmiş dahil)

    Returns:
        list of tuple: Yeni noktaların listesi
    """
    if len(points) < 2:
        raise ValueError("En az iki nokta olmalı.")
    
    # Noktaları numpy array'e çevir
    points = np.array(points)

    # Her segmentin uzunluğunu hesapla
    segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    total_length = np.sum(segment_lengths)

    # Her bir segment için kaç nokta düşeceğini belirle
    cumulative_lengths = np.insert(np.cumsum(segment_lengths), 0, 0)
    distances = np.linspace(0, total_length, num_points)

    new_points = []
    seg_idx = 0

    for d in distances:
        # Doğru segmenti bul
        while seg_idx < len(segment_lengths) - 1 and d > cumulative_lengths[seg_idx + 1]:
            seg_idx += 1
        
        # Bu segment içindeki göreli konum
        t = (d - cumulative_lengths[seg_idx]) / segment_lengths[seg_idx]
        p1 = points[seg_idx]
        p2 = points[seg_idx + 1]
        interp_point = (1 - t) * p1 + t * p2
        new_points.append(interp_point)

    return new_points

def image_to_robot_path(image, segmented=False):
    if image is None:
        raise ValueError('Image could not be loaded.')

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blurred, 50, 150)
    contours, _ = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

    all_points = []
    """for contour in contours:
        interpolated = interpolate_points(contour[:, 0, :].tolist())
        all_points.extend(interpolated)"""
    
    for contour in contours:
        #interpolated = interpolate_points(contour[:, 0, :].tolist())
        all_points.extend(contour[:, 0, :].tolist())

    all_points=[[x,y,0] for x,y in all_points]

    all_points[-1][-1] = 1 

    if not segmented:
        all_points = interpolate_points(all_points)    
        total_length = len(all_points)
        mid_index = total_length // 2
        robot1_path = all_points[:mid_index]
        robot2_path = all_points[mid_index:]

        return robot1_path, robot2_path
    
    if segmented:
        return all_points

def segmented_paths(image):
    height,width,_ = image.shape
    #print(height,width)
    slice_x, slice_y = height//2, width//4
    #print(slice_x,slice_y)
    images = []
    paths = []

    # Görüntüyü 8 eş parçaya bölme
    for i in range(0,2):
        for j in range(0,4):
            start_x = slice_x*i
            start_y = slice_y*j
            end_x = slice_x*(i+1)
            end_y = slice_y*(j+1)
            if slice_x*(i+1) > height:
                end_x = height
            if slice_y*(j+1) > width:
                end_y = width
            image_part = image[start_x:end_x,start_y:end_y]

            images.append(image_part)
            path = image_to_robot_path(image_part, segmented=True)
            # yerlerine öteleme
            path = [[y + start_y, x + start_x, z] for y, x, z in path]
            paths.append(path)

            
    # Sol ve sağ robotlara segmentleri atama
    #robot1_path = [paths[i] for i in [0,5,2,7]]    
    #robot2_path = [paths[i] for i in [6,3,4,1]]

    robot1_path = [paths[i] for i in [6,5,1,4]]    
    robot2_path = [paths[i] for i in [0,3,7,2]]

    #print([len(paths[i]) for i in [0,5,2,7]])
    #print([len(paths[i]) for i in [6,3,4,1]])

    for i in range(0,4):
        if len(robot1_path[i]) > len(robot2_path[i]):
            robot2_path[i] = interpolate_line(robot2_path[i],len(robot1_path[i]))
        if len(robot2_path[i]) > len(robot1_path[i]):
            robot1_path[i] = interpolate_line(robot1_path[i],len(robot2_path[i]))
        print(len(robot1_path[i]),len(robot2_path[i]))
        

    robot1_path = list(itertools.chain(*robot1_path)) # flatten tarzı bir işlem
    robot2_path = list(itertools.chain(*robot2_path))

    print(len(robot1_path),len(robot2_path))

    #robot1_path, robot2_path = interpolate_points(robot1_path), interpolate_points(robot2_path)

    #print(paths)
    return robot1_path, robot2_path

def display_paths(image, robot1_path, robot2_path):
    #robot1_path
    image = 255 * np.ones(image.shape, dtype=np.uint8)
    if image is None:
        raise ValueError('Image could not be loaded.')
    
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    video = cv2.VideoWriter("video.mp4", fourcc, 30, (int(841*0.8), int(594*0.8)))

    max_steps = max(len(robot1_path), len(robot2_path))
    image_copy = image.copy()
    for step in range(max_steps):
        
        if step < len(robot1_path) - 1:
            cv2.line(image_copy, tuple(robot1_path[step][:-1]), tuple(robot1_path[step + 1][:-1]), (0, 0, 255), 1)
        if step < len(robot2_path) - 1:
            cv2.line(image_copy, tuple(robot2_path[step][:-1]), tuple(robot2_path[step + 1][:-1]), (0, 255, 0), 1)
        
        cv2.imshow('Robot Drawing', image_copy)
        video.write(image_copy)
        cv2.waitKey(5)
    cv2.imwrite("path_img.png",image_copy)
    cv2.destroyAllWindows()
    video.release()


def compute_trajectory(left_path, right_path, speed, left_filename, right_filename):
    
    left_trajectory = []
    right_trajectory = []
    trajectory = []

    left_time = 0.0
    right_time = 0.0

    waiting_left = False
    waiting_right = False
    freeze_left = None
    freeze_right = None

    index_left = 0
    index_right = 0

    len_left = len(left_path)
    len_right = len(right_path)

    for i in range(0,len(left_path)):
        #left_path[i][0],left_path[i][1] = (left_path[i][0] + 270 + (841/2)*0.8),-(left_path[i][1] - 297*0.8)
        #left_path[i][0],left_path[i][1] = left_path[i][0]+370, - left_path[i][1]+297
        left_path[i][0],left_path[i][1] = left_path[i][0]+270+100, - left_path[i][1]+297*0.8-20

    for i in range(0,len(right_path)):
        right_path[i][0],right_path[i][1] = -(right_path[i][0] - (1381*0.8)+135-55),(right_path[i][1] - 297*0.8)
        #right_path[i][0],right_path[i][1] = - (right_path[i][0] - 1021),right_path[i][1] - 297

    #print(len(left_path),len(right_path))
    #################################################

    """while index_left < len_left or index_right < len_right:
        if waiting_left:
            if index_right < len_right:
                current_right = right_path[index_right]
                state_right = current_right[2]
                left_trajectory.append(freeze_left)
                right_trajectory.append(current_right)
                index_right += 1
                if state_right == 1:
                    waiting_left = False
            else:
                # right_path tamamlandı ama left_path bekliyor
                break
            continue

        if waiting_right:
            if index_left < len_left:
                current_left = left_path[index_left]
                state_left = current_left[2]
                left_trajectory.append(current_left)
                right_trajectory.append(freeze_right)
                index_left += 1
                if state_left == 1:
                    waiting_right = False
            else:
                # left_path tamamlandı ama right_path bekliyor
                break
            continue

        if index_left < len_left:
            current_left = left_path[index_left]
            state_left = current_left[2]
        else:
            current_left = left_path[-1]
            state_left = current_left[2]

        if index_right < len_right:
            current_right = right_path[index_right]
            state_right = current_right[2]
        else:
            current_right = right_path[-1]
            state_right = current_right[2]

        if state_left == 1 and state_right == 0 and not waiting_left:
            waiting_left = True
            freeze_left = current_left
            continue

        if state_right == 1 and state_left == 0 and not waiting_right:
            waiting_right = True
            freeze_right = current_right
            continue

        left_trajectory.append(current_left)
        right_trajectory.append(current_right)

        if index_left < len_left:
            index_left += 1
        if index_right < len_right:
            index_right += 1

    # Geriye kalanları ekle (eşit uzunlukta bitmemişse)
    while index_left < len_left:
        left_trajectory.append(left_path[index_left])
        right_trajectory.append(right_path[-1])
        index_left += 1

    while index_right < len_right:
        right_trajectory.append(right_path[index_right])
        left_trajectory.append(left_path[-1])
        index_right += 1"""


    #################################################
    for i in range(max(len(left_path), len(right_path))):
        
        if i < len(left_path):
            prev_left = np.array(left_path[i - 1]) if i > 0 else np.array(left_path[i])
            curr_left = np.array(left_path[i])
            left_dist = np.linalg.norm(curr_left[:-1] - prev_left[:-1])
            left_time += left_dist / speed
            left_trajectory.append([curr_left[0], curr_left[1], left_path[i][-1]])
            trajectory.append([curr_left[0], curr_left[1],'left'])

        #if i < len(right_path):
            prev_right = np.array(right_path[i - 1]) if i > 0 else np.array(right_path[i])
            curr_right = np.array(right_path[i])
            right_dist = np.linalg.norm(curr_right[:-1] - prev_right[:-1])
            right_time += right_dist / speed
            right_trajectory.append([curr_right[0], curr_right[1], right_path[i][-1]])
            trajectory.append([curr_right[0], curr_right[1],'right'])

        # Çarpışma kontrolü
        if i < len(left_trajectory) and i < len(right_trajectory):
            left_pos = np.array(left_trajectory[-1][:-1])
            right_pos = np.array(right_trajectory[-1][:-1])
            distance = np.linalg.norm(left_pos - right_pos)

            if distance <= collision_threshold:
                print("collision")
                if left_time < right_time:
                    left_time = right_time + (collision_threshold / speed)
                else:
                    right_time = left_time + (collision_threshold / speed)

                left_trajectory[-1][0] = left_time
                right_trajectory[-1][0] = right_time

    save_trajectory(left_filename, left_trajectory)
    save_trajectory(right_filename, right_trajectory)

    return left_trajectory, right_trajectory


def save_trajectory(filename, trajectory):
    with open(filename, 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Time (s)", "X (mm)", "Y (mm)",'Robot'])
        writer.writerows(trajectory)

    print(f"Trajectory saved to {filename}")



if __name__ == "__main__":
    image = cv2.imread('altinay.png')

    speed = 700  # mm/s
    collision_threshold = 0  # mm

    image = cv2.resize(image, (int(841*0.8),int(594*0.8)),
                       interpolation=cv2.INTER_CUBIC)
    
    #robot1_path, robot2_path = image_to_robot_path(image)
    robot1_path, robot2_path = segmented_paths(image)
    #display_paths(image, robot1_path, robot2_path)

    left, right = compute_trajectory(robot1_path, robot2_path, speed, 
                   "left_robot_trajectory.csv", "right_robot_trajectory.csv")
    
    kinematic_solver.create_trajectories(left, right)

    