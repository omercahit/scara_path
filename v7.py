import cv2
import numpy as np
import csv
import os
import itertools
import kinematic_solver

def interpolate_points(path):
    # verilen listede 5 mm'den fazla olan uzaklıklarda araya doğrusal
    # interpolasyon yöntemiyle nokla eklenir
    new_path = [path[0]]
    for i in range(len(path) - 1):
        start = np.array(path[i])
        end = np.array(path[i + 1])
        distance = np.linalg.norm(end - start)
        if distance >= 1:
            num_points = int(distance // 5)
            for j in range(1, num_points + 1):
                new_point = ((start*(num_points - j + 1) + end*j) / (num_points + 1)).astype(int).tolist()
                new_path.append(list(new_point))
        new_path.append(path[i + 1])
    return new_path

def interpolate_line(points, num_points):
    """
    2D noktaları içeren bir listeyi alır ve belirtilen
    toplam sayıda nokta olacak şekilde doğrusal interpolasyon yapar.

    Args:
        points (list of tuple): [(x1, y1), (x2, y2), ...]
        num_points (int): Hedef toplam nokta sayısı (interpolate edilmiş dahil)

    Returns:
        list of tuple: Yeni noktaların listesi
    """

    points = [sublist[:2] for sublist in points]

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
        new_points.append(list(interp_point))

    new_points=[[x,y,0] for x,y in new_points]

    new_points[0][-1] = 1
    new_points[-1][-1] = 2 

    return new_points

def image_to_robot_path(image, segmented=False):
    # çıkış noktalarında state 2, giriş noktalarında 1 olarak seçilmiştir.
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
        all_points.extend(contour[:, 0, :].tolist())

    all_points=[[x,y,0] for x,y in all_points]

    all_points[0][-1] = 1
    all_points[-1][-1] = 2 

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

    # Segmentlerin smooth hale getirilmesi
    for i in range(0,len(robot1_path)):
        robot1_path[i][:-1] = interpolate_points(robot1_path[i][:-1])

    for i in range(0,len(robot2_path)):
        robot2_path[i][:-1] = interpolate_points(robot2_path[i][:-1])

    # Segment uzunluklarının birbirine eşitlenmesi
    for i in range(0,4):
        if len(robot1_path[i]) > len(robot2_path[i]):
            robot2_path[i] = interpolate_line(robot2_path[i],len(robot1_path[i]))
        if len(robot2_path[i]) > len(robot1_path[i]):
            robot1_path[i] = interpolate_line(robot1_path[i],len(robot2_path[i]))


    # Segmentler arası geçişlerin interpolasyon ile oluşturulması
    
    # Çıkış ve giriş arası noktalar seçilir
    list_to_interpolate_robot1 = [[robot1_path[0][-1][:-1], robot1_path[1][0][:-1]],
                                  [robot1_path[1][-1][:-1], robot1_path[2][0][:-1]],
                                  [robot1_path[2][-1][:-1], robot1_path[3][0][:-1]]]
    
    list_to_interpolate_robot2 = [[robot2_path[0][-1][:-1], robot2_path[1][0][:-1]],
                                  [robot2_path[1][-1][:-1], robot2_path[2][0][:-1]],
                                  [robot2_path[2][-1][:-1], robot2_path[3][0][:-1]]]

    # Bu noktaların arası doldurulur ve başlangıç için verilen noktalar silinir
    gap_list1 = [interpolate_points(gap) for gap in list_to_interpolate_robot1]
    for gap in gap_list1:
        gap.pop(0)
        gap.pop(-1)
        for point in gap:
            point = point.insert(2,0)

    gap_list2 = [interpolate_points(gap) for gap in list_to_interpolate_robot2]
    for gap in gap_list2:
        gap.pop(0)
        gap.pop(-1)
        for point in gap:
            point = point.insert(2,0)

    # Segmentler arası boşlukların boyutunun interpolasyonla eşitlenmesi
    for i in range(0,3):
        if len(gap_list1[i]) > len(gap_list2[i]):
            gap_list2[i] = interpolate_line(gap_list2[i],len(gap_list1[i]))
        if len(gap_list2[i]) > len(gap_list1[i]):
            gap_list1[i] = interpolate_line(gap_list1[i],len(gap_list2[i]))

    # Eşit uzunluklu boşlukların segmentler arasına geri eklenmesi
    robot1_path.insert(1, gap_list1[0])
    robot1_path.insert(3, gap_list1[1])
    robot1_path.insert(5, gap_list1[2])

    robot2_path.insert(1, gap_list2[0])
    robot2_path.insert(3, gap_list2[1])
    robot2_path.insert(5, gap_list2[2])

    robot1_path = list(itertools.chain(*robot1_path)) # flatten tarzı bir işlem
    robot2_path = list(itertools.chain(*robot2_path))

    print("boyut:", len(robot1_path), len(robot2_path))

    #print(len(robot1_path),len(robot2_path))

    #robot1_path, robot2_path = interpolate_points(robot1_path), interpolate_points(robot2_path)

    #print(paths)
    return robot1_path, robot2_path

def display_paths(image, robot1_path, robot2_path):
    image = 255 * np.ones(image.shape, dtype=np.uint8)

    height,width,_ = image.shape
    slice_x, slice_y = height//2, width//4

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
            cv2.line(image,(start_y,start_x),(start_y,end_x), (255, 0, 0), 1)
            cv2.line(image,(start_y,start_x),(end_y,start_x), (255, 0, 0), 1)


    if image is None:
        raise ValueError('Image could not be loaded.')
    
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    video = cv2.VideoWriter("video.mp4", fourcc, 30, (int(841*0.8), int(594*0.8)))

    max_steps = max(len(robot1_path), len(robot2_path))
    image_copy = image.copy()
    for step in range(max_steps):
        
        if step < len(robot1_path) - 1:
            cv2.line(image_copy, tuple((int(robot1_path[step][0]),int(robot1_path[step][1]))),
                     tuple((int(robot1_path[step + 1][0]),int(robot1_path[step + 1][1]))),
                     (0, 0, 255), 1)
        if step < len(robot2_path) - 1:
            cv2.line(image_copy, tuple((int(robot2_path[step][0]),int(robot2_path[step][1]))),
                     tuple((int(robot2_path[step + 1][0]),int(robot2_path[step + 1][1]))),
                     (0, 255, 0), 1)
        
        cv2.imshow('Robot Drawing', image_copy)
        video.write(image_copy)
        cv2.waitKey(1)
    cv2.imwrite("path_img.png",image_copy)
    cv2.destroyAllWindows()
    video.release()


def compute_trajectory(left_path, right_path, speed, left_filename, right_filename):
    
    left_trajectory = []
    right_trajectory = []

    for i in range(0,len(left_path)):
        left_path[i][0],left_path[i][1] = left_path[i][0]+270+100, - left_path[i][1]+297*0.8-20

    for i in range(0,len(right_path)):
        right_path[i][0],right_path[i][1] = -(right_path[i][0] - (1381*0.8)+135-55),(right_path[i][1] - 297*0.8)
    
    right_trajectory = right_path
    left_trajectory = left_path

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
    image = cv2.imread('grass.png')

    speed = 700  # mm/s
    collision_threshold = 0  # mm

    image = cv2.resize(image, (int(841*0.8),int(594*0.8)),
                       interpolation=cv2.INTER_CUBIC)
    
    #robot1_path, robot2_path = image_to_robot_path(image)
    robot1_path, robot2_path = segmented_paths(image)
    display_paths(image, robot1_path, robot2_path)

    left, right = compute_trajectory(robot1_path, robot2_path, speed, 
                   "left_robot_trajectory.csv", "right_robot_trajectory.csv")
    
    kinematic_solver.create_trajectories(left, right)