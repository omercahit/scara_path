import numpy as np
import csv

# Ters kinematik fonksiyonu
def inverse_kinematics2(x, y):
    # SCARA robot kol uzunlukları (metre cinsinden)
    L1 = 0.5
    L2 = 0.5

    cos_theta2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(cos_theta2) > 1:
        raise ValueError(f"Hedef pozisyon ({x}, {y}) erişilemez!")

    sin_theta2 = np.sqrt(1 - cos_theta2**2)
    theta2 = np.arctan2(sin_theta2, cos_theta2)
    
    k1 = L1 + L2 * np.cos(theta2)
    k2 = L2 * np.sin(theta2)
    theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)
    
    return theta1, theta2

def inverse_kinematics(x, y, elbow_up=False):
    """
    SCARA robot için ters kinematik hesaplaması.

    Args:
        x (float): Hedef x koordinatı (metre)
        y (float): Hedef y koordinatı (metre)
        elbow_up (bool): True ise elbow-up, False ise elbow-down çözümü döner.

    Returns:
        tuple: (theta1, theta2) radyan cinsinden
    """
    L1 = 0.5  # İlk kol uzunluğu
    L2 = 0.5  # İkinci kol uzunluğu

    r_squared = x**2 + y**2
    cos_theta2 = (r_squared - L1**2 - L2**2) / (2 * L1 * L2)

    """if abs(cos_theta2) > 1:
        raise ValueError(f"Hedef pozisyon ({x:.2f}, {y:.2f}) erişilemez!")"""

    sin_theta2 = np.sqrt(1 - cos_theta2**2)
    if elbow_up:
        sin_theta2 = -sin_theta2

    theta2 = np.arctan2(sin_theta2, cos_theta2)

    k1 = L1 + L2 * np.cos(theta2)
    k2 = L2 * np.sin(theta2)
    theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)

    return theta1, theta2


def solver_from_list(input):
    trajectory_data = []
    pen = []
    counter=0
    for row in input:
        x, y, z = map(float, row)  # Satırdaki x, y değerlerini float'a 
        eos = row[-1]  
        z = int(z)
        try:
            theta1, theta2 = inverse_kinematics(x/1000, y/1000)
            trajectory_data.append([theta1, theta2])
            pen.append(z)
        except ValueError as e:
            print(e)  # Erişilemeyen noktaları bildir
    return trajectory_data, pen

def create_trajectories(input_left, input_right):
    left_trajectory, left_pen = solver_from_list(input_left)
    right_trajectory, right_pen = solver_from_list(input_right)

    left_zipped = [x + [y] for x, y in zip(left_trajectory,left_pen)]
    right_zipped = [x + [y] for x, y in zip(right_trajectory,right_pen)]

    with open("left_angles.csv", mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Theta1 (rad)", "Theta2 (rad)",
                         "Left Pen"])  # Başlık
        writer.writerows(left_zipped)

    with open("right_angles.csv", mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Theta1 (rad)", "Theta2 (rad)",
                         "Right Pen"])  # Başlık
        writer.writerows(right_zipped)

    trajectory = [x + y for x, y in zip(left_trajectory, right_trajectory)]
    pen = [list(x) for x in zip(left_pen, right_pen)]
    trajectory = [x + y for x, y in zip(trajectory, pen)]
    r1a1 = np.array(trajectory)[:,0]
    r1a2 = np.array(trajectory)[:,1]
    r2a1 = np.array(trajectory)[:,2]
    r2a2 = np.array(trajectory)[:,3]
    print("robot1 axis1 max angle:", 1000*np.degrees(np.max(np.diff(r1a1))),"deg/s")
    print("robot1 axis2 max angle:", 1000*np.degrees(np.max(np.diff(r1a2))),"deg/s")
    print("robot2 axis1 max angle:", 1000*np.degrees(np.max(np.diff(r2a1))),"deg/s")
    print("robot2 axis2 max angle:", 1000*np.degrees(np.max(np.diff(r2a2))),"deg/s")
    output_csv = "output_angles.csv"   # θ1, θ2 açılarını içeren CSV

    # Sonuçları yeni bir CSV dosyasına yaz
    with open(output_csv, mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Theta1 (rad)", "Theta2 (rad)",
                         "Theta3 (rad)", "Theta4 (rad)",
                         "Left Pen", "Right Pen"])  # Başlık
        writer.writerows(trajectory)

    print(f"Ters kinematik başarıyla '{output_csv}' dosyasına kaydedildi!")



#trajectory = zip(left_trajectory, right_trajectory)
#trajectory= create_trajectories(input_left, input_right)



