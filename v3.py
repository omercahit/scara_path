import cv2
import numpy as np
from PIL import Image
import imageio
import os

def interpolate_points(path):
    new_path = [path[0]]
    i = 0
    while i < len(path) - 1:
        start = np.array(path[i])
        end = np.array(path[i + 1])
        distance = np.linalg.norm(end - start)

        if distance >= 5:
            midpoint = ((start + end) / 2).astype(int).tolist()
            new_path.append(midpoint)
            path.insert(i + 1, midpoint)  # Add midpoint to original path for further checking
        else:
            new_path.append(path[i + 1])
            i += 1

    return new_path

def image_to_robot_path(image):
    height, width = image.shape[:2]
    midpoint = (height//2, width//2)

    image[:,midpoint[1]]=(0,255,0)

    cv2.imshow('image',image)
    cv2.waitKey(0)  
    
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    edges = cv2.Canny(blurred, 50, 150)

    contours, _ = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

    # Konturları sıralı bir diziye dönüştürme
    first_robot = []
    second_robot = []

    print(midpoint)

    for contour in contours:
        path = contour[:, 0, :].tolist()  # Her konturun nokta listesini çıkar
        # sütun olarak ortayı bulup ayırmak lazım
        # her kontürü kendi içinde ikiye bölmek için
        print(len(path))
        print(path[:][1])

    return first_robot, second_robot


def draw_paths(image, first, second):
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')
    
    for path in first:
        path = interpolate_points(path)
    for path in second:
        path = interpolate_points(path)
    
    print(len(first[0]))
    print(len(second[0]))

    # Her path'i çiz
    for path in second:
        
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (0, 255, 0), 2)
    
    for path in first:
        
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (255, 0, 0), 2)

    # Çizilen görüntüyü göster
    cv2.imshow('paths', image)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def save_paths_as_gif(image_path, first, second):
    # Görüntüyü yükle
    image = cv2.imread(image_path)
    image = 255*np.ones(image.shape,dtype=np.uint8)
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')


    # Her path'i sırayla çiz
    for path in first:
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (0, 0, 255), 2)

            cv2.imshow('image',image)
            cv2.waitKey(1)

    for path in second:
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (255, 0, 0), 2)

            cv2.imshow('image',image)
            cv2.waitKey(1)        


if __name__ == "__main__":
    
    image = cv2.imread('altinay.png')

    image = cv2.resize(image, (int(841*1.5),int(594*1.5)),
                       interpolation=cv2.INTER_CUBIC)

    first, second = image_to_robot_path(image)

    draw_paths(image, first, second)

    #save_paths_as_gif(image_path, first, second)
