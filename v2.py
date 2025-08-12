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

def image_to_robot_path(image_path):
    # Load the image
    image = cv2.imread(image_path)
    if image is None:
        raise ValueError('Image could not be loaded.')

    # Convert image to grayscale
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # Apply Gaussian blur
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    # Edge detection using Canny
    edges = cv2.Canny(blurred, 50, 150)

    # Find contours
    contours, _ = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

    # Separate paths based on their position
    left_paths = []
    right_paths = []
    height, width = image.shape[:2]
    midpoint = width // 2

    for contour in contours:
        path = contour[:, 0, :].tolist()
        path = interpolate_points(path)  # Add midpoint if needed
        contour_array = np.array(path)
        M = cv2.moments(contour_array)
        if M['m00'] == 0:
            continue
        cx = int(M['m10'] / M['m00'])

        if cx < midpoint:
            left_paths.append(path)
        else:
            right_paths.append(path)

    return left_paths, right_paths

def save_paths_as_gif(image_path, left_paths, right_paths, output_path='output_v3.gif'):
    image = cv2.imread(image_path)
    image = 255 * np.ones(image.shape, dtype=np.uint8)
    if image is None:
        raise ValueError('Image could not be loaded.')

    frames = []

    max_steps = max(len(left_paths), len(right_paths))

    for step in range(max_steps):
        if step < len(left_paths):
            path = left_paths[step]
            for i in range(len(path) - 1):
                start = tuple(path[i])
                end = tuple(path[i + 1])
                cv2.line(image, start, end, (0, 0, 255), 2)

                cv2.imshow("image",image)
                cv2.waitKey(1)

        if step < len(right_paths):
            path = right_paths[step]
            for i in range(len(path) - 1):
                start = tuple(path[i])
                end = tuple(path[i + 1])
                cv2.line(image, start, end, (0, 255, 0), 2)
        
                cv2.imshow("image",image)
                cv2.waitKey(1)
    

if __name__ == "__main__":
    image_path = 'altinay.png'
    left_paths, right_paths = image_to_robot_path(image_path)
    save_paths_as_gif(image_path, left_paths, right_paths)
