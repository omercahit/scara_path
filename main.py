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
    # Görüntüyü yükle
    image = cv2.imread(image_path)
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')

    # Görüntüyü gri tonlamaya çevir
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # Gürültüyü azaltmak için bulanıklaştırma
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    # Kenar tespiti (Canny Algoritması)
    edges = cv2.Canny(blurred, 50, 150)

    # Konturları bulma
    contours, _ = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

    # Konturları sıralı bir diziye dönüştürme
    paths = []
    for contour in contours:
        path = contour[:, 0, :].tolist()  # Her konturun nokta listesini çıkar
        paths.append(path)

    return paths


def draw_paths(image_path, paths):
    # Görüntüyü yükle
    image = cv2.imread(image_path)
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')

    # Her path'i çiz
    for path in paths:
        path = interpolate_points(path)
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (0, 0, 255), 2)

    # Çizilen görüntüyü göster
    cv2.imshow('paths', image)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def save_paths_as_gif(image_path, paths, output_path='output.gif'):
    # Görüntüyü yükle
    image = cv2.imread(image_path)
    image = 255*np.ones(image.shape,dtype=np.uint8)
    if image is None:
        raise ValueError('Görüntü yüklenemedi.')

    # GIF için kareleri saklayacak liste
    frames = []

    # Her path'i sırayla çiz
    for path in paths:
        for i in range(len(path) - 1):
            start_point = tuple(path[i])
            end_point = tuple(path[i + 1])
            cv2.line(image, start_point, end_point, (0, 0, 255), 2)

            # OpenCV görüntüsünü PIL görüntüsüne çevir ve frame listesine ekle
            #pil_image = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
            #frames.append(pil_image)

            cv2.imshow('image',image)
            cv2.waitKey(1)

        if path==paths[-1]:
            cv2.imwrite("drawing.png",image)

    # Kareleri GIF olarak kaydet
    #frames[0].save(output_path, save_all=True, append_images=frames[1:], loop=0, duration=1)
    print('GIF saved')


if __name__ == "__main__":
    # Görüntü yolunu belirt
    image_path = 'altinay.png'  # Buraya kendi görüntü dosyanızı koyun

    # Görüntüyü işleyip yolları al
    paths = image_to_robot_path(image_path)

    # Çıktıyı göster
    draw_paths(image_path, paths)

    # Çizim sürecini GIF olarak kaydet
    save_paths_as_gif(image_path, paths)
