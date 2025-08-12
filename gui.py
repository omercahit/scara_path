import tkinter as tk
from tkinter import filedialog
from PIL import Image, ImageTk
import cv2
import v9
import kinematic_solver
import numpy as np
import os


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("app")
        self.root.attributes("-fullscreen", True)

        self.frame = tk.Label(self.root, bg='white', width=1920, height=1080)
        self.frame.place(relx=0.5, rely=0.5, anchor='center')

        self.label = tk.Label(self.root, bg='white')
        self.label.place(relx=0.5, rely=0.5, anchor='center')

        self.logo = tk.Label(self.root, borderwidth=0)
        self.set_logo()

        # butonlar
        self.open_button = tk.Button(self.root, text="📁 Görüntü Seç", command=self.open_file, bg='white')
        self.open_button.place(relx=0.25, rely=0.85, anchor='center')

        self.camera_button = tk.Button(self.root, text="📷 Kameradan Çek", command=self.toggle_camera, bg='white')
        self.camera_button.place(relx=0.4, rely=0.85, anchor='center')

        self.create_path_button = tk.Button(self.root, text="✍️ Çizimi Oluştur", command=self.create_path, bg='white')
        self.create_path_button.place(relx=0.55, rely=0.85, anchor='center')

        self.preview_button = tk.Button(self.root, text="🖼️ Çizimi Önizle", command=self.preview_path, bg='white')
        self.preview_button.place(relx=0.7, rely=0.85, anchor='center')

        self.exit_button = tk.Button(self.root, text="X", command=self.root.destroy, bg='darkred', fg='white')
        self.exit_button.place(relx=0.97, rely=0.05, anchor='center')

        self.info_label = tk.Label(self.root, text="", bg='white', fg='blue', font=("Arial", 14))
        self.info_label.place(relx=0.5, rely=0.93, anchor='center')

        self.current_image = None
        self.cap = None
        self.camera_running = False

    def set_logo(self):
        logo_img = cv2.imread("grass.png")
        logo_img = cv2.cvtColor(logo_img, cv2.COLOR_BGR2RGB)
        logo_img = Image.fromarray(logo_img).resize((int(2770 * 0.075), int(1631 * 0.075)))
        self.logo_tk = ImageTk.PhotoImage(logo_img)
        self.logo.config(image=self.logo_tk)
        self.logo.place(relx=0.98, rely=0.98, anchor="se")

    def open_file(self):
        file_path = filedialog.askopenfilename()
        if file_path:
            self.display_image(file_path)
            self.info_label.config(text=f"Görüntü yüklendi: {file_path}")

    def display_image(self, file_path):
        image = cv2.imread(file_path)
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        image = Image.fromarray(image)
        image = image.resize((800, 600))
        self.current_image = image
        image_tk = ImageTk.PhotoImage(image)

        self.label.config(image=image_tk)
        self.label.image = image_tk

    def display_pil_image(self, pil_image):
        pil_image = pil_image.resize((800, 600))
        self.current_image = pil_image
        image_tk = ImageTk.PhotoImage(pil_image)

        self.label.config(image=image_tk)
        self.label.image = image_tk

    def toggle_camera(self):
        if not self.camera_running:
            self.start_camera()
        else:
            self.capture_frame()

    def start_camera(self):
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.info_label.config(text="Kamera açılamadı.")
            return

        self.camera_running = True
        self.camera_button.config(text="📸 Çek")
        self.info_label.config(text="Kamera açık.")
        self.update_camera_frame()

    def update_camera_frame(self):
        if not self.camera_running:
            return

        ret, frame = self.cap.read()
        if ret:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = Image.fromarray(frame).resize((800, 600))
            img_tk = ImageTk.PhotoImage(img)

            self.label.imgtk = img_tk
            self.label.configure(image=img_tk)

        self.root.after(10, self.update_camera_frame)

    def capture_frame(self):
        if self.cap:
            ret, frame = self.cap.read()
            if ret:
                self.camera_running = False
                self.cap.release()
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                pil_image = Image.fromarray(frame)
                self.display_pil_image(pil_image)
                self.info_label.config(text="Kameradan görüntü alındı.")
                self.camera_button.config(text="📷 Kameradan Çek")

    def create_path(self):
        if self.current_image is None:
            self.info_label.config(text="Önce bir görüntü seçiniz ya da çekiniz.")
            return

        try:
            image_np = cv2.cvtColor(
                cv2.cvtColor(np.array(self.current_image), cv2.COLOR_RGB2BGR),
                cv2.COLOR_BGR2RGB
            )

            image_np = cv2.resize(
                image_np,
                (int(841 * 0.8), int(594 * 0.8)),
                interpolation=cv2.INTER_CUBIC
            )

            robot1_path, robot2_path = v9.segmented_paths(image_np)

            left, right = v9.compute_trajectory(
                robot1_path, robot2_path,
                "left_robot_trajectory.csv", "right_robot_trajectory.csv"
            )

            kinematic_solver.create_trajectories(left, right)

            self.info_label.config(text="Çizim başarıyla oluşturuldu!")
        except Exception as e:
            self.info_label.config(text=f"Hata: {e}")

    def preview_path(self):
        path_img = "path_img.png"
        if not os.path.exists(path_img):
            self.info_label.config(text="path_img.png bulunamadı.")
            return
        try:
            image = Image.open(path_img)
            self.display_pil_image(image)
            self.info_label.config(text="Çizim önizlendi.")
        except Exception as e:
            self.info_label.config(text=f"Önizleme hatası: {e}")


if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    root.mainloop()
