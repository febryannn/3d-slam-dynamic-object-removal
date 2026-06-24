# 3D Simultaneous Localization and Mapping for Autonomous Mobile Robot Using Multi-Depth Cameras with Dynamic Object Removal

Repository ini berisi source code penelitian Tugas Akhir/Skripsi dengan judul:

**3D Simultaneous Localization and Mapping for Autonomous Mobile Robot Using Multi-Depth Cameras with Dynamic Object Removal**

## Deskripsi

Penelitian ini mengimplementasikan sistem 3D Simultaneous Localization and Mapping (3D SLAM) pada autonomous mobile robot menggunakan multi-depth cameras. Sistem ini digunakan untuk membangun peta 3D berbasis point cloud sekaligus melakukan lokalisasi robot.

Pada penelitian ini juga diterapkan dynamic object removal untuk mengurangi pengaruh objek bergerak pada hasil pemetaan, sehingga peta yang dihasilkan lebih bersih dan lebih merepresentasikan lingkungan statis.

## Fitur Utama

- Akuisisi data dari multi-depth cameras
- Penggabungan point cloud
- 3D SLAM berbasis point cloud
- Dynamic object removal
- Integrasi odometry, IMU, dan sensor robot
- Visualisasi hasil pemetaan menggunakan RViz
- Evaluasi hasil peta sebelum dan sesudah dynamic object removal

## Struktur Repository

```text
.
├── src/
│   ├── agv_bridge/
│   ├── agv_msgs/
│   ├── kinect_ros2/
│   ├── lidar_slam_3d/
│   ├── robot_description/
│   └── teleop_node/
├── summary_dor_revisi.csv
├── pair_dor_off_on_revisi.csv
├── detail_pcd_dor_revisi.csv
├── catatan_analisis_dor_statis.txt
└── README.md
