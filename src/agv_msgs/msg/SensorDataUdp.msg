# Message untuk data sensor dari robot
# Format dasar lama dari STM32: 92 bytes total
# Header: 't', 'e', 'l' (3 bytes) + data lama (89 bytes)
# Format extended menambah blok ISM mulai byte 92.
# Byte 132 menambah yaw hasil integrasi encoder roda sebagai data tambahan.
# Byte 136..148 menambah referensi magnet dari payload ISM/SparkFun.
# Odometri ROS di agv_bridge/wheel_odom_node memakai sudut_w_buffer sebagai yaw.

float32 posisi_x_buffer        # Posisi X robot (meter)
float32 posisi_y_buffer        # Posisi Y robot (meter)
float32 sudut_w_buffer         # Sudut orientasi robot (degree)
float32 kecepatan_robotx       # Kecepatan linear X aktual (m/s)
float32 kecepatan_roboty       # Kecepatan linear Y aktual (m/s)
float32 kecepatan_robotw       # Kecepatan angular aktual (rad/s)
float32 sudut_servo_act        # Sudut servo aktual (degree)
uint8 tombol                   # Status tombol (0/1)
float32 vx_global              # Kecepatan X global (m/s)
float32 vy_global              # Kecepatan Y global (m/s)
float32 vw_global              # Kecepatan angular global (rad/s)
float32 rad_w_buffer_magnet    # Sudut dari magnetometer (radian)
float32 rad_w_buffer_mpu       # Sudut dari MPU (radian)
float32 w_mpu                  # Kecepatan angular dari MPU (rad/s)
float32 acceleration_x         # Akselerasi X (m/s^2)
float32 acceleration_y         # Akselerasi Y (m/s^2)
float32 magnet_abs             # Nilai absolut magnetometer (raw)
float32 imu_gx                 # IMU gyro X (rad/s)
float32 imu_gy                 # IMU gyro Y (rad/s)
float32 imu_gz                 # IMU gyro Z (rad/s)
float32 imu_ax                 # IMU accel X (m/s^2)
float32 imu_ay                 # IMU accel Y (m/s^2)
float32 imu_az                 # IMU accel Z (m/s^2)

float32 ism_yaw                # ISM yaw/bearing (radian)
float32 ism_pitch              # ISM pitch (radian)
float32 ism_roll               # ISM roll (radian)
float32 ism_gx                 # ISM gyro X (rad/s)
float32 ism_gy                 # ISM gyro Y (rad/s)
float32 ism_gz                 # ISM gyro Z (rad/s)
float32 ism_ax                 # ISM accel X (m/s^2)
float32 ism_ay                 # ISM accel Y (m/s^2)
float32 ism_az                 # ISM accel Z (m/s^2)
float32 ism_status                # ISM status as float
float32 yaw_encoder            # Yaw encoder tambahan (radian), tidak dipakai wheel_odom_node
float32 ism_mag_heading        # Heading magnet ISM/SparkFun (radian)
float32 ism_mag_x              # Magnet X terkalibrasi ISM/SparkFun
float32 ism_mag_y              # Magnet Y terkalibrasi ISM/SparkFun
float32 ism_mag_z              # Magnet Z terkalibrasi ISM/SparkFun
