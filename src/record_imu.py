from pymultiwii import MultiWii
import time
import numpy as np

# Change to your serial device
fc = MultiWii("/dev/ttyACM0")

accel = []
# now = time.strftime("%Y%m%d_%H%M%S")
while True:
    # Request raw IMU data (accel, gyro, mag)
    fc.getData(MultiWii.RAW_IMU)
    imu = fc.rawIMU
    acc = [imu['ax'], imu['ay'], imu['az'], imu['gx'], imu['gy'], imu['gz'], imu['elapsed']]
    accel.append(acc)
    print("Accel: ", acc)
    # print("Gyro : ", imu['gx'], imu['gy'], imu['gz'])
    # print("Mag  : ", imu['mx'], imu['my'], imu['mz'])
    # print("IMU: ", imu)
    print("-----")

    time.sleep(0.01)  # ~100 Hz
    if len(accel) >= 500:  # Record 1000 samples
        break

accel = np.array(accel)
np.save("accel_data.npy", accel)
print("Data saved to accel_data.npy")

