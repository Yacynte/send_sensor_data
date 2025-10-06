import numpy as np
import matplotlib.pyplot as plt

degree = 4

# Example data

imu = np.load("accel_data.npy")
# x = np.array([0, 1, 2, 3, 4])
# y = np.array([1, 2.2, 2.9, 4.1, 5.2])

x = imu[:, 6]  # timestamp
y = imu[:, 0]*9.81/2048  # ax in m/s^2 assuming 2048 LSB/g and converting to m/s^2

for i in range(1,len(x)):
    x[i] += x[i-1]  # convert to cumulative time

y = y[:500]  # use first 100 samples for clarity
x = x[:500]
# Step 1: Polynomial fit (degree 4)
coeffs = np.polyfit(x, y, deg=degree)
p = np.poly1d(coeffs)

# Step 2: Integrate polynomial
P_int = p.integ()  # indefinite integral

# Step 3: Integrate data numerically (trapezoidal)
I_data = np.trapz(y, x)

# Step 4: Integrate polynomial over same interval
I_poly = P_int(x[-1]) - P_int(x[0])

print("Integral from discrete data:", I_data)
print("Integral from polynomial:", I_poly)

# Integral of first 100 points for comparison
# I_data_100 = np.trapz(y[:100], x[:100])

# coeffs_100 = np.polyfit(x[:100], y[:100], deg=degree)
# p_100 = np.poly1d(coeffs_100)
# P_int_100 = p_100.integ()

# I_poly_100 = P_int_100(x[99]) - P_int_100(x[0])

# print("First 100 points - Integral from discrete data:", I_data_100)
# print("First 100 points - Integral from polynomial:", I_poly_100)

# Plot comparison
x_fit = np.linspace(min(x), max(x), 200)
plt.scatter(x, y, label="Data")
plt.plot(x_fit, p(x_fit), 'r-', label="Polynomial fit")
plt.fill_between(x_fit, 0, p(x_fit), color="red", alpha=0.2, label="Poly area")
plt.fill_between(x, 0, y, step="mid", alpha=0.2, label="Data area")
plt.legend()
plt.show()