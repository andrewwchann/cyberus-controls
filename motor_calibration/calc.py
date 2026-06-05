SCALE = 1000 / 240  # 4.1667 PWM/deg

theta1 = 270.4009622
theta2 = 288.2044774

PWM_t1 = (325.82 - theta1) * SCALE + 250
PWM_t2 = (314.55 - theta2) * SCALE + 340

print("PWM_t1: " + str(PWM_t1))
print("PWM_21: " + str(PWM_t2))