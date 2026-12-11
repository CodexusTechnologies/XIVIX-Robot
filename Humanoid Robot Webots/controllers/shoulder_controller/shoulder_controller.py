from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

motor_1 = robot.getDevice("RotationalMotor_1")
motor_2 = robot.getDevice("RotationalMotor_2")
motor_3 = robot.getDevice("RotationalMotor_3")
motor_4 = robot.getDevice("RotationalMotor_4")

while robot.step(timestep) != -1:
    motor_1.setPosition(-1.5708)  # 90 degrees
    motor_2.setPosition(3.1416)      # 180 degrees
    motor_3.setPosition(-1.5708)     # 90 degrees
    motor_4.setPosition(1.5708)      # +90 degrees (use -1.5708 for -90 degrees)