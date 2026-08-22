from pymycobot import MechArm270
import time


mc = MechArm270('/dev/ttyACM0',115200)
mc.send_angles([(-23.55),0,(-5.62),0,0,(-1.84)],20)
time.sleep(2)
mc.send_angles([(-23.55),110,(-40),0,0,0],20)
time.sleep(2)
mc.set_gripper_state(0,20,1)
mc.send_angles([(-23.54),118,(-15),(-0.17),(-32.04),0],20)
time.sleep(5)
mc.set_gripper_state(1,20,1)
time.sleep(2)
mc.send_angles([(-23.55),110,(-40),0,0,0],20)
time.sleep(2)
mc.send_angles([(-23.55),0,(-5.62),0,0,(-1.84)],20)
