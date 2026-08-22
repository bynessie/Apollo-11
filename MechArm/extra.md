
ls -l /dev/ttyUSB*
Nos salio: 
ls: cannot access '/dev/ttyUSB*': No such file or directory

ls -l /dev/ttyACM*
te debe de salir: 
crw-rw-rw- 1 root dialout 166, 0 Aug 12 21:44 /dev/ttyACM0 

python3 -m pip install --user --upgrade pyserial
python3 -m serial.tools.list_ports -v

python3 -m serial.tools.list_ports
python3 -m serial.tools.list_ports

ls -l /dev/serial/by-id/
lrwxrwxrwx 1 root root 13 Aug 15 19:05 usb-1a86_USB_Single_Serial_5B09024453-if00 -> ../../ttyACM0

udevadm info --query=property --name=/dev/ttyACM0

ls -l /dev/ttyACM0
crw-rw-rw- 1 root dialout 166, 0 Aug 15 19:05 /dev/ttyACM0

sudo usermod -aG dialout $USER

sudo reboot 
Se apaga el monitor, no se espanten 

groups
er adm tty uucp dialout cdrom sudo audio dip video plugdev i2c lpadmin gdm lightdm nopasswdlogin sambashare weston-launch gpio jtop

Do not use the following command as a permanent solution:
sudo chmod 777 /dev/ttyUSB0

python3 --version
Python 3.8.10

python3 -m pip --version
pip 20.0.2 from /usr/lib/python3/dist-packages/pip (python 3.8)

python3 -m pip install --user --upgrade pymycobot

sudo apt update
sudo apt install python3-pip

python3 -c "from pymycobot import MechArm270;
print('pymycobot was imported successfully')"
Expected output:
pymycobot was imported successfully
The official API uses the MechArm270 class to control the M5 version of the
mechArm 270 at 115200 baud.

python3 -c "import pymycobot; print(pymycobot.__file__)"
