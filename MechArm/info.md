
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
