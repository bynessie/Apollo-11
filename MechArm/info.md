
ls -l /dev/ttyACM*

te debe de salir: crw-rw-rw- 1 root dialout 166, 0 Aug 12 21:44 /dev/ttyACM0 

python3 -m pip install --user --upgrade pyserial
python3 -m serial.tools.list_ports -v

