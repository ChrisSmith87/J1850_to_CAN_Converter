# J1850_to_CAN_Converter
Converts J1850VPW signals to CAN.  This is specifically designed for C5 Corvette to AIM Datalogger

J1850_CAN_Bridge_revC - First version of the PCB layout - Designed by Claude
c5_engine.dbc - CAN configuration file for Race Studio - The channels come in "Blank" and need to be assigned. ex. the engine RPM needs to be mapped so it can be used for RPM.
c5_vpw_sniff_poll.ino - Basic Arduino code, but used with SPI input from transceiver module. not intended for use with discrete components
