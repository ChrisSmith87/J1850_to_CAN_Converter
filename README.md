# J1850_to_CAN_Converter
Converts J1850VPW signals to CAN.  This is specifically designed for C5 Corvette to AIM Datalogger

c5_vpw_sniff_poll is the basic arduino sketch
  functionallity:
    Engine RPM - Can be turned on/off if external rpm is used on AIM unit
    Vehicle speed
    Throttle position as a percentage
    Coolant temp
    poll ABS
      wheel speed 
      steering angle
      Brake Pressure
    Oil Temp - Needs confirmation
    Trans Temp - Needs confirmation
    Oil Pressure - Needs confirmation/scaling
    Passive battery voltage - only updates when a new value is sent, else existing voltage is sent. 

c5_engine.dbc is the CAN configuration file for the AIM unit
  All channels above will be broadcast over 2 frames
  Assignment needs to be done in race studio. i.e. RPM needs to be mapped to be able to use for display tach. 
