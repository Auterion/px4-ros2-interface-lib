# Why a goal has ended. 0 is not used, because it is the default of a field.
uint8 SUCCESS=1
uint8 CANCELED=2
uint8 REPLACED=3  # By a new goal
uint8 PILOT=4  # The pilot has taken over, or has to select the mode again
uint8 FAILSAFE=5
uint8 DISARMED=6
uint8 REFUSED=7  # By the server or by PX4, the message says why
uint8 NOT_ACTIVE=8  # The mode is not active, only from the calls
uint8 NO_CONNECTION=9  # The server or PX4 does not answer
