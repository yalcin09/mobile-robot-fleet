# Bir taşıma görevi: pickup istasyonundan yük al, dropoff istasyonuna bırak.

uint8 QUEUED = 0
uint8 ASSIGNED = 1
uint8 TO_PICKUP = 2
uint8 LOADING = 3
uint8 TO_DROPOFF = 4
uint8 UNLOADING = 5
uint8 DONE = 6
uint8 FAILED = 7
uint8 CANCELED = 8

string id
string pickup
string dropoff
uint8 state
string robot
int32 priority
builtin_interfaces/Time created
builtin_interfaces/Time started
builtin_interfaces/Time finished
string message
