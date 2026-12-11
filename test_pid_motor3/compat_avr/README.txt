Headers only for the Arduino Mega (env:mega, added with -I compat_avr).
avr-gcc ships no C++ library headers (<cstdint>, <cmath>...), so each file here
includes the C header and brings the names the firmware uses into namespace std.
lib/control and src/ stay untouched. Other environments never see this folder.
