This ros package is used as Xsens parser that parse the pose contents from the UDP packages streaming from Xsens Awinda app to ros messages published on accordinng ros topics.

# Core scripts

## scripts/xsens_server.py
This file should be first.
```
roslaunch xsens run_xsens.launch
```

+ Use socket to receive UDP packages
+ Parse the packages and transform to ros messages published on according ros topics


## scripts/interface.py
+ provide critical functions for Xsens parser

