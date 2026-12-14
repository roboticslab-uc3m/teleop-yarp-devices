| Group | Parameter       | Type           | Units     | Default Value   | Required | Description                                 | Notes                       |
|:-----:|:---------------:|:--------------:|:---------:|:---------------:|:--------:|:-------------------------------------------:|:---------------------------:|
|       | port            | string         |           | /dev/ttyACM0    | yes      | Name of the serial port                     |                             |
|       | baudrate        | int            |           | 2000000         | yes      | Baud rate of the serial port                |                             |
|       | motorIds        | vector<int>    |           | (1 2 4 5 6 7 8) | yes      | Motor IDs                                   | 7th axis: trigger           |
|       | extraId         | int            |           | 3               | yes      | Extra motor ID                              | -1: not used                |
|       | offsets         | vector<double> | deg       | (0 0 0 0 0 0 0) | yes      | Offsets to apply to each motor              |                             |
|       | mins            | vector<double> | deg       | (0 0 0 0 0 0 0) | yes      | Minimum allowed positions for each motor    |                             |
|       | maxs            | vector<double> | deg       | (0 0 0 0 0 0 0) | yes      | Maximum allowed positions for each motor    |                             |
|       | period          | double         | s         | 0.01            | no       | Period of the encoder acquisition loop      |                             |
|       | cutoffFrequency | double         | Hz        | 5.0             | no       | Cutoff frequency for speed 1st-order LPF    | 0: disabled                 |
|       | deadzoneDuty    | double         |           | 0.018           | no       | Duty fraction to overcome stall torques     |                             |
|       | velSmoothFactor | double         |           | 2.5             | no       | Velocity quantization smoothing multiplier  |                             |
|       | torqueSwitchId  | int            |           | -1              | no       | ID of button used as torque switch (on/off) | -1: not used                |
|       | useSafetySwitch | bool           |           | true            | no       | Use the infrared sensor on the handle       | enables buttons and trigger |
