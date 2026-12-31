Cia402 Driver
========================

The Cia402 Driver implements the CIA402 profile for motion controllers and enables setting
the drive status, operation mode and sending target values to the motion controller.

.. csv-table:: CIA402 Drivers
   :header: Type, Package, Name
   :widths: 30, 20, 50

   lifecycle, canopen_402_driver, ros2_canopen::LifecycleCia402Driver
   simple, canopen_402_driver, ros2_canopen::Cia402Driver

Services
--------

.. list-table::
  :widths: 30 20 50
  :header-rows: 1
  :align: left

  * - Services
    - Type
    - Description
  * - ~/nmt_reset_node
    - Trigger
    - Resets CANopen Device the Proxy Device Node manages.
  * - ~/nmt_start_node
    - Trigger
    - Sends NMT start to the CANopen Device the Proxy Device Node manages.
  * - ~/sdo_read
    - CORead
    - Reads an SDO object from the specified index, subindex and datatype of the remote device.
  * - ~/sdo_write
    - COWrite
    - Writes data to an SDO object on the specified index, subindex and datatype of the remote device.
  * - ~/init
    - Trigger
    - Initialises motion controller including referencing
  * - ~/recover
    - Trigger
    - Recovers motion controller
  * - ~/halt
    - Trigger
    - Quick stop (CiA 402 transition 11 to Quick Stop Active).
  * - ~/enable
    - Trigger
    - Switches the drive to Operation Enabled
  * - ~/disable
    - Trigger
    - Switches the drive to Switched On (drive function disabled)
  * - ~/position_mode
    - Trigger
    - Switches to profiled position mode
  * - ~/velocity_mode
    - Trigger
    - Switches to profiled velocity mode
  * - ~/torque_mode
    - Trigger
    - Switches to profiled torque mode
  * - ~/cyclic_position_mode
    - Trigger
    - Switches to cyclic position mode
  * - ~/cyclic_velocity_mode
    - Trigger
    - Switches to cyclic velocity mode
  * - ~/cyclic_torque_mode
    - Trigger
    - Switches to cyclic torque mode
  * - ~/interpolated_position_mode
    - Trigger
    - Switches to interpolated position mode, only linear mode with fixed time is supported
  * - ~/target
    - COTargetDouble
    - Sets the target value. Only accepted in Operation Enabled with an operation mode set.

Publishers
----------
.. list-table::
  :widths: 30 20 50
  :header-rows: 1
  :align: left

  * - Publishers
    - Type
    - Description
  * - ~/joint_states
    - sensor_msgs/msg/JointState
    - Joint states of the drive
  * - ~/nmt_state
    - String
    - Publishes NMT state on change
  * - ~/rpdo
    - COData
    - Publishes received PDO objects on reception


Subscribers
-----------

.. list-table::
  :widths: 30 20 50
  :header-rows: 1

  * - Topic
    - Type
    - Description
  * - ~/tpdo
    - COData
    - Writes received data to remote device if the specified object is RPDO mapped on remote device.

Bus Configuration Parameters
----------------------------
Additional parameters that can be used in bus.yml for this driver.


.. list-table::
  :widths: 30 20 50
  :header-rows: 1

  * - Parameter
    - Type
    - Description
  * - polling
    - bool
    - Selects how the update loop is triggered. Default: true. If true, a ros2 timer runs the update loop every period. If false, the update loop is triggered by the sync signal and directly executed in the canopen realtime loop; period is not used. This requires all data processed in the update loop to be PDO, otherwise the loop will get stuck. This can reduce processor load significantly though.
  * - period
    - Milliseconds
    - Refresh period for 402 state machine. Should be similar to sync period of master.
  * - switching_state
    - int
    - The state to switch the operation mode in: 2 (Switch On Disabled), 3 (Ready To Switch On), 4 (Switched On) or 5 (Operation Enable). Default: 5. Other values fail configure.
  * - release_halt_without_target
    - bool
    - Release the halt bit (controlword bit 8) in Operation Enabled even when no target has been set for the active mode. Workaround for drives that refuse to change the mode of operation while halt is set. Caution: the drive will act on the target value currently stored in its object dictionary. Default: false.
  * - supported_drive_modes
    - uint32
    - Overrides the supported drive modes (object 0x6502) instead of reading them from the device. Use this for drives that do not answer SDO requests for 0x6502 or report incorrect values. Uses the 0x6502 bitmask format, e.g. 0x25 for profiled position, profiled velocity and homing. Applies to all channels. Default: read from device.
  * - mode_services
    - list of strings
    - The mode services to create, for example ``[velocity_mode, cyclic_velocity_mode]``. Default: all seven. An empty list or an unknown name fails configure.
  * - parameter_services
    - bool
    - If false, the ROS parameter services of the driver node are not created. Works for every driver. Default: true.
  * - num_channels
    - int
    - Number of axes of a multi-axis device, 1 to 8 (CiA 402 axes 0 to 7, axis n at 0x6000 + n * 0x800). Default: 1. Other values fail configure.
  * - scale_pos_to_dev
    - double
    - Scaling factor to convert from SI units to device units for position.
  * - offset_pos_to_dev
    - double
    - Offset in device units added to scaled position commands sent to the device.
  * - scale_vel_to_dev
    - double
    - Scaling factor to convert from SI units to device units for velocity.
  * - scale_pos_from_dev
    - double
    - Scaling factor to convert from device units to SI units for position.
  * - offset_pos_from_dev
    - double
    - Offset in SI units to added to scaled position reports from the device.
  * - scale_vel_from_dev
    - double
    - Scaling factor to convert from device units to SI units for velocity.
  * - position_mode
    - int
    - The drives operation mode to use for the position interface
  * - velocity_mode
    - int
    - The drives operation mode to use for the velocity interface
  * - torque_mode
    - int
    - The drives operation mode to use for the torque interface
