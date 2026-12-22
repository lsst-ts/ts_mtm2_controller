# Software Architecture

This is a multiple-thread application.
After starting the application, the [Model](../src/model.rs) instance will run the processes of power system, control loop, and TCP/IP communication in the background.
The **Model** is running on the main thread of [application](../src/application.rs) with the `Model.step()` function, which has a blocking call (`recv()`) inside to save the CPU resource.
This blocking call is triggered at each time when receiving a new telemetry from the power system or control loop.

There are two clients to connect to the application, which serves as a TCP/IP server.
They are the graphical user interface (GUI) and commandable SAL component (CSC).
The communication between the server and client is by the [JSON](https://www.json.org/json-en.html) packet.
By default, the CSC is the commander to control the system.
However, the GUI can always take over the control from the CSC.
This assures the engineer's ability to support and debug the system in night.

## Error Handling

The **ErrorHandler** is used to manage the system warning and error.
It is hold by the **Controller** and running in the main thread.
The telemetry from the threads of control loop and power system will be checked to see there is the issue in system or not.
The **DataAcquisition** monitors the reading of inner-loop controller (ILC) and sends the related error codes to **ControlLoopProcess**, and then to **ErrorHandler** by the **TelemetryControlLoop.ilc_error_codes**.

## Command Factory Pattern

The [command factory pattern](../src/command/command_schema.rs) is applied in the system.
There are four categories:

- [controller](#command-of-the-controller)
- [power system](#command-of-the-power-system)
- [control loop](#command-of-the-control-loop)
- [data acquisition](#command-of-the-data-acquisition)

### Command of the Controller

The controller's command plays the toppest level.
It might trigger the command of power system or control loop internally.
If the received command belongs to the subsystem (e.g. power system or control loop), the `Model` class will pass to the related subsystem directly.

List the commands in the followings:

- CommandClearErrors
- CommandSwitchForceBalanceSystem
- CommandSetTemperatureOffset
- CommandSwitchCommandSource
- CommandEnableOpenLoopMaxLimit
- CommandSaveMirrorPosition
- CommandSetMirrorHome
- CommandLoadConfiguration
- CommandSetControlParameters
- CommandSetEnabledFaultsMask
- CommandSetConfigurationFile
- CommandSetHardpointList
- CommandRunScript
- CommandFault

See [here](../src/command/command_controller.rs) for the details.

### Command of the Power System

The followings are the commands:

- CommandPower
- CommandResetBreakers

See [here](../src/command/command_power_system.rs) for the details.

### Command of the Control Loop

The followings are the commands:

- CommandSetClosedLoopControlMode
- CommandApplyForces
- CommandResetForceOffsets
- CommandPositionMirror
- CommandResetActuatorSteps
- CommandMoveActuators
- CommandSetConfig
- CommandSetExternalElevation

See [here](../src/command/command_control_loop.rs) for the details.

### Command of the Data Acquisition

The followings are the commands:

- CommandSwitchDigitalOutput
- CommandGetInnerLoopControlMode
- CommandSetInnerLoopControlMode
- CommandReportServerId
- CommandReportServerStatus
- CommandReadCalibrationData
- CommandResetInnerLoopController
- CommandGetScanRate
- CommandSetScanRate
- CommandSetOffsetAndSensitivity
- CommandMoveActuatorSteps
- CommandSetDataAcquisitionMode

See [here](../src/command/command_data_acquisition.rs) for the details.

## Communication Diagram

See [here](communication_diagram.md) for the communication diagram.

## Class Diagram

See [here](class_diagram.md) for the class diagram.

## Clients of the Control System

The control system accepts two clients: GUI (graphical user interface) and CSC (commandable SAL component).
When there is the new connection, the new client gets the welcome messages to know the current system status.
The welcome messages are defined in `Model.get_welcome_messages()`.
The new client get the telemetry as well.

Although there are two clients, the controller can have only one commander at a single time.
The CSC is the default commander.
However, any command from GUI will take over the control.
The GUI can issue the `CommandSwitchCommandSource` command to switch the commander back to the CSC.
If the current commander is GUI, any command from CSC will be rejected.
