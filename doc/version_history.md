# Version History

## 0.5.14

- Updated the dependencies.
- Fixed the warnings from the latest `rust` and `clippy` version 1.100.1.
- Fixed the `math_tool.rs` for the latest `kiddo` version.
- Improved the tests.
- Improved the documents.

## 0.5.13

- Modified the way to use the log level, such as using the `log::info!()` instead of `info!()`.

## 0.5.12

- Removed the leading underscore in private fields of struct.
- Updated the version of `ts_control_utils`, added the `derive` feature in `clap`, and used the `panic = 'abort'` in `Cargo.toml`.
- Refactored the `model.rs` to use the `HashMap::from()` instead of `HashMap::new()`.
Dealt with the `expect()` error result.
Removed the `logger_handle` attribute.
- Refactored the `application.rs` to persist the `logger_handle`.
Dealt with the error in `Model.run_processes()` and `Model.step()`.
- Replaced the `clap` **Builder** with the `clap` **Parser** in `main.rs` and set the hook when `panic`.
- Improved the log in `fpga_wrapper.rs`, `data_acquisition.rs`, and `error_handler.rs`.
- Updated the `class_diagram.md`.
- Updated the `logspecification.toml`.
- Updated the header of version and used the past tense instead.

## 0.5.11

- Reported the event of force balance system in the welcome message.

## 0.5.10

- Updated the `ErrorHandler.check_condition_control_loop()` to avoid the failure of system immediately after reading the abnormal encoder values.
Only fail the system if we have consecutive abnormal readings.
- Updated the class diagram.

## 0.5.9

- Used the `rubincr.lsst.org` for docker image in `Jenkinsfile`.

## 0.5.8

- Added the **sleep_time_wait_for_labview** and **labview_errlog_path** to the `parameters_app.yaml`.
- Added the `read_labview_errlog()` and `reformat_timestamp()` in `application.rs`.
- Updated the `README.md` and `deployment.md`.

## 0.5.7

- Updated the dependencies.
- Added the dependencies of `rmp-serde` and `file-rotate`.
- Added the telemetry logging related parameters to `parameters_app.yaml`.
- Fixed the typo in `telemetry_control_loop.rs`.
- Added the **TelemetryFile** and **TelemetryFileProcess**.
- Added the `Model.run_telemetry_file_process()`.
- Added the `telemetry_file.py` to deserialize the telemetry binary data.
- Updated the `class_diagram.md` and `communication_diagram.md`.
- Updated the `README.md`.
- Updated the `.gitignore` to ignore the Python related items.

## 0.5.6

- Updated the **MOCK_ILC_SCAN_RATE** in `mock_constants.rs`.
- Fixed the `DataAcquisition.set_or_get_scan_rate()` for the simulation mode.
- Added the latency to `timeout_irq` in `DataAcquisition.reset_ilc()` and `DataAcquisition.set_offset_and_sensitivity()`.
- Fixed the `ServerIdentifier.from_frame()` and `ServerIdentifier.to_frame()`.
- Do not check the ModBus timeout error when reading the server ID in `FpgaWrapper.read_ilc_frame()`.
- Updated the gains in `MockInnerLoopController.new()`.

## 0.5.5

- Added the new ILC command codes to `constants.rs`.
- Moved the `get_f32_values_from_u8_array()` to `utility.rs`.
- Added the **CalibrationData** class.
- Added the **ServerIdentifier** class.
- Added new ILC commands to **InnerLoopController**.
- Added mock constants to `mock_constants.rs`.
- Added new ILC commands to **MockInnerLoopController**.
- Updated the `MockPlant.new()` to assign the unique IDs to mock ILCs.
- Added the new ILC events in `event.rs`.
- Added the new payloads and latencies to the `parameters_daq.yaml`.
- Updated the `ConfigDataAcquisition.new()`.
- Added the indicator of received function code to `fpga_wrapper.rs`.
- Added the new ILC commands to **DataAcquisition**.
- Added the new ILC commands to `command_data_acquisition.rs`.
- Registered new ILC commands to `Model.create_commands()`.
- Updated the `class_diagram.md`.
- Updated the README files.

## 0.5.4

- Updated the log level in `Model.check_condition_control_loop()`.
- Fixed the bug that the raw ILC telemetry might not be processed when the received step command sequence id is not expected in `ControlLoopProcess.run()`.
- Updated the `DataAcquisitionProcess.run()` to continue to process the command after receiving the set mode command.
- Updated the `README.md`.

## 0.5.3

- Added the `libc` dependency.
- Added the `realtime` feature to run the data acquisition process as a realtime thread.
- Updated the `script/m2` script.
- Updated the debug level in `FpgaWrapper.map_ilc_error_code()`.
- Updated the debug level in `DataAcquisition.check_ilc_stale_data()`.
- Added modules to `logspecification.toml`.
- Fixed the max counter of debug in `DataAcquisitionProcess.run()`.
- Updated the `README.md`.

## 0.5.2

- Updated the `ErrorHandler.check_condition_control_loop()` to only check the actuator ILC after broadcasting the `step()` command to actuator ILCs.
- Added the debug messages in **ErrorHandler**.
- Updated the `ErrorHandler.check_cycle_time()` to pass the cycle_time as milliseconds.
- Updated the `DataAcquisition.check_ilc_stale_data()` that only check the communication counter after broadcasting the `step()` command to ILCs.
- Reset the `DataAcquisition._seq_id_moved_actuator_steps` when transitioning to the **Idle** mode.
- Added the `ControlLoop.get_control_mode()`.
- Used the cached ILC monitor data if the received values are inf in **DataAcquisition**.
- Reset the `seq_id_moved_actuator_steps` in `ControlLoopProcess.run()`.
- Improve the error message in **SubPowerSystem**.
- Updated the **output_voltage_fall_time_communication** and **output_voltage_fall_time_motor** in `parameters_power.yaml`.
- Changed the unit of `TelemetryControlLoop.cycle_time` to be milliseconds.
- Added the debug message for the loop time in **DataAcquisitionProcess** and record the `cycle_time`.
- Compared and recorded the cycle times of **ControlLoopProcess** and **DataAcquisitionProcess**.
- Simulated the ILC latency in **DataAcquisition**.

## 0.5.1

- Used the `flexi_logger` to replace the `simplelog` dependency.
- Added the `logspecification.toml`.
- Supported the log file rotation and the changed of log level in the runtime.

## 0.5.0

- Added the **NUM_ILC_TEMPERATURE_MONITOR_SENSOR** to `constants.rs`.
- Added the **sleep_time_broadcast_ilc**, **sleep_time_ilc_reading**, and **bypass_check_stale_inclinometer** to `parameters_daq.yaml`.
- Renamed the **actuator_ilc_stale_data_limit** to be **ilc_stale_data_limit** in `parameters_daq.yaml`.
- Updated the **ConfigDataAcquisition**.
- Added the `test_calculate_crc_and_updated_frame()` in **InnerLoopController** to compare with the CRC calculation in **ts_mtm2_cell**.
- Updated the **DataAcquisition** to have a sleep time after calling the ILC command and deal with the failed ILC reading.
- Removed the unusedd fields of **ErrorCode** enum.
- Added the **CommandFault** in `command_controller.rs`.
- Added the **CommandFault** to the **Model**.
- Used the `nifpga-dll` 0.4.0 from the `crates.io`.

## 0.4.9

- Updated the dependency of `nifpga-dll`.
- Removed the `cc` dependency and modified the `build.rs`.
- Removed the C functions in `fpga_wrapper.rs`.

## 0.4.8

- Updated the version of `ts_control_utils`.
- Upgraded the incompatible packages.
- Updated the comment in `parameters_control.yaml`.
- Added the **timeout_get_next_character**, **payload_byte_xxx**, and **latency_xxx** in `parameters_daq.yaml`.
- Updated the **ConfigDataAcquisition**.
- Updated the `enum.rs`.
- Supported the ILC command in **FpgaWrapper**.
- Updated the `init_hardware()`, `get_ilc_data_actuator()`, `get_ilc_data_temperature()`, `get_ilc_data_displacement()`, `get_ilc_data_inclinometer()`, `get_ilc_mode()`, `set_ilc_mode()`, and `moved_actuator_steps()` in **DataAcquisition**.
- Updated the `test_fpga.rs`.
- Updated the `README.md`.

## 0.4.7

- Updated the dependency of `nifpga-dll`.
- Fixed the **PowerSystem** to return the power command result if the system was already on/off.
- Added the **NUMBER_ILC_PORT** and **IRQ_NUMBER_ILC** to `constants.rs`.
- Added the **ModbusMode** and **IlcCommand** in the `enums.rs`.
- Updated the `parameters_daq.yaml`.
- Updated the **ConfigDataAcquisition**.
- Supported the ILC communication and get all the DAQ FIFO data in **FpgaWrapper**.
- Updated the `DataAcquisition.get_telemetry_power()` to out the information that the power telemetry was valid or not and updated the `DataAcquisition.init_hardware()` with the twice loop rate, IRQ and ModBus setup.
- Updated the `DataAcquisitionProcess.run()` to only send the valid power telemetry.
- Updated the `test_fpga.rs`.

## 0.4.6

- Updated the dependency of `nifpga-dll`.
- Added the dependency of `fixeded`.
- Updated the dependencies to the latest ones.
- Fixed the `Dockerfile` for the installation of `cargo-nextest`.
- Fixed the path in Windows in `command_controller.rs`.
- Updated the `parameters_daq.yaml` to add the FIFO configuration.
- Updated the **ConfigDataAcquisition**.
- Supported the FIFO and read fixeded-point in **FpgaWrapper**.
- Updated the **DataAcquisition** and **DataAcquisitionProcess** to read the power data.
- Updated the `test_fpga.rs`.

## 0.4.5

- Added the FPGA files.
- Added the dependencies of `cc` and `nifpga-dll`.
- Added the `build.rs`.
- Added the FPGA informations to `parameters_daq.yaml`.
- Added the `fpga_wrapper.rs`.
- Added the `test_fpga.rs`.
- Updated the `data_acquisition.rs`.
- Updated the `README.md` and `class_diagram.md.`.

## 0.4.4

- Added the `PowerSystem.updated_digital_input_based_on_voltage()`.
- Added the `warning_voltage_level` and `fault_voltage_level` fields to **ConfigPower**.
- Updated the `Event.get_message_config()` to use the data in **ConfigPower**.
- Added the **MOCK_CODE_ILC_ERROR** and **MOCK_CODE_ILC_EXCEPTION**.
- Added the `InnerLoopController.get_mode_value()` and `InnerLoopController.get_mode_from_value()`.
- Supported the ModBus frame in **MockInnerLoopController**.
- Updated the ILC data and did the request in **MockPlant**.
- Apply the ModBus frame in **DataAcquisition**.
- Used the `MockPlant.get_actuator_forces()` in **ClosedLoop**.
- Updated the `Event.get_message_config()` to use the data in **ConfigPower**.
- Updated the data type in **Event**, **CommandDataAcquisition**, and **Model**.
- Removed the `frequency_send_telemetry` from `parameters_daq.yaml`.
- Removed the `ConfigDataAcquisition.frequency_send_telemetry`.
- Changed the unit of `max_value_displacement_sensor` and `min_value_displacement_sensor` in `parameters_control.yaml`.
- Added the `max_value_temperature_cell`, `min_value_temperature_cell`, `max_value_temperature_mirror`, and `min_value_temperature_mirror` in `parameters_control.yaml`.
- Added the `ErrorHandler.is_temperature_out_of_range()`.
- Updated the `class_diagram.md`.

## 0.4.3

- Updated the **tangent_link_total_weight_error** to be 5000 N from 2000 N in `config/parameters_control.yaml`.

## 0.4.2

- Added the `crc` dependency.
- Added the ILC related constants and enums to `constants.rs` and `enums.rs`.
- Added the `inner_loop_controller.rc`.
- Updated the `parameters_control.yaml` and **Config** to have the limit of raw ILC values.
- Updated the `parameters_daq.yaml` and **ConfigDataAcquisition** to check the ILC stale data.
- Updated the **TelemetryControlLoop** to have the `ilc_error_codes` field.
- Updated the **DataAcquisition** to hold the latest ILC telemetry, which would be usedd when working with the real ILC data.
- Updated the **DataAcquisitionProcess** to end the default digital output when shutting down the process.
- Updated the **ErrorHandler** to check the raw ILC values and added the error from `TelemetryControlLoop.ilc_error_codes`.
- Updated the `class_diagram.md`.
- Improve the `Jenkinsfile`.

## 0.4.1

- Used the **ts_control_utils**.

## 0.4.0

- Put the **timeout** value to be 50 ms in `parameters_app.yaml`.
- Improved the clippy format.
- Put the `MockPlant.calculate_ims_readings()` to be static.
- Added the `disp_matrix_inv` field in **Config**.
- Removed the `_is_simulation_mode` field in **OpenLoop**.
- Removed the simulation of **MockPlant** from the **ControlLoop**.
The related simulation went to the **DataAcquisition** instead.
- Added the command of data acquisition to the **Model**.
- Used the `Receiver.recv_timeout()` instead of `Receiver.try_recv()` in **CommandServer**,  **TelemetryServer**, and **DataAcquisitionProcess** (in the test).
- Used the `Receiver.recv_timeout()` in the tests of **PowerSystemProcess**.
- Added the `seq_id_moved_actuator_steps` field in **CommandMovedActuatorSteps** and **TelemetryControlLoop**.
The **DataAcquisition** would cache this value.
- Fixed the switch of commander in `model.rs`.

## 0.3.2

- Updated the dependencies.
- Formatted the code with the `clippy`.
- Added the `clippy` to the `pre-commit` and `Dockerfile`.
- Added the linting code stage in `Jenkinsfile`.

## 0.3.1

- Removed the **MockPlant** from the **PowerSystem**.
The related simulation went to the **DataAcquisition** instead.

## 0.3.0

- Added the `config/parameters_daq.yaml`.
- Added the `config_data_acquisition.rs` and `data_acquisition_process.rs`.
- Ran the data acquisition process in `model.rs.`
- Updated the `class_diagram.md` and `communication_diagram.md`.

## 0.2.9

- Added the `data_acquisition.rs` and `command_data_acquisition.rs`.
- Updated the `class_diagram.md`.

## 0.2.8

- Added the chrono dependency.
- Added the generate_log_file_name() in `main.rs`.
- Added the `m2` init file.

## 0.2.7

- Updated the packages.
- Updated the **PowerSystem** to track the communication and motor power systems individually.
- Updated the **ControlLoopProcess** that it did not report the command result for the internal command.
- Removed the **ConnectionStatus**.
- Supported the safe mode when the controller lost the connection with clients.

## 0.2.6

- Fixed the digital input of interlock bit in **MockPlant**.
- Added the **is_boost_current_fault_enabled** to `parameters_power.yaml`.
- Check the power health and interlock in the power system and error handler.
If there is issue, fail the power command.
- Improved the `TcpServer.write_jsons()` and `TcpServer.flush()` to consider the system resource of **std::io::ErrorKind::WouldBlock**.
- Fixed the `CommandSetExternalElevation.execute()` to use the lower case.
- Logged the current closed-loop control mode.
- Improved the control loop process to make sure to process the non-telemetry command when there was the telemetry in each loop.

## 0.2.5

- Tracked the power command status.
- Checked the power-on status with the breaker status (digital out value).

## 0.2.4

- Added the **telemetry_stable_time** to `parameters_power.yaml`.
- Updated the **ConfigPower** to have the expected timing in power on/off process.
- Improved the logic of breakers in **MockPlant** to have the more realistic behavior.
- Updated the `SubPowerSystem.transition_state()` with the appropriate state machine that tracked the power on/off process based on the timing and others.
- Improved the **PowerSystem** to rely on **SubPowerSystem** to do the state transition.
- Added the `disableConcurrentBuilds()` to the **Jenkinsfile**.

## 0.2.3

- Added the `mock_power_system.rs`.

## 0.2.2

- Improved the commands to log the error messages.

## 0.2.1

- Supported the mirror position file.

## 0.2.0

- Read the actuator and cell mapping files.

## 0.1.1

- Added the Jenkinsfile, Dockerfile, and license file.

## 0.1.0

- Initial version to supported the simulation mode.
